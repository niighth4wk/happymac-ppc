// ppc601_timing.cpp - the 601's pipeline timing, in processor clocks
// references: PowerPC 601 RISC Microprocessor User's Manual, ch. 7 (tables 7-8, 7-15 to 7-44,
// 7-81); its first edition, 7.3.1 (branch timing examples)

#include "happymac/cpu/ppc/ppc601.hpp"

#include <algorithm>

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {
// --- the integer unit (7.3.3.5, table 7-81) ---
constexpr unsigned kMultiplyShort = 5, kMultiplyLong = 9, kMultiplyHighUnsignedLongest = 10;
constexpr unsigned kDivide = 36;
constexpr unsigned kLoadUse = 1;       // a load's dependent waits one clock
constexpr unsigned kHeldInDecode = 2;  // cr or xer written in IE: the reader stays in ID (7.3.3.1)
constexpr unsigned kTrapTakenWriteback = 22;                         // table 7-19
constexpr unsigned kSystemCallWriteback = 16, kReturnWriteback = 13;  // table 7-40
constexpr unsigned kMtmsrWriteback = 17, kMtmsrWritebackFex = 20;    // table 7-33
constexpr unsigned kHidWriteback[3] = {11, 12, 17};                  // hid0-hid2, table 7-32
constexpr unsigned kSlowSprWriteback = 4, kPvrWriteback = 7;         // table 7-36
constexpr unsigned kMfmsrWriteback = 2;                              // table 7-38
constexpr unsigned kSlowSprExecute = 2;    // tables 7-31, 7-36, 7-38, 7-40
constexpr unsigned kSlowMtsprAgain = 2;    // a second such mtspr straight after (7.3.3.5.5)
constexpr unsigned kStoreConditional = 2;  // stwcx., table 7-81
// context-synchronizing: the stream is refetched, three clocks before IE (7.3.3.5.11)
constexpr unsigned kRefetch = 3;
// --- the branch unit (7.2.1.4, 7.3.2.1; first edition 7.3.1) ---
constexpr unsigned kTakenFetch = 3;       // target fetched in BE, in the iq, ID, then IE
constexpr unsigned kRecoverRefetch = 3;   // a mispredicted not-taken: the target refetched
constexpr unsigned kRecoverHeld = 1;      // speculative instructions held in ID until resolution
// --- the floating-point unit (7.3.4, table 7-81) ---
constexpr unsigned kFloatUse = 3;         // no feed-forward: the dependent waits for writeback
constexpr unsigned kFloatLoadUse = 2;
constexpr unsigned kFloatCompareUse = 1;
constexpr unsigned kFloatWriteback = 1;   // FWA after the last execute clock
constexpr unsigned kFloatDivide = 31, kFloatDivideSingle = 17, kFloatMultiplyDouble = 2;
constexpr unsigned kFloatAhead = 3;       // the iu runs at most three fp instructions ahead (7.2.1)

// rB's bits 0-16 all sign bits: a five-clock multiply (7.3.3.2.1)
bool shortMultiplier(uint32_t b) {
    const int32_t v = int32_t(b);
    return v >= -0x8000 && v < 0x8000;
}
inline uint64_t max3(uint64_t a, uint64_t b, uint64_t c) { return std::max(std::max(a, b), c); }
// an operand crossing a doubleword takes a second IE clock (7.3.3.2.2)
unsigned crossing(uint32_t ea, unsigned bytes) { return (ea & 7) + bytes > 8 ? 1 : 0; }

enum BranchForm : uint8_t { kBc, kBclr, kBcctr, kB };
constexpr unsigned kBoIgnoreCondition = 0x10, kBoKeepCtr = 0x04, kBoHint = 0x01;

// --- the decoded forms (the emulator's own) ---
enum TimingForm : uint8_t { kFull, kGeneric, kBranch };
constexpr uint8_t kCr0 = 1, kXerRead = 2, kXerWrite = 4, kIndexed = 8, kLinked = 16, kBackward = 32;
// gpr slots past the registers: always ready; written, never read; the xer
constexpr uint8_t kNoRegister = 32, kDiscard = 33, kXerSlot = 34;
constexpr uint8_t kNoField = 8;  // a cr slot written, never read
}  // namespace

// --- the stages ---

void Ppc601::stall(uint64_t clocks) {
    Timing& t = timing_;
    t.clock += clocks;
    t.ie = std::max(t.ie, t.clock);
    t.next = std::max(t.next, t.clock);
}

inline void Ppc601::dispatched(uint64_t idCycle) {
    Timing& t = timing_;
    t.id3 = t.id2;
    t.id2 = t.id1;
    t.id1 = idCycle;
}

inline void Ppc601::redirected() {
    Timing& t = timing_;
    t.id1 = t.id2 = t.id3 = 0;
}

// an iu instruction: its first IE clock, once its sources, IE and IWA allow
inline uint64_t Ppc601::issueInteger(uint64_t ready, unsigned ieCycles, unsigned iwaCycles) {
    Timing& t = timing_;
    uint64_t s = max3(t.ie, t.next, ready);
    if (t.iwa > s + ieCycles) s = t.iwa - ieCycles;  // a held IWA holds IE (7.3.3.2)
    t.ie = s + ieCycles;
    if (iwaCycles) t.iwa = t.ie + iwaCycles;
    dispatched(s ? s - 1 : 0);
    t.clock = std::max(t.clock, t.ie);
    return s;
}

// an fpu instruction: its first execute clock
uint64_t Ppc601::issueFloat(uint64_t ready, unsigned cycles, bool rc) {
    Timing& t = timing_;
    const uint64_t oldest = t.fpDone[t.fpNext];
    if (oldest > t.ie) t.ie = oldest;
    const uint64_t f = std::max(max3(t.ie, t.next, t.fpu), std::max(ready, t.fpscr));
    t.fpu = f + cycles;
    const uint64_t done = t.fpu + kFloatWriteback;
    t.fpDone[t.fpNext] = done;
    if (++t.fpNext == kFloatAhead) t.fpNext = 0;
    dispatched(t.ie ? t.ie - 1 : 0);
    // rc=1, or the precise exception mode, synchronizes the iu with the fpu (7.3.1.4.4)
    if (rc || (msr_ & (msr601::kFE0 | msr601::kFE1))) t.ie = std::max(t.ie, done);
    if (rc) t.crForBranch[1] = t.crForIu[1] = done;
    t.clock = max3(t.clock, t.ie, f);
    return f;
}

// everything before has left the pipelines
uint64_t Ppc601::drained() const {
    const Timing& t = timing_;
    uint64_t at = std::max(max3(t.ie, t.iwa, t.fpu), t.fpscr);
    for (uint64_t d : t.fpDone) at = std::max(at, d);
    for (unsigned r = 0; r < kNoRegister; ++r) at = std::max(at, t.gpr[r]);
    return at;
}

// a synchronizing instruction waits for the pipelines to drain (7.3.3.5.6)
void Ppc601::synchronize(unsigned ieCycles, unsigned iwaCycles, unsigned refetch) {
    Timing& t = timing_;
    const uint64_t s = std::max(drained(), t.next);
    t.ie = s + ieCycles;
    t.iwa = t.ie + iwaCycles;
    t.next = t.iwa + refetch;
    if (refetch) redirected();
    t.clock = std::max(t.clock, t.iwa);
}

// --- each instruction, before it runs ---

// the common forms from decoded fields; the rest decoded in full
void Ppc601::timeInstruction(const TimingOp& op) {
    Timing& t = timing_;
    if (op.form == kGeneric) {
        // every write lands in a slot, the unused ones in kDiscard, so nothing branches
        unsigned n = op.cycles;
        if (op.bytes) {
            const uint32_t base = op.base < kNoRegister ? r_[op.base] : 0;
            n += crossing(base + ((op.flags & kIndexed) ? r_[op.index] : uint32_t(int32_t(op.displacement))), op.bytes);
        }
        const uint64_t s = issueInteger(max3(t.gpr[op.s1], t.gpr[op.s2], t.gpr[op.s3]), n, op.iwa);
        t.gpr[op.update] = s + n;
        t.gpr[op.dst] = s + n + op.use;
        t.gpr[op.xer] = s + kHeldInDecode;
        t.crForBranch[op.field] = s;
        t.crForIu[op.field] = s + kHeldInDecode;
        return;
    }
    if (op.form == kBranch) {
        t.kind = Timing::Kind::Branch;
        t.branchForm = op.cycles;
        t.bo = op.s1;
        t.bi = op.s2;
        t.linked = (op.flags & kLinked) != 0;
        t.backward = (op.flags & kBackward) != 0;
        return;
    }
    timeSlowly(op.word);
}

Ppc601::TimingOp Ppc601::describeTiming(uint32_t w) {
    TimingOp op;
    op.word = w;
    op.cycles = 1;
    op.s1 = op.s2 = op.s3 = op.base = op.index = kNoRegister;
    op.dst = op.update = op.xer = kDiscard;
    op.field = kNoField;
    const unsigned code = opcode(w), d = rD(w), a = rA(w), b = rB(w);
    // an alu result is forwarded: the next instruction may use it (7.3.3.2.1)
    auto alu = [&op](unsigned s1, unsigned dst, unsigned s2 = kNoRegister, uint8_t flags = 0) {
        op.form = kGeneric;
        op.iwa = 1;
        op.s1 = uint8_t(s1);
        op.s2 = uint8_t(s2);
        op.dst = uint8_t(dst);
        if (flags & kXerRead) op.s3 = kXerSlot;
        if (flags & kXerWrite) op.xer = kXerSlot;
        if (flags & kCr0) op.field = 0;
    };
    auto compare = [&op](unsigned s1, unsigned s2, unsigned field) {
        op.form = kGeneric;
        op.s1 = uint8_t(s1);
        op.s2 = uint8_t(s2);
        op.field = uint8_t(field);
    };
    const uint8_t record = rc(w) ? kCr0 : 0;
    auto access = [&](bool isStore, unsigned bytes, bool update, bool indexed) {
        op.form = kGeneric;
        op.bytes = uint8_t(bytes);
        if (indexed) {
            op.flags = kIndexed;
            op.base = uint8_t(a ? a : kNoRegister);
            op.index = op.s2 = uint8_t(b);
        } else {
            op.base = uint8_t((update || a) ? a : kNoRegister);
            op.displacement = int16_t(w & 0xFFFF);
        }
        op.s1 = op.base;
        if (isStore) {
            op.s3 = uint8_t(d);
            if (update) op.update = uint8_t(a);
        } else {
            op.dst = uint8_t(d);
            op.use = kLoadUse;
            if (update && a && a != d) op.update = uint8_t(a);
        }
    };
    auto branch = [&](uint8_t form, unsigned bo, unsigned bi, bool backward) {
        op.form = kBranch;
        op.cycles = form;
        op.s1 = uint8_t(bo);
        op.s2 = uint8_t(bi);
        op.flags = uint8_t((lk(w) ? kLinked : 0) | (backward ? kBackward : 0));
    };
    switch (code) {
    case 7: alu(a, d); op.cycles = kMultiplyShort; return op;  // mulli
    case 8: alu(a, d, kNoRegister, kXerWrite); return op;     // subfic
    case 9: alu(a, d); return op;                             // dozi
    case 10: case 11: compare(a, kNoRegister, crfD(w)); return op;  // cmpli cmpi
    case 12: alu(a, d, kNoRegister, kXerWrite); return op;         // addic
    case 13: alu(a, d, kNoRegister, kXerWrite | kCr0); return op;  // addic.
    case 14: case 15: alu(a ? a : kNoRegister, d); return op;      // addi addis
    case 16: branch(kBc, d, a, (w & 0x8000) != 0); return op;
    case 18: branch(kB, kBoIgnoreCondition | kBoKeepCtr, 0, false); return op;
    case 19:
        if (xo10(w) == 16) branch(kBclr, d, a, false);
        else if (xo10(w) == 528) branch(kBcctr, d, a, false);
        return op;
    case 20: alu(d, a, a, record); return op;              // rlwimi
    case 21: alu(d, a, kNoRegister, record); return op;    // rlwinm
    case 23: alu(d, a, b, record); return op;              // rlwnm
    case 24: case 25: case 26: case 27: alu(d, a); return op;  // ori oris xori xoris
    case 28: case 29: alu(d, a, kNoRegister, kCr0); return op;  // andi. andis.
    case 31: break;
    default:
        if (code >= 32 && code <= 45) {  // integer loads and stores
            const unsigned bytes = (code <= 37) ? (code <= 33 || code >= 36 ? 4 : 1) : (code <= 39 ? 1 : 2);
            access((code >= 36 && code <= 39) || code >= 44, bytes, code & 1, false);
        }
        return op;
    }
    const unsigned x = xo10(w);
    switch (x) {
    case 0: case 32: compare(a, b, crfD(w)); return op;  // cmp cmpl
    case 28: case 60: case 444: case 412: case 316: case 476: case 124: case 284:
    case 24: case 536: case 29: case 537:
    case 153: case 217: case 152: case 216: case 665: case 729: case 664: case 728:
        alu(d, a, b, record);
        return op;
    case 954: case 922: case 26: case 184: case 248: case 696: case 760: alu(d, a, kNoRegister, record); return op;
    case 792: case 921: case 920: alu(d, a, b, record | kXerWrite); return op;
    case 824: case 952: alu(d, a, kNoRegister, record | kXerWrite); return op;
    case 23: access(false, 4, false, true); return op;
    case 55: access(false, 4, true, true); return op;
    case 87: access(false, 1, false, true); return op;
    case 119: access(false, 1, true, true); return op;
    case 279: case 343: case 790: access(false, 2, false, true); return op;
    case 311: case 375: access(false, 2, true, true); return op;
    case 534: case 20: access(false, 4, false, true); return op;
    case 151: case 662: access(true, 4, false, true); return op;
    case 183: access(true, 4, true, true); return op;
    case 215: access(true, 1, false, true); return op;
    case 247: access(true, 1, true, true); return op;
    case 407: case 918: access(true, 2, false, true); return op;
    case 439: access(true, 2, true, true); return op;
    default: break;
    }
    // the full decode takes every other x-form word before the arithmetic
    switch (x) {
    case 4: case 541: case 19: case 144: case 512: case 339: case 467: case 83: case 146: case 595:
    case 659: case 210: case 242: case 598: case 854: case 306: case 150: case 597: case 533: case 725:
    case 661: case 54: case 86: case 246: case 278: case 470: case 1014: case 982: case 438: case 310:
    case 535: case 567: case 599: case 631: case 663: case 695: case 727: case 759: case 531:
        return op;
    default: break;
    }
    const uint8_t flags = uint8_t(record | ((x & 0x200) ? kXerWrite : 0));
    switch (x & 0x1FF) {
    case 266: case 40: case 264: alu(a, d, b, flags); return op;
    case 104: case 360: case 488: alu(a, d, kNoRegister, flags); return op;
    case 10: case 8: alu(a, d, b, flags | kXerWrite); return op;
    case 138: case 136: alu(a, d, b, flags | kXerWrite | kXerRead); return op;
    case 234: case 202: case 232: case 200: alu(a, d, kNoRegister, flags | kXerWrite | kXerRead); return op;
    case 491: case 459: case 331: case 363: alu(a, d, b, flags); op.cycles = kDivide; return op;
    default: return op;
    }
}

void Ppc601::timeSlowly(uint32_t w) {
    Timing& t = timing_;
    const unsigned op = opcode(w), d = rD(w), a = rA(w), b = rB(w);
    auto g = [&t](unsigned r) { return t.gpr[r]; };
    auto g0 = [&t](unsigned r) { return r ? t.gpr[r] : uint64_t(0); };
    auto crWritten = [&t](unsigned field, uint64_t s) {
        t.crForBranch[field] = s;  // written, and forwarded to the bpu, in IE (7.3.3.5.1)
        t.crForIu[field] = s + kHeldInDecode;
    };
    auto record = [&](uint64_t s) {
        if (rc(w)) crWritten(0, s);
    };
    // an alu result is forwarded to the next instruction (7.3.3.2.1)
    auto alu = [&](uint64_t ready, unsigned dst, unsigned cycles = 1) {
        const uint64_t s = issueInteger(ready, cycles, 1);
        t.gpr[dst] = s + cycles;
        return s;
    };
    auto setsXer = [&t](uint64_t s) { t.gpr[kXerSlot] = s + kHeldInDecode; };
    auto load = [&](uint64_t ready, uint32_t ea, unsigned bytes, bool update) {
        const unsigned n = 1 + crossing(ea, bytes);
        const uint64_t s = issueInteger(ready, n);
        if (update) t.gpr[a] = s + n;
        return s + n;
    };
    auto branch = [&t](uint8_t form, unsigned bo, unsigned bi, bool linked, bool backward) {
        t.kind = Timing::Kind::Branch;
        t.branchForm = form;
        t.bo = uint8_t(bo);
        t.bi = uint8_t(bi);
        t.linked = linked;
        t.backward = backward;
    };

    switch (op) {
    case 3:  // twi
        issueInteger(g(a), 1, 1);
        t.kind = Timing::Kind::Trap;
        return;
    case 7: alu(g(a), d, kMultiplyShort); return;  // mulli: always five (table 7-16)
    case 8: setsXer(alu(g(a), d)); return;         // subfic
    case 9: alu(g(a), d); return;                  // dozi
    case 10: case 11: crWritten(crfD(w), issueInteger(g(a), 1)); return;  // cmpli cmpi
    case 12: case 13: {  // addic addic.
        const uint64_t s = alu(g(a), d);
        setsXer(s);
        if (op == 13) crWritten(0, s);
        return;
    }
    case 14: case 15: alu(g0(a), d); return;  // addi addis
    case 16: branch(kBc, d, a, lk(w), (w & 0x8000) != 0); return;
    case 17:  // sc
        synchronize(kSlowSprExecute, kSystemCallWriteback, kRefetch);
        t.kind = Timing::Kind::Synced;
        return;
    case 18: branch(kB, kBoIgnoreCondition | kBoKeepCtr, 0, lk(w), false); return;
    case 19:
        switch (xo10(w)) {
        case 0: crWritten(crfD(w), issueInteger(t.crForIu[crfS(w)], 1)); return;  // mcrf
        case 16: branch(kBclr, d, a, lk(w), false); return;
        case 528: branch(kBcctr, d, a, lk(w), false); return;
        case 33: case 129: case 193: case 225: case 257: case 289: case 417: case 449:  // cr logical
            crWritten(d >> 2, issueInteger(std::max(t.crForIu[a >> 2], t.crForIu[b >> 2]), 1));
            return;
        case 50: synchronize(kSlowSprExecute, kReturnWriteback, kRefetch); return;  // rfi
        case 150: synchronize(1, 0, kRefetch); return;                            // isync
        default: issueInteger(0, 1); return;
        }
    case 20: record(alu(std::max(g(d), g(a)), a)); return;          // rlwimi
    case 21: record(alu(g(d), a)); return;                          // rlwinm
    case 22: record(alu(max3(g(d), g(a), g(b)), a)); return;  // rlmi
    case 23: record(alu(std::max(g(d), g(b)), a)); return;          // rlwnm
    case 24: case 25: case 26: case 27: alu(g(d), a); return;       // ori oris xori xoris
    case 28: case 29: crWritten(0, alu(g(d), a)); return;           // andi. andis.
    case 31: break;
    case 46: case 47: {  // lmw stmw: a clock a register, half again unaligned (7.3.3.5.15)
        const uint32_t ea = g0(a) + uint32_t(simm(w));
        const unsigned regs = 32 - d;
        const unsigned n = regs + ((ea & 3) ? regs / 2 : 0);
        uint64_t ready = g0(a);
        if (op == 47)
            for (unsigned r = d; r < 32; ++r) ready = std::max(ready, g(r));
        const uint64_t s = issueInteger(ready, n);
        if (op == 46)
            for (unsigned r = d; r < 32; ++r) t.gpr[r] = s + n + kLoadUse;
        return;
    }
    case 48: case 49: case 50: case 51: case 52: case 53: case 54: case 55: {  // fp loads, stores
        const bool update = op & 1, isStore = op >= 52, isDouble = (op & 2) != 0;
        const uint32_t ea = ((update || a) ? r_[a] : 0) + uint32_t(simm(w));
        const uint64_t done = load(update ? g(a) : g0(a), ea, isDouble ? 8 : 4, update && a);
        if (isStore) issueFloat(std::max(t.fpr[d], done - 1), 1, false);  // the fpu gives the data
        else t.fpr[d] = done + kFloatLoadUse;
        return;
    }
    case 59: case 63: {
        const unsigned x = xo10(w), c = (w >> 6) & 31;
        const bool single = op == 59;
        if ((x & 31) >= 18) {  // a-form arithmetic
            uint64_t ready = 0;
            unsigned n = 1;
            switch (x & 31) {
            case 18: ready = std::max(t.fpr[a], t.fpr[b]); n = single ? kFloatDivideSingle : kFloatDivide; break;
            case 20: case 21: ready = std::max(t.fpr[a], t.fpr[b]); break;
            case 25: ready = std::max(t.fpr[a], t.fpr[c]); n = single ? 1 : kFloatMultiplyDouble; break;
            case 28: case 29: case 30: case 31:
                ready = max3(t.fpr[a], t.fpr[b], t.fpr[c]);
                n = single ? 1 : kFloatMultiplyDouble;
                break;
            default: issueInteger(0, 1); return;  // not on the 601: a program exception
            }
            t.fpr[d] = issueFloat(ready, n, rc(w)) + n + kFloatUse;
            return;
        }
        if (single) {
            issueInteger(0, 1);
            return;
        }
        uint64_t fpscrReady = t.fpscr;
        for (uint64_t done : t.fpDone) fpscrReady = std::max(fpscrReady, done);
        switch (x) {
        case 0: case 32: {  // fcmpu fcmpo
            const uint64_t f = issueFloat(std::max(t.fpr[a], t.fpr[b]), 1, false);
            t.crForBranch[crfD(w)] = t.crForIu[crfD(w)] = f + 1 + kFloatCompareUse;
            return;
        }
        case 12: case 14: case 15: case 40: case 72: case 136: case 264:  // frsp fctiw fctiwz moves
            t.fpr[d] = issueFloat(t.fpr[b], 1, rc(w)) + 1 + kFloatUse;
            return;
        case 583: t.fpr[d] = issueFloat(fpscrReady, 1, rc(w)) + 1 + kFloatUse; return;  // mffs
        case 64: {  // mcrfs: through the iu, the fpscr once the fpu has written it
            const uint64_t s = issueInteger(fpscrReady, 1);
            t.crForBranch[crfD(w)] = s;
            t.crForIu[crfD(w)] = s + 1 + kLoadUse;
            return;
        }
        case 38: case 70: case 134: case 711: {  // mtfsb1 mtfsb0 mtfsfi mtfsf: iu, three to the fpu
            const uint64_t s = issueInteger(x == 711 ? t.fpr[b] : 0, 1);
            t.fpscr = s + 1 + kFloatUse;
            if (rc(w)) t.crForBranch[1] = t.crForIu[1] = t.fpscr;
            return;
        }
        default: issueInteger(0, 1); return;
        }
    }
    default:
        if (op >= 32 && op <= 45) {  // integer loads and stores
            const bool update = op & 1;
            const unsigned bytes = (op <= 37) ? (op <= 33 || op >= 36 ? 4 : 1) : (op <= 39 ? 1 : 2);
            const uint32_t ea = ((update || a) ? r_[a] : 0) + uint32_t(simm(w));
            const uint64_t base = update ? g(a) : g0(a);
            const bool isStore = (op >= 36 && op <= 39) || op >= 44;
            if (isStore) load(std::max(base, g(d)), ea, bytes, update);
            else t.gpr[d] = load(base, ea, bytes, update && a && a != d) + kLoadUse;
            return;
        }
        issueInteger(0, 1);  // illegal: a program exception follows
        return;
    }

    // --- opcode 31 ---
    const unsigned x = xo10(w);
    const uint32_t ea = (a ? r_[a] : 0) + r_[b];
    const uint64_t eaReady = std::max(g0(a), g(b));
    auto indexed = [&](unsigned bytes, bool isStore, bool update) {
        if (isStore) {
            load(std::max(eaReady, g(d)), ea, bytes, update);
            return;
        }
        t.gpr[d] = load(eaReady, ea, bytes, update && a && a != d) + kLoadUse;
    };
    auto logical = [&](uint64_t ready) { record(alu(ready, a)); };
    switch (x) {
    case 0: case 32: crWritten(crfD(w), issueInteger(std::max(g(a), g(b)), 1)); return;  // cmp cmpl
    case 4:  // tw
        issueInteger(std::max(g(a), g(b)), 1, 1);
        t.kind = Timing::Kind::Trap;
        return;
    case 28: case 60: case 444: case 412: case 316: case 476: case 124: case 284:  // boolean
    case 24: case 536: case 29: case 537:                                         // slw srw maskg rrib
    case 153: case 217: case 152: case 216: case 665: case 729: case 664: case 728:  // power shifts
        logical(std::max(g(d), g(b)));
        return;
    case 541: logical(max3(g(d), g(a), g(b))); return;  // maskir
    case 954: case 922: case 26: case 184: case 248: case 696: case 760:  // extsb extsh cntlzw, by sh
        logical(g(d));
        return;
    case 792: case 921: case 920: {  // sraw srea sraq: ca
        const uint64_t s = alu(std::max(g(d), g(b)), a);
        record(s);
        setsXer(s);
        return;
    }
    case 824: case 952: {  // srawi sraiq: ca
        const uint64_t s = alu(g(d), a);
        record(s);
        setsXer(s);
        return;
    }
    case 19: {  // mfcr: the cr read in IE (table 7-26)
        uint64_t ready = 0;
        for (unsigned f = 0; f < kNoField; ++f) ready = std::max(ready, t.crForIu[f]);
        alu(ready, d);
        return;
    }
    case 144: {  // mtcrf: the fields written in IE (table 7-25)
        const uint64_t s = issueInteger(g(d), 1);
        const unsigned fxm = (w >> 12) & 0xFF;
        for (unsigned f = 0; f < 8; ++f)
            if (fxm & (0x80u >> f)) crWritten(f, s);
        return;
    }
    case 512: {  // mcrxr: xer read in ID, cr written in IE (table 7-28)
        const uint64_t s = issueInteger(t.gpr[kXerSlot], 1);
        crWritten(crfD(w), s);
        setsXer(s);
        return;
    }
    case 339: {  // mfspr (7.3.3.5.8)
        const unsigned n = sprField(w);
        switch (n) {
        case kSprSdr1: t.gpr[d] = issueInteger(0, 1, 1) + 1 + kLoadUse; return;  // not forwarded
        case kSprSprg0: case kSprSprg0 + 1: case kSprSprg0 + 2: case kSprSprg0 + 3:
        case kSprDsisr: case kSprDar: case kSprHid0: case kSprHid1: case kSprHid2:
        case kSprRtcuRead: case kSprRtcu: case kSprSrr0: case kSprSrr1:
            t.gpr[d] = issueInteger(0, kSlowSprExecute, kSlowSprWriteback) + kSlowSprExecute + kLoadUse;
            return;
        case kSprPvr:
            t.gpr[d] = issueInteger(0, kSlowSprExecute, kPvrWriteback) + kSlowSprExecute + kLoadUse;
            return;
        case kSprXer: alu(t.gpr[kXerSlot], d); return;
        case kSprLr: alu(t.lr, d); return;
        case kSprCtr: alu(t.ctr, d); return;
        default: alu(0, d); return;  // mq rtcl dec ear dabr pir, and the bats
        }
    }
    case 467: {  // mtspr (7.3.3.5.5)
        const unsigned n = sprField(w);
        switch (n) {
        case kSprSprg0: case kSprSprg0 + 1: case kSprSprg0 + 2: case kSprSprg0 + 3:
        case kSprDsisr: case kSprDar: case kSprRtcu: case kSprSrr0: case kSprSrr1:
            issueInteger(g(d), kSlowSprExecute + (t.before == Timing::Kind::SlowMtspr ? kSlowMtsprAgain : 0), 1);
            t.kind = Timing::Kind::SlowMtspr;
            return;
        case kSprHid0: case kSprHid1: case kSprHid2:  // context-synchronizing
            t.ie = std::max(t.ie, g(d));
            synchronize(kSlowSprExecute, kHidWriteback[n - kSprHid0], kRefetch);
            return;
        case kSprXer: setsXer(issueInteger(g(d), 1)); return;
        case kSprLr: t.lr = issueInteger(g(d), 1) + 1; return;
        case kSprCtr: t.ctr = issueInteger(g(d), 1) + 1; return;
        default: issueInteger(g(d), 1); return;  // mq ear rtcl dec sdr1 dabr pir, and the bats
        }
    }
    case 83:  // mfmsr: two in IE, two in IWA (table 7-38)
        t.gpr[d] = issueInteger(0, kSlowSprExecute, kMfmsrWriteback) + kSlowSprExecute + kLoadUse;
        return;
    case 146: {  // mtmsr: refetched before ID, so one more before IE (7.3.3.5.6)
        t.ie = std::max(t.ie, g(d));
        const bool fex = (fpscr_ & kFex) != 0;
        synchronize(kSlowSprExecute, fex ? kMtmsrWritebackFex : kMtmsrWriteback, kRefetch + 1);
        return;
    }
    case 595: t.gpr[d] = issueInteger(0, 1, 1) + 1 + kLoadUse; return;     // mfsr: not forwarded
    case 659: t.gpr[d] = issueInteger(g(b), 1, 1) + 1 + kLoadUse; return;  // mfsrin
    case 210: issueInteger(g(d), 1); return;                               // mtsr
    case 242: issueInteger(std::max(g(d), g(b)), 1); return;               // mtsrin
    case 598: synchronize(1, 0, 0); return;                                // sync
    case 854: issueInteger(0, 1); return;                                  // eieio
    case 306:                                                              // tlbie
        t.ie = std::max(t.ie, g(b));
        synchronize(1, 0, 0);
        return;
    case 23: indexed(4, false, false); return;  // lwzx
    case 55: indexed(4, false, true); return;   // lwzux
    case 87: indexed(1, false, false); return;  // lbzx
    case 119: indexed(1, false, true); return;  // lbzux
    case 279: case 343: case 790: indexed(2, false, false); return;  // lhzx lhax lhbrx
    case 311: case 375: indexed(2, false, true); return;             // lhzux lhaux
    case 534: case 20: indexed(4, false, false); return;             // lwbrx lwarx
    case 151: case 662: indexed(4, true, false); return;             // stwx stwbrx
    case 183: indexed(4, true, true); return;                        // stwux
    case 215: indexed(1, true, false); return;                       // stbx
    case 247: indexed(1, true, true); return;                        // stbux
    case 407: case 918: indexed(2, true, false); return;             // sthx sthbrx
    case 439: indexed(2, true, true); return;                        // sthux
    case 150: crWritten(0, issueInteger(std::max(eaReady, g(d)), kStoreConditional)); return;  // stwcx.
    case 597: case 533: case 725: case 661: {  // lswi lswx stswi stswx: a clock a register
        const bool immediate = x == 597 || x == 725, isStore = x == 725 || x == 661;
        const unsigned bytes = immediate ? (b ? b : 32) : (xer_ & 0x7F);
        const unsigned regs = std::max(1u, (bytes + 3) / 4);
        uint64_t ready = immediate ? g0(a) : std::max(eaReady, t.gpr[kXerSlot]);
        if (isStore)
            for (unsigned i = 0; i < regs; ++i) ready = std::max(ready, g((d + i) & 31));
        const uint64_t s = issueInteger(ready, regs);
        if (!isStore)
            for (unsigned i = 0; i < regs; ++i) t.gpr[(d + i) & 31] = s + regs + kLoadUse;
        return;
    }
    case 54: case 86: case 246: case 278: case 470: case 1014: case 982:  // cache control
    case 438:                                                            // ecowx
        issueInteger(std::max(eaReady, x == 438 ? g(d) : 0), 1);
        return;
    case 310: indexed(4, false, false); return;  // eciwx
    case 535: case 567: case 599: case 631: case 663: case 695: case 727: case 759: {  // fp indexed
        const unsigned step = (x - 535) >> 5;
        const bool update = step & 1, isStore = step >= 4, isDouble = (step & 2) != 0;
        const uint32_t at = ((update || a) ? r_[a] : 0) + r_[b];
        const uint64_t done = load(std::max(update ? g(a) : g0(a), g(b)), at, isDouble ? 8 : 4, update && a);
        if (isStore) issueFloat(std::max(t.fpr[d], done - 1), 1, false);
        else t.fpr[d] = done + kFloatLoadUse;
        return;
    }
    case 531: alu(0, d); return;  // clcs
    default: break;
    }

    // xo-form arithmetic, oe in bit 21
    const unsigned x9 = x & 0x1FF;
    const bool oe = (x & 0x200) != 0;
    uint64_t s = 0;
    switch (x9) {
    case 266: case 40: case 264: s = alu(std::max(g(a), g(b)), d); break;  // add subf doz
    case 104: case 360: case 488: s = alu(g(a), d); break;                  // neg abs nabs
    case 10: case 8: s = alu(std::max(g(a), g(b)), d); setsXer(s); break;  // addc subfc
    case 138: case 136: s = alu(max3(g(a), g(b), t.gpr[kXerSlot]), d); setsXer(s); break;  // adde subfe
    case 234: case 202: case 232: case 200: s = alu(std::max(g(a), t.gpr[kXerSlot]), d); setsXer(s); break;
    case 235: case 75: case 107:  // mullw mulhw mul (table 7-15)
        s = alu(std::max(g(a), g(b)), d, shortMultiplier(r_[b]) ? kMultiplyShort : kMultiplyLong);
        break;
    case 11: {  // mulhwu: ten with rB's msb set
        const unsigned n = (r_[b] >> 31) ? kMultiplyHighUnsignedLongest
                           : shortMultiplier(r_[b]) ? kMultiplyShort : kMultiplyLong;
        s = alu(std::max(g(a), g(b)), d, n);
        break;
    }
    case 491: case 459: case 331: case 363: s = alu(std::max(g(a), g(b)), d, kDivide); break;
    default:
        issueInteger(0, 1);  // not an instruction: a program exception follows
        return;
    }
    if (oe) setsXer(s);
    record(s);
}

// --- a branch, once its outcome is known (7.2.1.4, table 7-8) ---

void Ppc601::timeBranch(bool taken) {
    Timing& t = timing_;
    const bool usesCr = !(t.bo & kBoIgnoreCondition), usesCtr = !(t.bo & kBoKeepCtr);
    taken = taken || (!usesCr && !usesCtr);
    // dispatched from the iq's bottom four: with the third instruction before it in ID
    uint64_t be = std::max(t.next ? t.next - 1 : 0, t.lastBe + 1);
    be = std::max(be, t.id3);
    if (t.branchForm == kBclr) be = std::max(be, t.lr);
    if (t.branchForm == kBcctr || usesCtr) be = std::max(be, t.ctr);
    if (usesCr) be = std::max(be, t.unresolved);  // one predicted branch at a time
    t.lastBe = be;
    uint64_t next = taken ? be + kTakenFetch : be;
    if (usesCr && t.crForBranch[t.bi >> 2] > be) {  // the cr not coherent: predicted
        const uint64_t resolved = t.crForBranch[t.bi >> 2];
        const bool hint = (t.bo & kBoHint) != 0;
        const bool predictTaken = t.branchForm == kBc ? (t.backward != hint) : hint;
        t.unresolved = resolved;
        if (predictTaken != taken) next = taken ? resolved + kRecoverRefetch : resolved + kRecoverHeld;
        else next = std::max(next, resolved + kRecoverHeld);
    }
    t.next = std::max(t.next, next);
    if (taken) redirected();
    if (t.linked) t.lr = be + 1;
    t.clock = std::max(t.clock, be + 1);
}

// --- an exception taken in place of an instruction: context-synchronizing ---

void Ppc601::timeException() {
    Timing& t = timing_;
    switch (t.kind) {
    case Timing::Kind::Synced: return;  // sc counted itself
    case Timing::Kind::Trap:            // the trap's IWA runs on (table 7-19)
        t.iwa = t.ie + kTrapTakenWriteback;
        t.next = t.iwa + kRefetch;
        redirected();
        t.clock = std::max(t.clock, t.iwa);
        return;
    default: synchronize(0, 0, kRefetch); return;
    }
}

}  // namespace happymac
