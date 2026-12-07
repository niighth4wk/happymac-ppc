// ppc601_loadstore.cpp - the 601's integer loads and stores, strings, multiples and cache control
// references: PowerPC 601 RISC Microprocessor User's Manual, 3.4 and ch. 10

#include "happymac/cpu/ppc/ppc601.hpp"

#include <algorithm>

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {
uint32_t swap16(uint32_t v) { return ((v & 0xFF) << 8) | ((v >> 8) & 0xFF); }
uint32_t swap32(uint32_t v) {
    return (v << 24) | ((v & 0xFF00) << 8) | ((v >> 8) & 0xFF00) | (v >> 24);
}
}  // namespace

// --- d-form: opcodes 32-47 ---

void Ppc601::executeLoadStoreD(uint32_t w) {
    const unsigned op = opcode(w), d = rD(w), a = rA(w);
    const uint32_t disp = uint32_t(simm(w));
    // update forms use (rA) as written in the 601's pseudocode, rA=0 included
    const bool update = (op & 1) && op != 47 && op != 46;
    const uint32_t ea = ((update || a) ? r_[a] : 0) + disp;
    // a load with update leaves rA alone when rA=0 or rA=rD (601UM lbzux, lwzu...)
    auto loaded = [&](uint32_t v) {
        r_[d] = v;
        if (update && a != 0 && a != d) r_[a] = ea;
    };
    auto stored = [&]() {
        if (update) r_[a] = ea;  // the 601 runs stores with update even for rA=0 (601UM stwux)
    };
    switch (op) {
    case 32: case 33: loaded(load(ea, 4)); return;                           // lwz lwzu
    case 34: case 35: loaded(load(ea, 1)); return;                           // lbz lbzu
    case 40: case 41: loaded(load(ea, 2)); return;                           // lhz lhzu
    case 42: case 43: loaded(uint32_t(int32_t(int16_t(load(ea, 2))))); return;  // lha lhau
    case 36: case 37: store(ea, 4, r_[d]); stored(); return;                 // stw stwu
    case 38: case 39: store(ea, 1, r_[d] & 0xFF); stored(); return;          // stb stbu
    case 44: case 45: store(ea, 2, r_[d] & 0xFFFF); stored(); return;        // sth sthu
    case 46: {  // lmw: rD to r31; rA, if in range and not r0, is skipped (601UM lmw)
        checkDataAccess(ea, 4 * (32 - d), true);
        uint32_t at = ea;
        for (unsigned r = d; r < 32; ++r, at += 4) {
            const uint32_t v = load(at, 4);
            if (r != a || a == 0) r_[r] = v;
        }
        return;
    }
    case 47: {  // stmw
        checkDataAccess(ea, 4 * (32 - d), true);
        uint32_t at = ea;
        for (unsigned r = d; r < 32; ++r, at += 4) store(at, 4, r_[r]);
        return;
    }
    default:
        illegal();
    }
}

// --- x-form, opcode 31: returns false if the word is not a load, store or cache op ---

bool Ppc601::executeLoadStore31(uint32_t w) {
    const unsigned d = rD(w), a = rA(w), b = rB(w);
    const uint32_t base = a ? r_[a] : 0;
    const uint32_t ea = base + r_[b];
    const uint32_t eaUpdate = r_[a] + r_[b];  // the update forms' (rA)+(rB)
    auto loaded = [&](uint32_t v) {
        r_[d] = v;
    };
    auto loadedUpdate = [&](uint32_t v) {
        r_[d] = v;
        if (a != 0 && a != d) r_[a] = eaUpdate;
    };

    switch (xo10(w)) {
    case 23: loaded(load(ea, 4)); return true;                                  // lwzx
    case 55: loadedUpdate(load(eaUpdate, 4)); return true;                      // lwzux
    case 87: loaded(load(ea, 1)); return true;                                  // lbzx
    case 119: loadedUpdate(load(eaUpdate, 1)); return true;                     // lbzux
    case 279: loaded(load(ea, 2)); return true;                                 // lhzx
    case 311: loadedUpdate(load(eaUpdate, 2)); return true;                     // lhzux
    case 343: loaded(uint32_t(int32_t(int16_t(load(ea, 2))))); return true;     // lhax
    case 375: loadedUpdate(uint32_t(int32_t(int16_t(load(eaUpdate, 2))))); return true;  // lhaux
    case 534: loaded(swap32(load(ea, 4))); return true;                         // lwbrx
    case 790: loaded(swap16(load(ea, 2))); return true;                         // lhbrx
    case 151: store(ea, 4, r_[d]); return true;                                 // stwx
    case 183: store(eaUpdate, 4, r_[d]); r_[a] = eaUpdate; return true;         // stwux
    case 215: store(ea, 1, r_[d] & 0xFF); return true;                          // stbx
    case 247: store(eaUpdate, 1, r_[d] & 0xFF); r_[a] = eaUpdate; return true;  // stbux
    case 407: store(ea, 2, r_[d] & 0xFFFF); return true;                        // sthx
    case 439: store(eaUpdate, 2, r_[d] & 0xFFFF); r_[a] = eaUpdate; return true;  // sthux
    case 662: store(ea, 4, swap32(r_[d])); return true;                         // stwbrx
    case 918: store(ea, 2, swap16(r_[d] & 0xFFFF)); return true;                // sthbrx

    case 20: {  // lwarx: a reservation, whatever the later stwcx.'s address
        // not in an I/O controller interface segment (601UM 6.10.5)
        if (inIoControllerSegment(ea)) dataAccess(ea, dsisr601::kIoControllerSegment, false);
        const uint32_t v = load(ea, 4);
        r_[d] = v;
        reserved_ = true;
        reservationAddress_ = ea;
        reservationPhysical_ = lastPhysical_;  // another master's write here clears it
        return true;
    }
    case 150: {  // stwcx.: stores only with a reservation; CR0 EQ says so (601UM stwcx.)
        if (!rc(w)) break;
        const bool performed = reserved_;
        if (performed && inIoControllerSegment(ea))
            dataAccess(ea, dsisr601::kIoControllerSegment, true);
        if (performed) store(ea, 4, r_[d]);
        reserved_ = false;
        setCrField(0, (performed ? 2u : 0u) | ((xer_ & xer601::kSO) ? 1u : 0u));
        return true;
    }

    case 597:    // lswi
    case 533: {  // lswx
        const bool immediate = xo10(w) == 597;
        const uint32_t at0 = immediate ? base : ea;
        const unsigned n = immediate ? (b ? b : 32) : (xer_ & 0x7F);
        if (n == 0) return true;  // lswx of nothing: rD is left as it was
        checkDataAccess(at0, n, true);
        unsigned r = (d - 1) & 31, i = 32;
        uint32_t value = 0;
        bool skip = false;
        for (unsigned k = 0; k < n; ++k) {
            if (i == 32) {
                if (k && !skip) r_[r] = value;
                r = (r + 1) & 31;
                value = 0;
                i = 0;
                // rA (and rB for lswx) are skipped when in range, unless r0 (601UM)
                skip = (r == a && a != 0) || (!immediate && r == b);
                // hid5 sees each register's word as one access (601UM table 2-26)
                breakpointChecked_ = false;
                dataBreakpoint(at0 + k, std::min(4u, n - k), false);
                breakpointChecked_ = true;
            }
            value |= (load(at0 + k, 1) & 0xFF) << (24 - i);
            i += 8;
        }
        if (!skip) r_[r] = value;
        return true;
    }
    case 277: {  // lscbx: a string up to and including a byte matching XER[16-23] (601UM ch. 10)
        const unsigned n = xer_ & 0x7F;
        if (n == 0) {
            // no access and rD kept (601UM 3.5.6); cr0 undefined (ch. 10)
            if (rc(w)) notBuilt("an lscbx. of no bytes, whose CR0 the 601 manual leaves undefined");
            return true;
        }
        // a non-memory-forced i/o controller interface segment: dsisr[5] (601UM 3.5.6)
        if (inIoControllerSegment(ea)) dataAccess(ea, dsisr601::kIoControllerSegment, false);
        checkDataAccess(ea, n, true);
        const uint8_t match = uint8_t(xer_ >> 8);
        uint8_t bytes[128];
        unsigned count = 0;
        bool found = false;
        while (count < n && !found) {
            if (count % 4 == 0) {
                breakpointChecked_ = false;
                dataBreakpoint(ea + count, std::min(4u, n - count), false);
                breakpointChecked_ = true;
            }
            bytes[count] = uint8_t(load(ea + count, 1));
            found = bytes[count++] == match;
        }
        // whatever the loaded bytes leave of the registers is undefined (601UM ch. 10)
        const unsigned registers = (n + 3) / 4;
        if (count % 4 || (found && (count + 3) / 4 < registers))
            notBuilt("an lscbx leaving bytes the 601 manual calls undefined");
        unsigned r = d;
        for (unsigned k = 0; k < count; k += 4, r = (r + 1) & 31) {
            // rA (unless r0) and rB are not loaded when in range (601UM ch. 10)
            if ((r == a && a != 0) || r == b) continue;
            r_[r] = uint32_t(bytes[k]) << 24 | uint32_t(bytes[k + 1]) << 16 | uint32_t(bytes[k + 2]) << 8 | bytes[k + 3];
        }
        if (found) xer_ = (xer_ & ~0x7Fu) | count;
        if (rc(w)) setCrField(0, (found ? 2u : 0u) | ((xer_ & xer601::kSO) ? 1u : 0u));
        return true;
    }
    case 725:    // stswi
    case 661: {  // stswx
        const bool immediate = xo10(w) == 725;
        const uint32_t at0 = immediate ? base : ea;
        const unsigned n = immediate ? (b ? b : 32) : (xer_ & 0x7F);
        if (n == 0) return true;
        checkDataAccess(at0, n, true);
        unsigned r = (d - 1) & 31, i = 32;
        for (unsigned k = 0; k < n; ++k) {
            if (i == 32) {
                r = (r + 1) & 31;
                i = 0;
                breakpointChecked_ = false;
                dataBreakpoint(at0 + k, std::min(4u, n - k), true);
                breakpointChecked_ = true;
            }
            store(at0 + k, 1, (r_[r] >> (24 - i)) & 0xFF);
            i += 8;
        }
        return true;
    }

    // --- cache and tlb control ---
    case 54: case 86: case 246: case 278: case 470: case 1014:  // dcbst dcbf dcbtst dcbt dcbi dcbz
        cacheInstruction(xo10(w), ea);
        return true;
    case 982:  // icbi: a no-op on the unified cache, the ea not even validated (601UM icbi)
        return true;
    case 306:  // tlbie: both utlb entries of rB's set, whatever msr[it] and msr[dt]
        requireSupervisor();
        invalidateTlbSet(r_[b]);
        addressOnly(r_[b]);  // the tlb invalidate broadcast (601UM table 4-5)
        return true;
    case 310: case 438:  // eciwx ecowx
        notBuilt("external control instruction");

    // --- floating-point loads and stores ---
    case 535: case 567: case 599: case 631: case 663: case 695: case 727: case 759:
        executeFloatLoadStore31(w);
        return true;
    case 983:  // stfiwx: not on the 601 (601UM 10.3)
        illegal();
    default:
        break;
    }
    return false;
}

}  // namespace happymac
