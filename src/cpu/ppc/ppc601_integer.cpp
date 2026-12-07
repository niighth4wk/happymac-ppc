// ppc601_integer.cpp - the 601's integer arithmetic, logic, shift, compare and trap instructions
// references: PowerPC 601 RISC Microprocessor User's Manual, 3.3 and ch. 10

#include "happymac/cpu/ppc/ppc601.hpp"

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {
// TO bits of tw/twi, IBM numbering in the field (601UM table 3-34)
constexpr unsigned kToLessSigned = 0x10, kToGreaterSigned = 0x08, kToEqual = 0x04,
                   kToLessUnsigned = 0x02, kToGreaterUnsigned = 0x01;
}  // namespace

void Ppc601::trap(unsigned to, uint32_t a, uint32_t b) {
    const int32_t sa = int32_t(a), sb = int32_t(b);
    const bool hit = ((to & kToLessSigned) && sa < sb) || ((to & kToGreaterSigned) && sa > sb) ||
                     ((to & kToEqual) && a == b) || ((to & kToLessUnsigned) && a < b) ||
                     ((to & kToGreaterUnsigned) && a > b);
    if (hit) program(srr1601::kTrap);
}

// --- the POWER shifts with MQ (601UM table 3-9, which ranks above ch. 10's sllq) ---

void Ppc601::powerShift(uint32_t w) {
    const unsigned xo = xo10(w);
    const uint32_t rs = r_[rD(w)], rb = r_[rB(w)];
    // immediate forms take SH from the rB field
    const bool immediate = xo == 184 || xo == 248 || xo == 696 || xo == 760 || xo == 952;
    const unsigned n = immediate ? rB(w) : (rb & 31);
    const bool wide = !immediate && (rb & 0x20);  // rB bit 26
    const uint32_t left = n ? 0xFFFFFFFFu << n : 0xFFFFFFFFu;  // 32 - n ones, n zeros
    const uint32_t right = 0xFFFFFFFFu >> n;                    // n zeros, 32 - n ones
    const uint32_t up = rotl(rs, n), down = rotl(rs, 32 - n);
    auto merge = [](uint32_t x, uint32_t y, uint32_t m) { return (x & m) | (y & ~m); };
    uint32_t res = 0;
    switch (xo) {
    case 153: case 184: res = up & left; mq_ = up; break;                       // sle, sliq
    case 217: case 248: res = merge(up, mq_, left); mq_ = up; break;            // sleq, slliq
    case 152: res = wide ? 0u : up & left; mq_ = up; break;                     // slq
    case 216: res = wide ? (mq_ & left) : merge(up, mq_, left); break;          // sllq
    case 665: case 696: res = down & right; mq_ = down; break;                  // sre, sriq
    case 729: case 760: res = merge(down, mq_, right); mq_ = down; break;       // sreq, srliq
    case 664: res = wide ? 0u : down & right; mq_ = down; break;                // srq
    case 728: res = wide ? (mq_ & right) : merge(down, mq_, right); break;      // srlq
    default: {  // srea, sraiq, sraq: sign bits merged in; CA from the bits shifted out
        const uint32_t m = (xo == 920 && wide) ? 0u : right;
        const uint32_t sign = (rs & 0x80000000u) ? 0xFFFFFFFFu : 0u;
        res = merge(down, sign, m);
        mq_ = down;
        setCarry(sign && (down & ~m));
        break;
    }
    }
    r_[rA(w)] = res;
    if (rc(w)) setCr0(res);
}

// --- opcode 31 ---

void Ppc601::executeGroup31(uint32_t w) {
    if (executeLoadStore31(w)) return;
    const unsigned d = rD(w), a = rA(w), b = rB(w);
    const uint32_t ra = r_[a], rb = r_[b], rs = r_[d];

    // XO-form: add with carry-in, OV and CA from the 33-bit sum
    auto addForm = [&](uint32_t x, uint32_t y, uint32_t carryIn, bool setsCa) {
        const uint64_t sum = uint64_t(x) + y + carryIn;
        const uint32_t res = uint32_t(sum);
        r_[d] = res;
        if (setsCa) setCarry((sum >> 32) != 0);
        if (oe(w)) setOverflow((((x ^ res) & (y ^ res)) >> 31) != 0);
        if (rc(w)) setCr0(res);
    };
    // X-form logic and shifts write rA from rS
    auto logic = [&](uint32_t res) {
        r_[a] = res;
        if (rc(w)) setCr0(res);
    };
    const uint32_t ca = carry() ? 1u : 0u;

    switch (xo9(w)) {
    case 266: addForm(ra, rb, 0, false); return;             // add
    case 10: addForm(ra, rb, 0, true); return;               // addc
    case 138: addForm(ra, rb, ca, true); return;             // adde
    case 234: addForm(ra, 0xFFFFFFFFu, ca, true); return;    // addme
    case 202: addForm(ra, 0, ca, true); return;              // addze
    case 40: addForm(~ra, rb, 1, false); return;             // subf
    case 8: addForm(~ra, rb, 1, true); return;               // subfc
    case 136: addForm(~ra, rb, ca, true); return;            // subfe
    case 232: addForm(~ra, 0xFFFFFFFFu, ca, true); return;   // subfme
    case 200: addForm(~ra, 0, ca, true); return;             // subfze
    case 104: addForm(~ra, 0, 1, false); return;             // neg: OV for $8000_0000 alone
    case 235: {  // mullw: OV when the product does not fit 32 bits
        const int64_t p = int64_t(int32_t(ra)) * int32_t(rb);
        r_[d] = uint32_t(p);
        if (oe(w)) setOverflow(p != int64_t(int32_t(p)));
        if (rc(w)) setCr0(r_[d]);
        return;
    }
    case 75:  // mulhw
        if (oe(w)) break;  // no XO form with OE: bit 21 is part of the opcode
        r_[d] = uint32_t(uint64_t(int64_t(int32_t(ra)) * int32_t(rb)) >> 32);
        if (rc(w)) setCr0(r_[d]);
        return;
    case 11:  // mulhwu
        if (oe(w)) break;
        r_[d] = uint32_t((uint64_t(ra) * rb) >> 32);
        if (rc(w)) setCr0(r_[d]);
        return;
    case 491:    // divw
    case 459: {  // divwu
        const bool isSigned = xo9(w) == 491;
        if (rb == 0 || (isSigned && ra == 0x80000000u && rb == 0xFFFFFFFFu))
            notBuilt("a divide the 601 manual leaves undefined");
        r_[d] = isSigned ? uint32_t(int32_t(ra) / int32_t(rb)) : ra / rb;
        if (oe(w)) setOverflow(false);
        if (rc(w)) setCr0(r_[d]);
        return;
    }
    // --- the 601's POWER arithmetic (601UM ch. 10) ---
    case 107: {  // mul: product bits 0-31 to rD, 32-63 to MQ; CR0 from MQ
        const int64_t p = int64_t(int32_t(ra)) * int32_t(rb);
        r_[d] = uint32_t(uint64_t(p) >> 32);
        mq_ = uint32_t(p);
        if (oe(w)) setOverflow(p != int64_t(int32_t(p)));
        if (rc(w)) setCr0(mq_);
        return;
    }
    case 264: {  // doz: rB - rA, or 0 when rA > rB; OV on positive overflow
        const int64_t diff = int64_t(int32_t(rb)) - int32_t(ra);
        const bool zero = int32_t(ra) > int32_t(rb);
        r_[d] = zero ? 0u : uint32_t(diff);
        if (oe(w)) setOverflow(!zero && diff > INT32_MAX);
        if (rc(w)) setCr0(r_[d]);
        return;
    }
    case 331:    // div: (rA || MQ) / rB, remainder to MQ; CR0 from the remainder
    case 363: {  // divs: rA / rB
        const bool wide = xo9(w) == 331;
        const int64_t dividend = wide ? int64_t((uint64_t(ra) << 32) | mq_) : int64_t(int32_t(ra));
        const int64_t divisor = int32_t(rb);
        const bool minByMinusOne = dividend == INT32_MIN && divisor == -1;
        if (minByMinusOne) {
            // "MQ is cleared to zero and -2^31 is placed in rD"
            r_[d] = 0x80000000u;
            mq_ = 0;
        } else {
            if (divisor == 0 || (dividend == INT64_MIN && divisor == -1))
                notBuilt("a POWER divide the 601 manual leaves undefined");
            const int64_t q = dividend / divisor;
            if (q != int64_t(int32_t(q))) notBuilt("a POWER divide the 601 manual leaves undefined");
            r_[d] = uint32_t(q);
            mq_ = uint32_t(dividend % divisor);
        }
        if (oe(w)) setOverflow(minByMinusOne);
        if (rc(w)) setCr0(mq_);
        return;
    }
    case 360: {  // abs: $8000_0000 stays, with OV
        const bool most = ra == 0x80000000u;
        r_[d] = int32_t(ra) < 0 && !most ? uint32_t(-int32_t(ra)) : ra;
        if (oe(w)) setOverflow(most);
        if (rc(w)) setCr0(r_[d]);
        return;
    }
    case 488: {  // nabs: never overflows
        r_[d] = int32_t(ra) > 0 ? uint32_t(-int32_t(ra)) : ra;
        if (oe(w)) xer_ &= ~xer601::kOV;
        if (rc(w)) setCr0(r_[d]);
        return;
    }
    default:
        break;
    }

    switch (xo10(w)) {
    case 0: {  // cmp
        const int32_t x = int32_t(ra), y = int32_t(rb);
        setCrField(crfD(w), (x < y ? 8u : x > y ? 4u : 2u) | ((xer_ & xer601::kSO) ? 1u : 0u));
        return;
    }
    case 32:  // cmpl
        setCrField(crfD(w), (ra < rb ? 8u : ra > rb ? 4u : 2u) | ((xer_ & xer601::kSO) ? 1u : 0u));
        return;
    case 4: trap(d, ra, rb); return;  // tw
    case 28: logic(rs & rb); return;      // and
    case 60: logic(rs & ~rb); return;     // andc
    case 444: logic(rs | rb); return;     // or
    case 412: logic(rs | ~rb); return;    // orc
    case 316: logic(rs ^ rb); return;     // xor
    case 476: logic(~(rs & rb)); return;  // nand
    case 124: logic(~(rs | rb)); return;  // nor
    case 284: logic(~(rs ^ rb)); return;  // eqv
    case 954: logic(uint32_t(int32_t(int8_t(rs)))); return;   // extsb
    case 922: logic(uint32_t(int32_t(int16_t(rs)))); return;  // extsh
    case 26: {  // cntlzw
        unsigned n = 0;
        while (n < 32 && !(rs & (0x80000000u >> n))) ++n;
        logic(n);
        return;
    }
    // shifts by rB[26-31]: amounts 32-63 give zero (601UM slwx, srwx)
    case 24: logic((rb & 0x20) ? 0u : rs << (rb & 31)); return;  // slw
    case 536: logic((rb & 0x20) ? 0u : rs >> (rb & 31)); return;  // srw
    case 792: {  // sraw: CA when negative and ones shift out
        const unsigned n = rb & 0x3F;
        const int32_t s = int32_t(rs);
        uint32_t res;
        bool out;
        if (n >= 32) {
            res = s < 0 ? 0xFFFFFFFFu : 0u;
            out = s < 0 && rs != 0;
        } else {
            res = uint32_t(s >> n);
            out = s < 0 && n && (rs & ((1u << n) - 1));
        }
        setCarry(out);
        logic(res);
        return;
    }
    case 824: {  // srawi
        const unsigned n = b;
        const int32_t s = int32_t(rs);
        setCarry(s < 0 && n && (rs & ((1u << n) - 1)));
        logic(uint32_t(s >> n));
        return;
    }
    case 19: r_[d] = cr_; return;  // mfcr
    case 144: {  // mtcrf: CRM selects fields, bit 12 of the word is field 0
        const unsigned crm = (w >> 12) & 0xFF;
        uint32_t m = 0;
        for (unsigned f = 0; f < 8; ++f)
            if (crm & (0x80u >> f)) m |= 0xF0000000u >> (4 * f);
        cr_ = (cr_ & ~m) | (rs & m);
        return;
    }
    case 512:  // mcrxr: XER[0-3] to the field, then cleared
        setCrField(crfD(w), xer_ >> 28);
        xer_ &= 0x0FFFFFFFu;
        return;
    case 339: moveFromSpr(w); return;  // mfspr
    case 467: moveToSpr(w); return;    // mtspr
    case 83:  // mfmsr
        requireSupervisor();
        r_[d] = msr_;
        return;
    case 146:  // mtmsr
        requireSupervisor();
        msr_ = rs & msr601::kImplemented;
        forgetTranslations();
        checkFloatEnabledByMsr();
        return;
    case 595:  // mfsr
        requireSupervisor();
        r_[d] = sr_[(w >> 16) & 15];
        return;
    case 659:  // mfsrin
        requireSupervisor();
        r_[d] = sr_[rb >> 28];
        return;
    case 210:  // mtsr
        requireSupervisor();
        sr_[(w >> 16) & 15] = rs;
        forgetTranslations();
        purgeItlb();
        return;
    case 242:  // mtsrin
        requireSupervisor();
        sr_[rb >> 28] = rs;
        forgetTranslations();
        purgeItlb();
        return;
    case 598: case 854:  // sync, eieio: an address-only transaction (601UM table 4-5)
        addressOnly(0);
        return;
    case 371: case 370: case 566:  // mftb, tlbia, tlbsync: not on the 601 (601UM 10.3)
        illegal();
    // --- the 601's POWER masks and shifts (601UM table 3-9 and ch. 10) ---
    case 29: logic(mask(rs & 31, rb & 31)); return;           // maskg: rlwinm's wrapping mask
    case 541: logic((rs & rb) | (ra & ~rb)); return;          // maskir
    case 537: {  // rrib: rS bit 0 rotated right into rA
        const unsigned n = rb & 31;
        logic((ra & ~(0x80000000u >> n)) | ((rs & 0x80000000u) >> n));
        return;
    }
    case 531:  // clcs: 64 for the four defined selectors
        if (a < 12 || a > 15 || rc(w)) notBuilt("a clcs the 601 manual leaves undefined");
        r_[d] = 64;
        return;
    case 153: case 217: case 184: case 248: case 216: case 152:
    case 665: case 729: case 696: case 760: case 728: case 664:
    case 921: case 952: case 920:
        powerShift(w);
        return;
    default:
        illegal();
    }
}

}  // namespace happymac
