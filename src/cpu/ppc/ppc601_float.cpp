// ppc601_float.cpp - the 601's floating-point loads, stores, register moves and fpscr
// references: PowerPC 601 RISC Microprocessor User's Manual, 2.2.3, 3.5.8 to 3.5.10, 5.4.6, ch. 10

#include "happymac/cpu/ppc/ppc601.hpp"

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {

// --- the double format ---
constexpr uint64_t kSign = 1ull << 63;
constexpr unsigned kFractionBits = 52;
constexpr uint32_t kExponentMask = 0x7FF;
// a single's word[2-31] sits at bits 5-34 of a double (601UM 3.5.9.1)
constexpr unsigned kSingleLowShift = 29;
constexpr uint32_t kSingleLow = 0x3FFFFFFFu;
// stfs stores without denormalizing above this exponent (601UM 3.5.10.1)
constexpr uint32_t kStoreNormalExponent = 896;
// and denormalizes from this one up to 896
constexpr uint32_t kStoreDenormalExponent = 874;
constexpr int kSingleMinExponent = -126;
constexpr int kDoubleBias = 1023;
// mffs: bits 0-31 of frD on the 601 (601UM mffs)
constexpr uint64_t kMffsHigh = 0xFFF80000ull << 32;

// lfs: a single as the 601 converts it to double (601UM 3.5.9.1)
uint64_t singleToDouble(uint32_t word) {
    const uint64_t top = word >> 30;  // word[0-1]
    const uint32_t exponent = (word >> 23) & 0xFF;
    const uint64_t low = uint64_t(word & kSingleLow) << kSingleLowShift;
    if (exponent > 0 && exponent < 255) {
        // word[1] then three copies of its complement
        const uint64_t notBit1 = ((word >> 30) & 1) ? 0 : 7;
        return (top << 62) | (notBit1 << 59) | low;
    }
    if (exponent == 255 || (word & 0x7FFFFF) == 0) {
        // infinity, nan and zero: three copies of word[1]
        const uint64_t bit1 = ((word >> 30) & 1) ? 7 : 0;
        return (top << 62) | (bit1 << 59) | low;
    }
    // a denormalized single, normalized
    int exp = kSingleMinExponent;
    uint64_t fraction = word & 0x7FFFFF;  // 0.word[9-31], binary point above bit 22
    while (!(fraction & (1u << 23))) {
        fraction <<= 1;
        --exp;
    }
    fraction &= 0x7FFFFF;
    return (uint64_t(word >> 31) << 63) | (uint64_t(exp + kDoubleBias) << kFractionBits) |
           (fraction << (kFractionBits - 23));
}

}  // namespace

// --- the fpscr ---

void Ppc601::requireFloatingPoint() {
    if (!(msr_ & msr601::kFP)) raise(Ppc601Vector::FloatingPointUnavailable, pc_, 0);
}

// fx goes to 1 when an exception bit goes 0 to 1; fex and vx are sums (601UM table 2-1)
void Ppc601::setFpscr(uint32_t v, uint32_t before) {
    v &= kFpscrImplemented;
    if (v & ~before & kExceptionBits) v |= kFx;
    v &= ~(kFex | kVx);
    if (v & kInvalidBits) v |= kVx;
    if (((v & kVx) && (v & kVe)) || ((v & kOx) && (v & kOe)) || ((v & kUx) && (v & kUe)) ||
        ((v & kZx) && (v & kZe)) || ((v & kXx) && (v & kXe)))
        v |= kFex;
    fpscr_ = v;
    // with fe0 or fe1 set, a program exception once it completes (601UM 5.4.7)
    if ((fpscr_ & kFex) && (msr_ & (msr601::kFE0 | msr601::kFE1)))
        floatEnabled_ = srr1601::kFloatingPointEnabled;
}

// mtmsr or rfi enabling fe0/fe1 with fex set takes it next (pem table 6-16)
void Ppc601::checkFloatEnabledByMsr() {
    if ((fpscr_ & kFex) && (msr_ & (msr601::kFE0 | msr601::kFE1)))
        floatEnabled_ = srr1601::kFloatingPointEnabled | srr1601::kSubsequentAddress;
}

// --- access checks (601UM 5.4.6.1, 5.4.6.2) ---

void Ppc601::checkFloatAccess(uint32_t ea, unsigned bytes) {
    // fp to an i/o controller interface segment always takes an alignment exception
    if (inIoControllerSegment(ea)) alignment(ea);
    const uint32_t last = ea + bytes - 1;
    if ((ea >> kSegmentShift) != (last >> kSegmentShift)) alignment(ea);
    // with msr[dt] set, crossing 4 kb does too, bat or no bat (601UM 5.4.6.1.4)
    constexpr unsigned kPageShift = 12;
    if ((msr_ & msr601::kDT) && (ea >> kPageShift) != (last >> kPageShift)) alignment(ea);
    // little-endian: any misaligned operand (601UM 2.4.5.2)
    if (littleEndian() && ea % bytes) alignment(ea);
}

uint64_t Ppc601::loadDouble(uint32_t ea) {
    checkFloatAccess(ea, 8);
    dataBreakpoint(ea, 8, false);
    if (ea % 8 == 0) {  // a double word is the same in either endian mode (601UM 2.4.3.1)
        const uint32_t physical = translateData(ea, false);
        return readPhysical(physical, 8, accessWim_);
    }
    return readMisaligned(ea, 8);
}

void Ppc601::storeDouble(uint32_t ea, uint64_t value) {
    checkFloatAccess(ea, 8);
    dataBreakpoint(ea, 8, true);
    if (ea % 8 == 0) {
        const uint32_t physical = translateData(ea, true);
        writePhysical(physical, 8, value, accessWim_);
        return;
    }
    writeMisaligned(ea, 8, value);
}

// --- loads and stores ---

// kind: 0 lfs, 1 lfd, 2 stfs, 3 stfd; the same order in both encodings
void Ppc601::floatTransfer(unsigned kind, uint32_t ea, unsigned s) {
    switch (kind) {
    case 0:
        checkFloatAccess(ea, 4);
        f_[s] = singleToDouble(load(ea, 4));
        return;
    case 1: f_[s] = loadDouble(ea); return;
    case 2: {
        checkFloatAccess(ea, 4);
        const uint64_t x = f_[s];
        const uint32_t exponent = uint32_t(x >> kFractionBits) & kExponentMask;
        if (exponent > kStoreNormalExponent || (x & ~kSign) == 0) {
            // word[0-1] = frS[0-1], word[2-31] = frS[5-34] (601UM 3.5.10.1)
            store(ea, 4, (uint32_t(x >> 62) << 30) | (uint32_t(x >> kSingleLowShift) & kSingleLow));
            return;
        }
        // 601UM 3.5.10.1 leaves a smaller exponent's result undefined
        if (exponent < kStoreDenormalExponent) notBuilt("stfs of a value too small for a single");
        int exp = int(exponent) - kDoubleBias;
        uint64_t fraction = (1ull << kFractionBits) | (x & ((1ull << kFractionBits) - 1));
        while (exp < kSingleMinExponent) {
            fraction >>= 1;
            ++exp;
        }
        // word[1-8] = 0, word[9-31] = frac[1-23]
        store(ea, 4, (uint32_t(x >> 63) << 31) | (uint32_t(fraction >> (kFractionBits - 23)) & 0x7FFFFFu));
        return;
    }
    default: storeDouble(ea, f_[s]); return;
    }
}

// d-form, opcodes 48-55: lfs lfsu lfd lfdu stfs stfsu stfd stfdu
void Ppc601::executeFloatLoadStoreD(uint32_t w) {
    requireFloatingPoint();
    const unsigned op = opcode(w), a = rA(w);
    const bool update = op & 1;
    // update forms use (rA), as the 601's pseudocode writes them (601UM lfdu)
    const uint32_t ea = ((update || a) ? r_[a] : 0) + uint32_t(simm(w));
    floatTransfer((op - 48) >> 1, ea, rD(w));
    // rA=0: the access happens, r0 is not updated (601UM 3.5.9)
    if (update && a != 0) r_[a] = ea;
}

// x-form, opcode 31: lfsx lfsux lfdx lfdux stfsx stfsux stfdx stfdux (535 to 759, 32 apart)
void Ppc601::executeFloatLoadStore31(uint32_t w) {
    requireFloatingPoint();
    // rc=1 writes an undefined value into cr1 (601UM 3.5.9)
    if (rc(w)) notBuilt("floating-point load or store with Rc=1");
    const unsigned step = (xo10(w) - 535) >> 5, a = rA(w);
    const bool update = step & 1;
    const uint32_t ea = ((update || a) ? r_[a] : 0) + r_[rB(w)];
    floatTransfer(step >> 1, ea, rD(w));
    if (update && a != 0) r_[a] = ea;
}

// --- opcode 63: register moves, the fpscr, and the arithmetic's dispatch ---

void Ppc601::executeGroup63(uint32_t w) {
    requireFloatingPoint();
    const unsigned d = rD(w), b = rB(w);
    const uint32_t before = fpscr_;
    switch (xo10(w)) {
    case 72: f_[d] = f_[b]; break;            // fmr
    case 40: f_[d] = f_[b] ^ kSign; break;    // fneg
    case 264: f_[d] = f_[b] & ~kSign; break;  // fabs
    case 136: f_[d] = f_[b] | kSign; break;   // fnabs
    case 583: f_[d] = kMffsHigh | fpscr_; break;  // mffs
    case 64: {  // mcrfs: the field to cr, its exception bits cleared (601UM mcrfs)
        const unsigned shift = 28 - 4 * ((w >> 18) & 7);
        setCrField(crfD(w), fpscr_ >> shift);
        setFpscr(fpscr_ & ~((0xFu << shift) & (kExceptionBits | kFx)), before);
        return;
    }
    case 134: {  // mtfsfi
        const unsigned shift = 28 - 4 * crfD(w);
        const uint32_t imm = (w >> 12) & 0xF;
        uint32_t v = (fpscr_ & ~(0xFu << shift)) | (imm << shift);
        // field 0: fx and ox from the operand, not the usual rule (601UM mtfsfi)
        setFpscr(v, shift == 28 ? (v | kExceptionBits) : before);
        if (shift == 28) fpscr_ = (fpscr_ & ~kFx) | (v & kFx);
        break;
    }
    case 711: {  // mtfsf
        const unsigned fm = (w >> 17) & 0xFF;
        uint32_t fieldMask = 0;
        for (unsigned i = 0; i < 8; ++i)
            if (fm & (0x80u >> i)) fieldMask |= 0xF0000000u >> (4 * i);
        const uint32_t v = (fpscr_ & ~fieldMask) | (uint32_t(f_[b]) & fieldMask);
        const bool field0 = fm & 0x80;
        setFpscr(v, field0 ? (v | kExceptionBits) : before);
        if (field0) fpscr_ = (fpscr_ & ~kFx) | (v & kFx);
        break;
    }
    case 70:    // mtfsb0
    case 38: {  // mtfsb1; fex and vx are not set or cleared this way
        const uint32_t bit = fpscrBit(d);
        if (bit == kFex || bit == kVx) break;
        setFpscr(xo10(w) == 38 ? (fpscr_ | bit) : (fpscr_ & ~bit), before);
        break;
    }
    case 0: floatCompare(w, false); return;            // fcmpu
    case 32: floatCompare(w, true); return;            // fcmpo
    case 12: floatRoundToSingle(w); return;            // frsp
    case 14: floatConvertToInteger(w, false); return;  // fctiw
    case 15: floatConvertToInteger(w, true); return;   // fctiwz
    default: {
        // a-form: fdiv fsub fadd fmul fmsub fmadd fnmsub fnmadd
        const unsigned xo5 = (w >> 1) & 31;
        if (xo5 == 18 || xo5 == 20 || xo5 == 21 || xo5 == 25 || xo5 >= 28) {
            floatArithmetic(w, false);
            return;
        }
        // fsqrt, fsel, frsqrte and the rest are not on the 601 (601UM 10.3)
        illegal();
    }
    }
    if (rc(w)) setCr1FromFpscr();
}

}  // namespace happymac
