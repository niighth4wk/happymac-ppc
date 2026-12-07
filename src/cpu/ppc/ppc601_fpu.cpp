// ppc601_fpu.cpp - the 601's floating-point arithmetic, rounding, conversion and compares
// references: PowerPC 601 RISC Microprocessor User's Manual, 2.5, 5.4.7 and ch. 10;
// PowerPC Microprocessor Family: The Programming Environments (32-bit), appendix D

#include <algorithm>
#include <bit>
#include <utility>

#include "happymac/cpu/ppc/ppc601.hpp"

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {

using Wide = unsigned __int128;

// --- the double format ---
constexpr uint64_t kSign = 1ull << 63;
constexpr unsigned kFractionBits = 52;
constexpr uint64_t kFraction = (1ull << kFractionBits) - 1;
constexpr uint64_t kQuietBit = 1ull << 51;                  // the fraction's high bit (601UM 2.5.2.7)
constexpr uint64_t kExponentAll = 0x7FFull << kFractionBits;
constexpr uint64_t kGeneratedQnan = 0x7FF8000000000000ull;  // figure 2-49
constexpr int kDoubleBias = 1023;
// a single held in an fpr: the low 29 fraction bits are zero (figure 2-50)
constexpr uint64_t kSingleLowBits = (1ull << 29) - 1;
// fctiw's bits 0-31 on the 601 (601UM 2.5.2.7)
constexpr uint64_t kConvertHigh = 0xFFF80000ull << 32;

bool isNan(uint64_t x) { return (x & kExponentAll) == kExponentAll && (x & kFraction); }
bool isSnan(uint64_t x) { return isNan(x) && !(x & kQuietBit); }
bool isInfinity(uint64_t x) { return (x & ~kSign) == kExponentAll; }
bool isZero(uint64_t x) { return (x & ~kSign) == 0; }
bool negative(uint64_t x) { return (x & kSign) != 0; }

// --- result classes, for fprf (601UM table 2-2) ---
enum class Class { Qnan, Infinity, Normal, Denormal, Zero };
uint32_t fprfCode(Class c, bool sign) {
    switch (c) {
    case Class::Qnan: return 0x11;
    case Class::Infinity: return sign ? 0x09 : 0x05;
    case Class::Normal: return sign ? 0x08 : 0x04;
    case Class::Denormal: return sign ? 0x18 : 0x14;
    default: return sign ? 0x12 : 0x02;
    }
}

// --- the two formats a result can take (601UM 2.5.1, table 2-32) ---
struct Format {
    unsigned precision;  // significand bits
    int minExponent, maxExponent;
    int adjust;          // the enabled overflow and underflow adjustment (5.4.7.4.1, 5.4.7.5.1)
};
constexpr Format kDouble{53, -1022, 1023, 1536};
constexpr Format kSingle{24, -126, 127, 192};

// a finite value as significand times a power of two; denormals need no prenormalizing here
struct Value {
    bool sign = false;
    Wide m = 0;  // zero for a zero
    int e = 0;   // value = m * 2^e
};
Value unpack(uint64_t x) {
    const unsigned biased = unsigned(x >> kFractionBits) & 0x7FF;
    Value v;
    v.sign = negative(x);
    v.m = (x & kFraction) | (biased ? (1ull << kFractionBits) : 0);
    v.e = (biased ? int(biased) : 1) - kDoubleBias - int(kFractionBits);
    return v;
}

unsigned topBit(Wide m) {
    const uint64_t high = uint64_t(m >> 64);
    return high ? 127u - unsigned(std::countl_zero(high)) : 63u - unsigned(std::countl_zero(uint64_t(m)));
}

// shift right, the bits shifted out ored into bit 0: the sticky bit (2.5.1)
Wide shiftSticky(Wide m, unsigned n) {
    if (n == 0) return m;
    if (n >= 127) return m ? 1 : 0;
    return (m >> n) | ((m & ((Wide(1) << n) - 1)) ? 1 : 0);
}

constexpr unsigned kTowardMinusInfinity = 3;

// a sum, exact but for a sticky bit far below any rounding point
Value add(Value a, Value b, unsigned mode) {
    if (a.m == 0 && b.m == 0) {
        // equal signs keep theirs; otherwise +0, or -0 toward minus infinity (601UM 2.5.3)
        Value z;
        z.sign = a.sign == b.sign ? a.sign : mode == kTowardMinusInfinity;
        return z;
    }
    if (a.m == 0) return b;
    if (b.m == 0) return a;
    // both up to bit 125; the smaller exponent's shifted right with sticky
    constexpr unsigned kTop = 125;
    for (Value* v : {&a, &b}) {
        const unsigned up = kTop - topBit(v->m);
        v->m <<= up;
        v->e -= int(up);
    }
    if (a.e < b.e) std::swap(a, b);
    b.m = shiftSticky(b.m, unsigned(std::min(a.e - b.e, 127)));
    Value r;
    r.e = a.e;
    if (a.sign == b.sign) {
        r.m = a.m + b.m;
        r.sign = a.sign;
    } else {
        r.m = a.m >= b.m ? a.m - b.m : b.m - a.m;
        r.sign = a.m >= b.m ? a.sign : b.sign;
    }
    if (r.m == 0) r.sign = mode == kTowardMinusInfinity;
    return r;
}

Value multiply(const Value& a, const Value& b) {
    Value r;
    r.sign = a.sign != b.sign;
    r.m = a.m * b.m;  // 53 by 53 bits: exact
    r.e = a.e + b.e;
    return r;
}

Value divide(Value a, const Value& b) {
    Value r;
    r.sign = a.sign != b.sign;
    if (a.m == 0) return r;
    // the dividend up to bit 126: over 70 quotient bits, the remainder sticky
    const unsigned up = 126 - topBit(a.m);
    a.m <<= up;
    r.m = (a.m / b.m) | ((a.m % b.m) ? 1 : 0);
    r.e = a.e - int(up) - b.e;
    return r;
}

// drop the low n bits of m by mode: the kept part, and whether it was inexact or incremented
struct Kept {
    Wide q = 0;
    bool inexact = false, incremented = false;
};
Kept keep(Wide m, bool sign, unsigned n, unsigned mode) {
    Kept k;
    if (n == 0) {
        k.q = m;
        return k;
    }
    Wide rem, half;
    if (n >= 128) {
        // all of m is below half an lsb
        k.q = 0;
        rem = m;
        half = Wide(1) << 127;
    } else {
        k.q = m >> n;
        rem = m & ((Wide(1) << n) - 1);
        half = Wide(1) << (n - 1);
    }
    k.inexact = rem != 0;
    if (k.inexact) {
        switch (mode) {
        case 0: k.incremented = rem > half || (rem == half && (k.q & 1)); break;  // nearest, even
        case 1: break;                                                              // toward zero
        case 2: k.incremented = !sign; break;                                       // toward +inf
        default: k.incremented = sign; break;                                       // toward -inf
        }
    }
    if (k.incremented) ++k.q;
    return k;
}

// sign, q * 2^x as a double; the value fits the double format
uint64_t encode(bool sign, Wide q, int x) {
    const uint64_t s = sign ? kSign : 0;
    if (q == 0) return s;
    const unsigned t = topBit(q);
    const int lead = x + int(t);
    if (lead >= 1 - kDoubleBias) {
        const uint64_t fraction = t >= kFractionBits ? uint64_t(q >> (t - kFractionBits))
                                                     : uint64_t(q << (kFractionBits - t));
        return s | (uint64_t(lead + kDoubleBias) << kFractionBits) | (fraction & kFraction);
    }
    // a double denormal: its lsb weighs 2^-1074
    const int shift = x - (1 - kDoubleBias - int(kFractionBits));
    return s | uint64_t(shift >= 0 ? (q << shift) : (q >> -shift));
}

// --- one rounding of an infinitely precise result (2.5.1, 2.5.6, 5.4.7.4, 5.4.7.5) ---
struct Rounded {
    uint64_t bits = 0;
    uint32_t flags = 0;  // exception bits raised
    Class cls = Class::Zero;
    bool fr = false, fi = false;
};
Rounded roundResult(const Value& v, const Format& f, uint32_t fpscr) {
    const unsigned mode = fpscr & kRnMask;
    Rounded r;
    if (v.m == 0) {
        r.bits = v.sign ? kSign : 0;
        return r;
    }
    // tiny: below the format's smallest normal, before rounding (5.4.7.5)
    const bool tiny = v.e + int(topBit(v.m)) < f.minExponent;
    const bool underflowEnabled = (fpscr & kUe) != 0;
    int e = v.e;
    if (tiny && underflowEnabled) e += f.adjust;
    // the lsb kept: precision bits below the leading one, or a denormal's fixed lsb
    const int lsb = (tiny && !underflowEnabled) ? f.minExponent - int(f.precision) + 1
                                                : e + int(topBit(v.m)) - int(f.precision) + 1;
    Kept k;
    if (lsb > e) {
        k = keep(v.m, v.sign, unsigned(std::min(lsb - e, 200)), mode);
        e = lsb;
    } else {
        k.q = v.m;
    }
    // overflow: the rounded magnitude past the largest finite number (5.4.7.4)
    const bool overflow = k.q != 0 && e + int(topBit(k.q)) > f.maxExponent;
    if (overflow && !(fpscr & kOe)) {
        r.flags = kOx | kXx;
        const bool toInfinity = mode == 0 || (mode == 2 && !v.sign) || (mode == kTowardMinusInfinity && v.sign);
        if (toInfinity) {
            r.bits = (v.sign ? kSign : 0) | kExponentAll;
            r.cls = Class::Infinity;
        } else {
            r.bits = encode(v.sign, (Wide(1) << f.precision) - 1, f.maxExponent - int(f.precision) + 1);
            r.cls = Class::Normal;
        }
        // fi records a disabled overflow (table 5-17); fr is cleared (5.4.7.4.1)
        r.fi = true;
        return r;
    }
    if (overflow) {
        r.flags |= kOx;
        e -= f.adjust;
    }
    if (tiny && (underflowEnabled || k.inexact)) r.flags |= kUx;  // enabled: tiny; disabled: and inexact
    if (k.inexact) r.flags |= kXx;
    r.fi = k.inexact;
    r.fr = k.incremented;
    r.bits = encode(v.sign, k.q, e);
    // an enabled underflow's adjusted result is a normal number (5.4.7.5.1)
    if (k.q != 0)
        r.cls = !(tiny && underflowEnabled) && e + int(topBit(k.q)) < f.minExponent ? Class::Denormal
                                                                                     : Class::Normal;
    return r;
}

// a value a single holds exactly: what single-precision arithmetic requires of its operands (2.5.5)
bool singleHolds(uint64_t x) {
    if (isNan(x)) return (x & kSingleLowBits) == 0;
    if (isInfinity(x) || isZero(x)) return true;
    Value v = unpack(x);
    const unsigned low = unsigned(std::countr_zero(uint64_t(v.m)));
    v.m >>= low;
    v.e += int(low);
    return topBit(v.m) < kSingle.precision && v.e + int(topBit(v.m)) <= kSingle.maxExponent &&
           v.e >= kSingle.minExponent - int(kSingle.precision) + 1;
}

enum : unsigned { kFdiv = 18, kFsub = 20, kFadd = 21, kFmul = 25, kFmsub = 28, kFmadd = 29, kFnmsub = 30,
                  kFnmadd = 31 };

}  // namespace

// --- results into frD and the fpscr ---

// an instruction that delivers a result: fr, fi and fprf replaced, exception bits added
void Ppc601::deliverFloat(unsigned d, uint64_t bits, uint32_t flags, uint32_t fprf, bool fr, bool fi, bool rc) {
    const uint32_t before = fpscr_;
    f_[d] = bits;
    uint32_t v = (fpscr_ & ~(kFr | kFi | kFprf)) | flags | (fprf << kFprfShift);
    if (fr) v |= kFr;
    if (fi) v |= kFi;
    setFpscr(v, before);
    if (rc) setCr1FromFpscr();
}

// an exception that leaves frD and fprf alone: enabled invalid or zero divide (5.4.7.2.1, 5.4.7.3.1)
void Ppc601::suppressFloat(uint32_t flags, bool rc) {
    const uint32_t before = fpscr_;
    setFpscr((fpscr_ | flags) & ~(kFr | kFi), before);
    if (rc) setCr1FromFpscr();
}

// --- the arithmetic instructions (a-form, opcodes 59 and 63) ---

void Ppc601::floatArithmetic(uint32_t w, bool singleFormat) {
    const unsigned d = rD(w), xo = (w >> 1) & 31;
    const uint64_t a = f_[rA(w)], b = f_[rB(w)], c = f_[(w >> 6) & 31];
    const bool usesB = xo != kFmul, product = xo == kFmul || xo >= kFmsub;
    if (singleFormat &&
        (!singleHolds(a) || (usesB && !singleHolds(b)) || (product && !singleHolds(c))))
        notBuilt("single-precision arithmetic on an operand a single cannot hold");
    const bool negateResult = xo == kFnmadd || xo == kFnmsub;
    const unsigned mode = fpscr_ & kRnMask;
    const bool rc = ppc::rc(w);
    const uint64_t narrow = singleFormat ? ~kSingleLowBits : ~0ull;

    auto invalidResult = [&](uint32_t which, uint64_t quiet) {
        if (fpscr_ & kVe) return suppressFloat(which, rc);
        deliverFloat(d, quiet & narrow, which, fprfCode(Class::Qnan, false), false, false, rc);
    };
    auto infinite = [&](bool sign, uint32_t flags = 0) {
        const bool s = sign != negateResult;
        deliverFloat(d, (s ? kSign : 0) | kExponentAll, flags, fprfCode(Class::Infinity, s), false, false, rc);
    };

    // --- nans: frA, then frB, then frC (2.5.2.7); an snan is quieted ---
    uint32_t invalid = 0;
    if (isSnan(a) || (usesB && isSnan(b)) || (product && isSnan(c))) invalid |= kVxSnan;
    const uint64_t factor = product ? c : b;
    // inf * 0 is invalid with an snan beside it too (5.4.7.1)
    if (product && ((isInfinity(a) && isZero(factor)) || (isZero(a) && isInfinity(factor)))) invalid |= kVxImz;
    uint64_t nan = 0;
    if (isNan(a)) nan = a;
    else if (usesB && isNan(b)) nan = b;
    else if (product && isNan(c)) nan = c;
    if (nan && !invalid) {
        deliverFloat(d, (nan | kQuietBit) & narrow, 0, fprfCode(Class::Qnan, false), false, false, rc);
        return;
    }
    if (invalid) return invalidResult(invalid, nan ? (nan | kQuietBit) : kGeneratedQnan);

    // --- infinities and zero divides ---
    const bool subtractB = xo == kFsub || xo == kFmsub || xo == kFnmsub;
    const uint64_t addend = usesB ? (subtractB ? b ^ kSign : b) : 0;
    if (xo == kFdiv) {
        if (isInfinity(a) && isInfinity(b)) return invalidResult(kVxIdi, kGeneratedQnan);
        if (isZero(a) && isZero(b)) return invalidResult(kVxZdz, kGeneratedQnan);
        if (isZero(b) && !isInfinity(a)) {
            if (fpscr_ & kZe) return suppressFloat(kZx, rc);
            return infinite(negative(a) != negative(b), kZx);
        }
        if (isInfinity(a)) return infinite(negative(a) != negative(b));
    } else if (product) {
        if (isInfinity(a) || isInfinity(c)) {
            const bool productSign = negative(a) != negative(c);
            if (xo != kFmul && isInfinity(addend) && negative(addend) != productSign)
                return invalidResult(kVxIsi, kGeneratedQnan);
            return infinite(productSign);
        }
        if (xo != kFmul && isInfinity(addend)) return infinite(negative(addend));
    } else {
        if (isInfinity(a) && isInfinity(addend) && negative(a) != negative(addend))
            return invalidResult(kVxIsi, kGeneratedQnan);
        if (isInfinity(a)) return infinite(negative(a));
        if (isInfinity(addend)) return infinite(negative(addend));
    }

    // --- finite: the infinitely precise result, then one rounding (2.5.1, 2.5.1.1) ---
    Value v;
    switch (xo) {
    case kFdiv:
        if (isInfinity(b)) v.sign = negative(a) != negative(b);  // finite / infinity: a zero
        else v = divide(unpack(a), unpack(b));
        break;
    case kFadd:
    case kFsub: v = add(unpack(a), unpack(addend), mode); break;
    case kFmul: v = multiply(unpack(a), unpack(c)); break;
    default: v = add(multiply(unpack(a), unpack(c)), unpack(addend), mode); break;
    }
    Rounded r = roundResult(v, singleFormat ? kSingle : kDouble, fpscr_);
    // fnmadd and fnmsub: rounded, then negated (601UM fnmadd)
    if (negateResult) r.bits ^= kSign;
    deliverFloat(d, r.bits, r.flags, fprfCode(r.cls, negative(r.bits)), r.fr, r.fi, rc);
}

// --- frsp (appendix D.4.1 of the programming environments manual) ---

void Ppc601::floatRoundToSingle(uint32_t w) {
    const unsigned d = rD(w);
    const uint64_t b = f_[rB(w)];
    const bool rc = ppc::rc(w);
    if (isSnan(b)) {
        if (fpscr_ & kVe) return suppressFloat(kVxSnan, rc);
        return deliverFloat(d, (b | kQuietBit) & ~kSingleLowBits, kVxSnan, fprfCode(Class::Qnan, false), false,
                            false, rc);
    }
    if (isNan(b)) return deliverFloat(d, b & ~kSingleLowBits, 0, fprfCode(Class::Qnan, false), false, false, rc);
    if (isInfinity(b)) {
        // the model's infinity path sets frD and fprf and leaves fr and fi
        const uint32_t before = fpscr_;
        f_[d] = b;
        setFpscr((fpscr_ & ~kFprf) | (fprfCode(Class::Infinity, negative(b)) << kFprfShift), before);
        if (rc) setCr1FromFpscr();
        return;
    }
    const Rounded r = roundResult(unpack(b), kSingle, fpscr_);
    deliverFloat(d, r.bits, r.flags, fprfCode(r.cls, negative(r.bits)), r.fr, r.fi, rc);
}

// --- fctiw and fctiwz (appendix D.4.2 of the programming environments manual) ---

void Ppc601::floatConvertToInteger(uint32_t w, bool towardZero) {
    const unsigned d = rD(w);
    const uint64_t b = f_[rB(w)];
    const bool rc = ppc::rc(w);
    const unsigned mode = towardZero ? 1u : (fpscr_ & kRnMask);
    const uint32_t before = fpscr_;
    constexpr uint32_t kLargest = 0x7FFFFFFFu, kMostNegative = 0x80000000u;
    // fprf is undefined after a conversion: it is left as it was
    auto invalidConvert = [&](uint32_t which, uint32_t low) {
        if (!(fpscr_ & kVe)) f_[d] = kConvertHigh | low;
        setFpscr((fpscr_ | which | kVxCvi) & ~(kFr | kFi), before);
        if (rc) setCr1FromFpscr();
    };
    if (isNan(b)) return invalidConvert(isSnan(b) ? kVxSnan : 0, kMostNegative);
    const uint32_t outOfRange = negative(b) ? kMostNegative : kLargest;
    if (isInfinity(b)) return invalidConvert(0, outOfRange);
    // the model's large operand: a biased exponent past 1054, 2^32 and up
    constexpr unsigned kLargeExponent = 1054;
    if ((unsigned(b >> kFractionBits) & 0x7FF) > kLargeExponent) return invalidConvert(0, outOfRange);
    const Value v = unpack(b);
    Kept k;
    if (v.e < 0) k = keep(v.m, v.sign, unsigned(std::min(-v.e, 200)), mode);
    else k.q = v.m << v.e;
    if (k.q > (v.sign ? Wide(kMostNegative) : Wide(kLargest))) return invalidConvert(0, outOfRange);
    f_[d] = kConvertHigh | (v.sign ? uint32_t(0u - uint32_t(k.q)) : uint32_t(k.q));
    uint32_t value = fpscr_ & ~(kFr | kFi);
    if (k.incremented) value |= kFr;
    if (k.inexact) value |= kFi | kXx;
    setFpscr(value, before);
    if (rc) setCr1FromFpscr();
}

// --- fcmpu and fcmpo (601UM ch. 10) ---

void Ppc601::floatCompare(uint32_t w, bool ordered) {
    const uint64_t a = f_[rA(w)], b = f_[rB(w)];
    const uint32_t before = fpscr_;
    uint32_t v = fpscr_;
    uint32_t cc;
    if (isNan(a) || isNan(b)) {
        cc = 1;  // unordered
        const bool signaling = isSnan(a) || isSnan(b);
        if (signaling) v |= kVxSnan;
        // fcmpo: vxvc for a qnan, or an snan with invalid operation disabled
        if (ordered && (!signaling || !(fpscr_ & kVe))) v |= kVxVc;
    } else {
        const double x = std::bit_cast<double>(a), y = std::bit_cast<double>(b);
        cc = x < y ? 8u : x > y ? 4u : 2u;
    }
    setFpscr((v & ~kFpcc) | (cc << kFprfShift), before);
    setCrField(crfD(w), cc);
}

// --- opcode 59: single-precision arithmetic ---

void Ppc601::executeGroup59(uint32_t w) {
    requireFloatingPoint();
    switch ((w >> 1) & 31) {
    case kFdiv: case kFsub: case kFadd: case kFmul: case kFmsub: case kFmadd: case kFnmsub: case kFnmadd:
        floatArithmetic(w, true);
        return;
    default:
        // fres, fsqrts and the rest are not on the 601 (601UM 10.3)
        illegal();
    }
}

}  // namespace happymac
