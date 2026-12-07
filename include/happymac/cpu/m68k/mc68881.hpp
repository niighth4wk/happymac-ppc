// mc68881.hpp - the mc68881/mc68882 floating-point coprocessor
// references: MC68881/MC68882 Floating-Point Coprocessor User's Manual; M68040 User's Manual sec. 9

#pragma once

#include <array>
#include <cstdint>

namespace happymac {

// the 68881: eight extended registers, fpcr, fpsr, fpiar
// and the phase that FSAVE reports
class Mc68881 {
public:
    // a datum as the part holds it: sign, exponent, mantissa
    struct Extended {
        uint16_t signExponent = 0;
        uint16_t reserved = 0;
        uint64_t mantissa = 0;
    };

    // state frame version $1F (sec. 6.4.3, table 6-6)
    static constexpr uint8_t kVersion = 0x1F;
    // 68881 idle frame: 24 bytes (sec. 6.4.2.2)
    static constexpr uint8_t kIdleStateBytes = 0x18;
    // 68882 idle frame: 56 bytes (sec. 6.4.2.2)
    static constexpr uint8_t kIdleStateBytes882 = 0x38;

    // which part: 68881, 68882, or the 68040's fpu
    enum class Variant { Mc68881, Mc68882, Mc68040 };
    explicit Mc68881(Variant variant = Variant::Mc68881) : variant_(variant) {}
    Variant variant() const { return variant_; }
    uint8_t idleStateBytes() const {
        return variant_ == Variant::Mc68882 ? kIdleStateBytes882
                                            : kIdleStateBytes;
    }
    // null state format word $0018 (table 6-6)
    static constexpr uint16_t kNullFormatWord = 0x0018;

    // the phase FSAVE reports: reset or idle
    // no busy phase: instructions complete at once
    enum class Phase { Reset, Idle };

    // reset: NaNs in the data registers, control zero
    void reset();

    Phase phase() const { return phase_; }

    // the 68040 fpu's exceptional state (M68040UM 9.7)
    struct State040 {
        enum class Frame { Idle, Unimplemented, Busy };
        Frame frame = Frame::Idle;
        uint16_t cmdreg1b = 0;
        uint16_t cmdreg3b = 0;   ///< eleven bits, figure 9-11
        Extended etemp{};        ///< ETS, ETE, ETM
        Extended fptemp{};       ///< FPTS, FPTE, FPTM
        unsigned stag = 0;
        unsigned dtag = 0;
        // ETE15 and FPTE15 (M68040FPSP fpsp.h)
        bool ete15 = false;
        bool fpte15 = false;
        /// NMNEXC: "unsup,snan bits only" (fpsp.h; byte $38 of a busy frame).
        uint8_t nmnexc = 0;
        bool e1 = false;
        bool e3 = false;
        bool t = false;
        // WBTEMP: "an image of the intermediate result".
        bool wbts = false;
        uint16_t wbte = 0;       ///< WBTE[14-00]
        bool wbte15 = false;
        uint64_t wbtm = 0;       ///< WBTM[65-02]
        bool wbtm66 = false;
        bool wbtm1 = false;
        bool wbtm0 = false;
        bool sbit = false;
        uint32_t fpiarcu = 0;
        uint8_t cuSavepc = 0;    ///< seven bits
        /// The vector the next floating-point instruction takes, 0 for none.
        uint8_t pendingVector = 0;
    };
    State040& state040() { return state040_; }
    const State040& state040() const { return state040_; }
    // leaves the reset phase
    void markExecuted() { phase_ = Phase::Idle; }

    std::array<Extended, 8>& dataRegisters() { return fp_; }
    const std::array<Extended, 8>& dataRegisters() const { return fp_; }

    uint32_t controlRegister() const { return fpcr_; }
    uint32_t statusRegister() const { return fpsr_; }
    uint32_t instructionAddress() const { return fpiar_; }
    void setControlRegister(uint32_t v) { fpcr_ = v; }
    void setStatusRegister(uint32_t v) { fpsr_ = v; }
    void setInstructionAddress(uint32_t v) { fpiar_ = v; }

    // fpsr condition codes, bits 27-24 (sec. 4.4)
    bool conditionN() const { return (fpsr_ & (1u << 27)) != 0; }
    bool conditionZ() const { return (fpsr_ & (1u << 26)) != 0; }
    bool conditionInfinity() const { return (fpsr_ & (1u << 25)) != 0; }
    bool conditionNan() const { return (fpsr_ & (1u << 24)) != 0; }

    // a datum as a host long double (sec. 3.2)
    static long double value(const Extended& e);
    static Extended fromValue(long double v);

    // condition codes from a result (sec. 4.4, table 4-21)
    void setConditionCodes(long double result);
    /// The same, for a result the part holds but has not converted.
    void setConditionCodes(const Extended& result);

    // round as the fpcr says (sec. 4.6.1)
    long double round(long double v) const;

    // one of the 32 predicates (table 4-22)
    bool evaluate(unsigned predicate, bool& signalsUnordered) const;

    // an enabled exception, reported on the next instruction (sec. 6.1)
    uint8_t pendingVector() const { return pendingVector_; }
    void setPendingVector(uint8_t vector) { pendingVector_ = vector; }
    // the idle frame's exceptional operand (sec. 6.4.2.2)
    const Extended& exceptionalOperand() const { return exceptionalOperand_; }
    void setExceptionalOperand(const Extended& e) { exceptionalOperand_ = e; }

private:
    std::array<Extended, 8> fp_{};
    uint32_t fpcr_ = 0;
    uint32_t fpsr_ = 0;
    uint32_t fpiar_ = 0;
    Phase phase_ = Phase::Reset;
    Variant variant_ = Variant::Mc68881;
    State040 state040_{};
    uint8_t pendingVector_ = 0;
    Extended exceptionalOperand_{};
};

}  // namespace happymac
