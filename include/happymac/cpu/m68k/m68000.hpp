// m68000.hpp - the motorola 68000 family processor core
// references: M68000 Family Programmer's Reference Manual; MC68000, MC68020, MC68030 and M68040 User's Manuals

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "happymac/cpu/m68k/m68000_ea.hpp"
#include "happymac/cpu/m68k/mc68030_mmu.hpp"
#include "happymac/cpu/m68k/mc68040_mmu.hpp"
#include "happymac/cpu/m68k/mc68851.hpp"
#include "happymac/cpu/m68k/mc68881.hpp"
#include "happymac/machines/machine.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// status register bits (M68000PRM)
namespace sr {
inline constexpr uint16_t kTrace      = 1u << 15;
inline constexpr uint16_t kSupervisor = 1u << 13;
inline constexpr uint16_t kIpmShift   = 8;
inline constexpr uint16_t kIpmMask    = 0x0700;
inline constexpr uint16_t kExtend     = 1u << 4;
inline constexpr uint16_t kNegative   = 1u << 3;
inline constexpr uint16_t kZero       = 1u << 2;
inline constexpr uint16_t kOverflow   = 1u << 1;
inline constexpr uint16_t kCarry      = 1u << 0;

// implemented on an MC68000: T, S, mask, ccr; others read 0
inline constexpr uint16_t kImplemented = 0xA71Fu;
// M, the master bit, MC68020 on (MC68020UM 1.3.2.1)
inline constexpr uint16_t kMaster = 1u << 12;
/// The bits an MC68020, MC68030 or MC68040 implements: the M bit as well.
inline constexpr uint16_t kImplemented020 = kImplemented | kMaster;
/// The condition code register is the low five bits of the status register.
inline constexpr uint16_t kCcrMask = 0x001Fu;
}  // namespace sr

// exception vector numbers (M68000PRM)
namespace vec {
inline constexpr uint8_t kResetInitialSsp = 0;
inline constexpr uint8_t kResetInitialPc  = 1;
inline constexpr uint8_t kBusError        = 2;
inline constexpr uint8_t kAddressError    = 3;
inline constexpr uint8_t kIllegalInstruction = 4;
inline constexpr uint8_t kZeroDivide      = 5;
inline constexpr uint8_t kChk            = 6;
inline constexpr uint8_t kTrapv          = 7;
inline constexpr uint8_t kPrivilegeViolation = 8;
inline constexpr uint8_t kTrace           = 9;
inline constexpr uint8_t kLineA           = 10;
inline constexpr uint8_t kLineF           = 11;
// format error, 68010 on (MC68881UM 4.5)
inline constexpr uint8_t kFormatError     = 14;
// autovectors 24 + level (GMFH ch. 3)
inline constexpr uint8_t kAutovectorBase  = 24;
// 24 spurious; 15 uninitialized
inline constexpr uint8_t kSpuriousInterrupt = 24;
inline constexpr uint8_t kUninitializedInterrupt = 15;
/// MC68030UM 8.1.10: "The processor generates exception vector number 56
/// when an MMU configuration exception occurs."
inline constexpr uint8_t kMmuConfiguration = 56;
}  // namespace vec

// function codes FC2-FC0 (MC68030UM table 5-2)
namespace fc {
inline constexpr unsigned kUserData = 1;
inline constexpr unsigned kUserProgram = 2;
inline constexpr unsigned kSupervisorData = 5;
inline constexpr unsigned kSupervisorProgram = 6;
inline constexpr unsigned kCpuSpace = 7;
}  // namespace fc

// the 68000 family core
class Mc68881;

class M68000 {
public:
    // which processor: later instructions fault on earlier parts
    // 68010: vbr, movec, moves; 68030: mmu, two caches, no callm
    // 68040: own mmu, physical caches, fpu, format $7 frames
    enum class Model { Mc68000, Mc68010, Mc68020, Mc68030, Mc68040 };

    explicit M68000(Machine& machine, Model model = Model::Mc68000);
    ~M68000();

    Model model() const { return model_; }
    // the 68020 and 68030 share instructions and frames
    bool mc68020Family() const {
        return model_ == Model::Mc68020 || model_ == Model::Mc68030 ||
               model_ == Model::Mc68040;
    }
    bool mc68040() const { return model_ == Model::Mc68040; }
    // the 68030's mmu, or null
    Mc68030Mmu* mmu() { return mmu_.get(); }
    const Mc68030Mmu* mmu() const { return mmu_.get(); }
    /// The MC68040's MMUs. Null on every other part.
    Mc68040Mmu* mmu040() { return mmu040_.get(); }
    const Mc68040Mmu* mmu040() const { return mmu040_.get(); }

    // fit a floating-point coprocessor (the ii's 68881)
    void attachFloatingPoint(Mc68881& fpu) { fpu_ = &fpu; }
    /// An empty socket again (a card taken out).
    void detachFloatingPoint() { fpu_ = nullptr; }
    Mc68881* floatingPoint() const { return fpu_; }
    // fit an MC68851 between a 68020 and the board (the ii's pmmu socket)
    // null: the socket empty again
    void attachPagedMmu(Mc68851* pmmu) { pmmu_ = pmmu; }
    Mc68851* pagedMmu() const { return pmmu_; }
    /// True for the parts that have a vector base register, `MOVEC` and `MOVES`.
    bool hasControlRegisters() const { return model_ != Model::Mc68000; }

    struct State {
        std::array<uint32_t, 8> d{};
        std::array<uint32_t, 8> a{};   ///< a[7] is the active stack pointer
        uint32_t usp = 0;              ///< user stack pointer while it is not active
        // isp while inactive; the one ssp on a 68000/68010
        uint32_t ssp = 0;
        uint32_t pc = 0;
        uint16_t sr = 0;
        bool halted = false;           ///< double bus fault
        /// Set by STOP; the processor waits for an interrupt or reset.
        bool stopped = false;
        // T sampled as the instruction began
        bool tracingThisInstruction = false;
        // the level on /IPL2-/IPL0; 0 none
        unsigned interruptLevel = 0;
        // previous level, for level 7's edge (MC68000UM 6.3.2)
        unsigned previousInterruptLevel = 0;
        bool addressError = false;     ///< see addressErrorPending()

        // vbr, 68010 on; zero from reset
        uint32_t vbr = 0;
        // sfc/dfc for MOVES, stored for MOVEC
        uint32_t sfc = 0;
        uint32_t dfc = 0;
        // cacr and caar, 68020
        uint32_t cacr = 0;
        uint32_t caar = 0;
        // msp while inactive, 68020 on
        uint32_t msp = 0;

        // bus error detail, for the frame
        Address busErrorAddress = 0;
        // the faulted access's width, for SSW SIZE
        unsigned busErrorSize = 0;
        // a faulted write's data, for the frame
        uint32_t busErrorData = 0;
        bool busErrorRead = true;
        bool busErrorOnInstruction = false;
        bool busError = false;
        // the faulting cycle's function code, captured then
        unsigned busErrorFunctionCode = fc::kSupervisorData;

        // the opcode, for the group 0 frame
        uint16_t instructionRegister = 0;
        // the word after the opcode, as prefetched
        uint16_t secondWord = 0;

        // the two-word prefetch queue; pc is prefetch[0]'s
        uint16_t prefetch[2] = {0, 0};

        // the opcode's address; group 1 exceptions stack it
        Address instructionStart = 0;

        // address error detail
        Address addressErrorAddress = 0;
        bool addressErrorRead = true;
        bool addressErrorOnInstruction = false;
        // captured at the fault
        bool addressErrorCapturedRead = true;
        bool addressErrorCapturedInstruction = false;
    };

    const State& state() const { return s_; }
    State& state() { return s_; }

    bool supervisor() const { return (s_.sr & sr::kSupervisor) != 0; }
    unsigned interruptMask() const {
        return (s_.sr & sr::kIpmMask) >> sr::kIpmShift;
    }

    // reset exception processing (MC68020UM sec. 6)
    // S set, T clear, mask 7; ssp and pc from the vector
    // a fault during reset is a double bus fault
    void reset() {
        s_.sr = static_cast<uint16_t>(sr::kSupervisor | sr::kIpmMask);
        s_.halted = false;
        // reset zeroes vbr on every part (MC68020UM 8.1.1)
        s_.vbr = 0;
        // reset clears the 68020 cache (MC68020UM 4.2)
        icache_.clear();
        s_.cacr &= ~uint32_t(3);
        // reset clears the 68030 cacr (MC68030UM 6.2)
        if (model_ == Model::Mc68030) {
            s_.cacr = 0;
            dcache_.clear();
            icache30_.clear();
        }
        // reset clears the 68030 mmu enables (MC68030UM 9.2.2)
        if (mmu_) mmu_->reset();
        // 68040 reset: vbr, cacr, mmu enables (M68040UM 8.2.10)
        if (model_ == Model::Mc68040) {
            s_.cacr = 0;
            mmu040_->reset();
            halfLine040_.valid = false;
            prefetchFaulted040_.fill(false);
            writeFaultPending040_ = false;
            faultedWrite040_ = {};
            laterWrite040_ = {};
        }

        Termination how{};
        const uint32_t ssp =
            static_cast<uint32_t>(machine_.read(vectorAddress(vec::kResetInitialSsp), 4, &how));
        if (isFault(how)) { s_.halted = true; return; }

        const uint32_t pc =
            static_cast<uint32_t>(machine_.read(vectorAddress(vec::kResetInitialPc), 4, &how));
        if (isFault(how)) { s_.halted = true; return; }

        s_.a[7] = ssp;
        s_.ssp = ssp;
        // reset fills the queue
        jumpTo(pc);
    }

    // /RESET held from outside (MC68000UM 5.1.5)
    void holdInReset(bool held) {
        if (held == resetHeld_) return;
        resetHeld_ = held;
        if (!held) reset();
    }
    bool heldInReset() const { return resetHeld_; }

    // set pc and refill the queue
    void jumpTo(Address target);

    // set pc and refill the queue; for tests and debugging
    void setProgramCounter(Address target) { jumpTo(target); }

    // the level on /IPL2-/IPL0; 0 none
    void setInterruptLevel(unsigned level) {
        s_.previousInterruptLevel = s_.interruptLevel;
        s_.interruptLevel = level & 7u;
    }
    unsigned interruptLevel() const { return s_.interruptLevel; }
    bool stopped() const { return s_.stopped; }

    // where a vector sits within the table
    static constexpr Address vectorOffset(uint8_t vectorNumber) {
        return static_cast<Address>(vectorNumber) * 4u;
    }

    Address vectorAddress(uint8_t vectorNumber) const {
        return static_cast<Address>(s_.vbr +
                                    static_cast<uint32_t>(vectorNumber) * 4u);
    }

    // one step: an interrupt, or an instruction and trace
    // cycles from MC68000UM sec. 8 (not sec. 7, the 68008)
    unsigned step();

    // one instruction alone, as SingleStepTests models
    unsigned executeOneInstruction();

    // a word or long access at an odd address
    bool addressErrorPending() const { return s_.addressError; }
    void clearAddressError() { s_.addressError = false; }

private:
    // --- instruction stream ---
    // the next word from the queue, refilling from pc + 4
    uint16_t fetchWord();
    // one stream word, through the cache when enabled
    uint16_t fetchInstructionWord(Address a);
    uint32_t fetchLong();

    void refillPrefetch();
    // fill a 68040 queue slot, keeping a fault with it
    void prefetch040(unsigned slot, Address a);

    // --- effective address ---
    struct Operand {
        EaMode mode = EaMode::Invalid;
        unsigned reg = 0;
        Address address = 0;   ///< valid for memory modes
        uint32_t immediate = 0;
    };
    Operand resolve(unsigned modeField, unsigned regField, Size size);
    uint32_t readOperand(const Operand& op, Size size);
    void writeOperand(const Operand& op, Size size, uint32_t value);

    // --- memory, with address-error detection ---
    uint32_t readMemory(Address a, Size size);
    void writeMemory(Address a, Size size, uint32_t value);
public:
    // the 68030's cacr (MC68030UM figure 6-14)
    static constexpr uint32_t kCacrEnableInstruction = 1u << 0;   ///< EI
    static constexpr uint32_t kCacrFreezeInstruction = 1u << 1;   ///< FI
    static constexpr uint32_t kCacrClearEntryInstruction = 1u << 2;  ///< CEI
    static constexpr uint32_t kCacrClearInstruction = 1u << 3;    ///< CI
    static constexpr uint32_t kCacrBurstInstruction = 1u << 4;    ///< IBE
    static constexpr uint32_t kCacrEnableData = 1u << 8;          ///< ED
    static constexpr uint32_t kCacrFreezeData = 1u << 9;          ///< FD
    static constexpr uint32_t kCacrClearEntryData = 1u << 10;     ///< CED
    static constexpr uint32_t kCacrClearData = 1u << 11;          ///< CD
    static constexpr uint32_t kCacrBurstData = 1u << 12;          ///< DBE
    static constexpr uint32_t kCacrWriteAllocate = 1u << 13;      ///< WA
    // bits the register keeps
    static constexpr uint32_t kCacrStored030 = 0x3313u;

    // CDIS asserted disables the caches (MC68030UM 6.1)
    // the argument is asserted; the pin is active low
    void setCacheDisable(bool asserted) { cacheDisableAsserted_ = asserted; }
    bool cacheDisableAsserted() const { return cacheDisableAsserted_; }

private:
    bool cacheDisableAsserted_ = false;
    // cacr with CDIS applied
    uint32_t effectiveCacr() const {
        // the 68040's CDIS (M68040UM 4.2)
        if (model_ == Model::Mc68040)
            return cacheDisableAsserted_ ? 0u : s_.cacr;
        return cacheDisableAsserted_
                   ? s_.cacr & ~(kCacrEnableInstruction | kCacrEnableData)
                   : s_.cacr;
    }

    // the same, in a named address space
    uint32_t readMemory(Address a, Size size, unsigned functionCode);
    void writeMemory(Address a, Size size, uint32_t value,
                     unsigned functionCode);
    // the current privilege level's data space
    unsigned dataSpace() const {
        return supervisor() ? fc::kSupervisorData : fc::kUserData;
    }
    unsigned programSpace() const {
        return supervisor() ? fc::kSupervisorProgram : fc::kUserProgram;
    }
    // one access through the 68030 mmu and cache
    uint32_t read030(Address a, unsigned bytes, unsigned functionCode);
    // a 68020 cycle through an attached MC68851
    uint32_t read851(Address a, unsigned bytes, unsigned functionCode);
    void write851(Address a, unsigned bytes, uint32_t value, unsigned functionCode);
    // a cpu space (fc 7) data cycle, for MOVES
    uint32_t cpuSpaceCycle(Address a, bool read, unsigned bytes, uint32_t value);
    void write030(Address a, unsigned bytes, uint32_t value,
                  unsigned functionCode);
    // split where an access crosses a page
    bool crossesPage(Address a, unsigned bytes) const;
    bool checkAlignment(Address a, Size size);

    // --- instructions ---
    // the 68020 long multiply and divide
    unsigned finishLongMultiply(uint32_t source, unsigned low,
                                unsigned high, bool isSigned, bool quad);
    unsigned finishLongDivide(uint32_t source, unsigned quotientReg,
                              unsigned remainderReg, bool isSigned,
                              bool quad);
    // the 68020 bit field group
    unsigned executeBitField(uint16_t opcode);
public:
    // coprocessor work not done, counted
    const std::map<uint32_t, unsigned long long>& unexecutedCoprocessor() const {
        return unexecutedCp_;
    }

    // undecoded instruction words, counted
    const std::map<uint16_t, unsigned long long>& unimplemented() const {
        return unimplemented_;
    }
    Address firstUnimplementedAt() const { return firstUnimplementedAt_; }

private:
    std::map<uint32_t, unsigned long long> unexecutedCp_;
    std::map<uint16_t, unsigned long long> unimplemented_;
    Address firstUnimplementedAt_ = 0;

    // line f: the coprocessor instructions
    unsigned executeLineF(uint16_t opcode);
    // the 68030 mmu instructions
    unsigned executeMmu(uint16_t opcode);
    // the MC68851's instructions, coprocessor 0 of a 68020
    unsigned executePmmu(uint16_t opcode);
    unsigned executePmmuGeneral(uint16_t opcode);
    unsigned executePmmuConditional(uint16_t opcode);
    unsigned savePmmuState(uint16_t opcode);
    unsigned restorePmmuState(uint16_t opcode);
    // MOVES, 68010 on
    unsigned executeMoves(uint16_t opcode);
    // CAS and CAS2, 68020 on
    unsigned executeCas(uint16_t opcode);
    // a format $2 six-word frame
    unsigned raiseFormatTwo(uint8_t vector);
    // a coprocessor mid-instruction frame, format $9, ten words
    unsigned raiseCoprocessorMidInstruction(uint8_t vector, Address ea);
    // cpGEN: FMOVE, FMOVEM, FMOVECR and arithmetic
    // `command` already fetched, or -1
    unsigned executeCoprocessorGeneral(uint16_t opcode, int command = -1);
    // FScc, FDBcc and FTRAPcc
    unsigned executeCoprocessorConditional(uint16_t opcode);
    // a coprocessor operand's address
    bool coprocessorOperandAddress(uint16_t opcode, unsigned bytes,
                                   Address& address);
    // one operand in a format; false if not allowed
    // conversion: INEX1 when a packed operand converts inexactly
    bool readCoprocessorOperand(uint16_t opcode, unsigned format,
                                Mc68881::Extended& out, uint32_t* conversion = nullptr);
    // where: the destination's address, or 0 for a data register
    bool writeCoprocessorOperand(uint16_t opcode, unsigned format,
                                 uint64_t image, const Mc68881::Extended& imageX,
                                 Address* where = nullptr);
    unsigned saveCoprocessorState(uint16_t opcode);
    unsigned restoreCoprocessorState(uint16_t opcode);
    // a conditional's BSUN bit; true when its trap is enabled
    bool reportBsun(bool unordered);
    // FSAVE/FRESTORE frame address (MC68881UM 4.5)
    bool coprocessorFrameAddress(uint16_t opcode, unsigned bytes,
                                 bool predecrement, Address& address);
    unsigned executeMove(uint16_t opcode);
    // the 68000 table time of a move, by its modes
    static unsigned moveTableCycles(Size size, EaMode src, EaMode dst);
    // the mc68040's predecoded handlers: one per opcode, or none
    friend struct Fast040;
    using FastHandler040 = unsigned (*)(M68000&, uint16_t);
    static const FastHandler040* fastHandlers040();
    unsigned executeMoveq(uint16_t opcode);
    unsigned executeStandardAlu(uint16_t opcode);
    unsigned executeAddqSubq(uint16_t opcode);
    unsigned executeImmediate(uint16_t opcode);
    unsigned executeBranch(uint16_t opcode);      ///< Bcc, BRA, BSR
    unsigned executeDbccScc(uint16_t opcode);     ///< DBcc, Scc
    unsigned executeLineFour(uint16_t opcode);    ///< JMP/JSR/LEA/PEA/RTS/...
    unsigned executeSingleOperand(uint16_t opcode, unsigned op);  ///< NEGX/CLR/NEG/NOT/TST
    unsigned executeShift(uint16_t opcode);       ///< AS/LS/ROX/RO, register and memory
    unsigned executeBitOperation(uint16_t opcode, bool dynamic);  ///< BTST/BCHG/BCLR/BSET
    unsigned executeMovem(uint16_t opcode);
    unsigned executeMiscellaneous(uint16_t opcode);  ///< SWAP/EXT/LINK/UNLK/MOVE SR...
    unsigned executeExg(uint16_t opcode);
    unsigned executeExtendedArithmetic(uint16_t opcode, bool subtract);  ///< ADDX/SUBX
    unsigned executeCmpm(uint16_t opcode);
    unsigned executeMultiply(uint16_t opcode, bool isSigned);
    unsigned executeChk(uint16_t opcode);
    unsigned executeChk2Cmp2(uint16_t opcode);
    unsigned executeImmediateToStatus(uint16_t opcode, unsigned op);
    unsigned executeMovep(uint16_t opcode);
    unsigned executeDivide(uint16_t opcode, bool isSigned);
    unsigned executeBcd(uint16_t opcode, unsigned op);   ///< 0 ABCD, 1 SBCD, 2 NBCD
    uint32_t bcdAdd(uint32_t source, uint32_t destination, uint32_t extend);
    uint32_t bcdSubtract(uint32_t source, uint32_t destination, uint32_t extend);
    void setBcdFlags(uint32_t result, bool carry);

    /// Perform a shift or rotate and set the condition codes.
    /// `kind` is 0 AS, 1 LS, 2 ROX, 3 RO.
    uint32_t shiftOperand(unsigned kind, bool left, uint32_t value,
                          unsigned count, Size size);

    // true when a request outranks the mask, or level 7's edge
    bool interruptPending() const;
    unsigned takeInterrupt();

    unsigned takePendingAddressError();
    // 68020 cost: sec. 8.2's cache-case column
    unsigned mc68020CacheCaseCycles() const;

public:
    // 68030 cost: sec. 11.6, with head and tail
    struct Timing030 {
        unsigned head = 0;
        unsigned tail = 0;
        unsigned cc = 0;
    };
private:
    Timing030 mc68030Timing() const;

public:
    // 68040 cost: M68040UM sec. 10
    struct Timing040 {
        unsigned calc = 0;
        unsigned lead = 0;
        unsigned base = 0;
        bool interlocked = false;
        bool valid = false;
        bool floatingPoint = false;
        unsigned fpuHalfClocks = 0;
    };
    // untimed on the 68040, a diagnostic
    unsigned long long untimedOn040() const { return untimed040_; }

    // the 68040 integer pipeline (M68040UM figs 10-2, 10-3)
    struct Pipeline040 {
        uint64_t calcEnd = 0;
        uint64_t baseStart = 0;
        uint64_t execEnd = 0;
        uint64_t fpuFree = 0;
        unsigned advance(const Timing040& t, unsigned stallClocks);
    };

    // --- idle passes (the mc68040) ---
    // what a pass moves besides the state: counters and absolute clocks
    struct IdleCounters {
        uint64_t execEnd = 0;
        uint64_t fpuFree = 0;
        unsigned icacheCounter = 0, dcacheCounter = 0;
        unsigned long long icacheHits = 0, icacheMisses = 0;
        unsigned long long dcacheHits = 0, dcacheMisses = 0;
        unsigned long long untimed030 = 0, untimed040 = 0;
        std::array<uint32_t, 256> exceptions{};
        // a pass in which the counter chose a line cannot repeat: the
        // counter, not in the image, would choose differently
        unsigned long long counterVictims = 0;
        Mc68040Mmu::IdleCounters mmu;
    };
    IdleCounters idleCounters() const;
    // the state a pass must come back to: no counters, hints or memos,
    // and the pipeline's clocks relative to its last instruction
    void idleImage(std::vector<uint8_t>& image) const;
    // n more passes like the one from `before` to now, without running them
    void repeatIdlePasses(const IdleCounters& before, uint64_t n);
private:
    Timing040 mc68040Timing() const;
    Timing040 fromTable040(const void* table, unsigned row, bool second,
                           unsigned which) const;
    // an effective address's table row
    unsigned eaRow040(unsigned mode, unsigned reg, unsigned which) const;
    // run the instruction through the pipeline
    unsigned pipeline040();
    // the pipeline's clocks so far
    Pipeline040 pipeline040_{};
    // this instruction's indexed modes
    uint8_t eaRows040_[2] = {0, 0};
    bool eaPc040_[2] = {false, false};
    unsigned eaRowCount040_ = 0;
    // fpu time for this instruction
    unsigned fpuHalfClocks040_ = 0;
    bool fpuConditionTrue040_ = false;
    unsigned fpuFrame040_ = 0;      ///< FSAVE/FRESTORE: 0 null/idle, 1 short, 2 long
    bool previousWasMove16_ = false;
    // an opcode's time, decoded once when the opcode alone decides it
    struct TimingMemo040 {
        uint8_t calc = 0, lead = 0, base = 0;
        uint8_t flags = 0;
    };
    std::unique_ptr<TimingMemo040[]> timingMemo040_;
    // set when the time read more than the opcode
    mutable bool timingImpure040_ = false;
    unsigned long long pushesAtStart040_ = 0;
    unsigned long long untimed040_ = 0;
    // 68030 exception processing time (11.6.17, 11.6.18)
    unsigned mc68030ExceptionCycles(uint8_t vector, bool longFrame = false) const;

    unsigned finish(unsigned cycles);

    // the 16 conditions (M68000PRM table 3-19)
    bool testCondition(unsigned condition) const;

    // --- stack ---
    void pushWord(uint16_t v);
    void pushLong(uint32_t v);
    uint16_t popWord();
    uint32_t popLong();

    // --- exceptions ---
    // new SR, switching stacks if S changes
    void setStatusRegister(uint16_t value);
    void enterSupervisor();
    // the SR bits this part implements
    uint16_t statusMask() const {
        return mc68020Family() ? sr::kImplemented020 : sr::kImplemented;
    }
    // user, interrupt and master stacks (MC68020UM 1.3.2.1)
    enum class StackKind { User, Interrupt, Master };
    StackKind stackSelectedBy(uint16_t status) const {
        if ((status & sr::kSupervisor) == 0) return StackKind::User;
        return mc68020Family() && (status & sr::kMaster) != 0 ? StackKind::Master
                                                              : StackKind::Interrupt;
    }
    uint32_t& stackSlot(StackKind k) {
        return k == StackKind::User ? s_.usp : k == StackKind::Master ? s_.msp : s_.ssp;
    }
    // move A7 between stacks
    void changeStacks(uint16_t from, uint16_t to);
    // MOVEC's USP, MSP and ISP
    uint32_t* stackRegister(unsigned control);

public:
    // how many times each vector was taken (diagnostic)
    const std::array<uint32_t, 256>& exceptionCounts() const {
        return exceptions_;
    }

    // the 68020's instruction cache (MC68020UM 4.1)
    // 64 long entries, direct-mapped; data not cached
    // nothing invalidates on writes; software clears it
    struct InstructionCache {
        static constexpr unsigned kEntries = 64;
        std::array<uint32_t, kEntries> tag{};
        std::array<uint32_t, kEntries> data{};
        std::array<bool, kEntries> valid{};

        // reset clears the valid bits (4.2)
        void clear() { valid.fill(false); }
    };

    const InstructionCache& instructionCache() const { return icache_; }
    // fetches that missed and hit (diagnostic)
    unsigned long long instructionFetchMisses() const { return icacheMisses_; }
    unsigned long long instructionFetchHits() const { return icacheHits_; }

    unsigned raiseException(uint8_t vector, bool atFaultingInstruction = false);
    unsigned raiseBusError(Address faultAddress, bool read, bool instruction);
    // the 68030's two caches (MC68030UM 6.1)
    struct Cache030 {
        static constexpr unsigned kLines = 16;
        struct Line {
            uint32_t tag = 0;       ///< A31-A8, with the function code above
            std::array<uint32_t, 4> data{};
            std::array<bool, 4> valid{};
        };
        std::array<Line, kLines> lines{};
        void clear() {
            for (Line& l : lines) l.valid.fill(false);
        }
    };
    const Cache030& dataCache() const { return dcache_; }
    const Cache030& instructionCache030() const { return icache30_; }
    unsigned long long dataCacheHits() const { return dcacheHits_; }
    unsigned long long untimedOn030() const { return untimed030_; }
    unsigned long long dataCacheMisses() const { return dcacheMisses_; }
    // the 68020 format $B long bus fault frame
    unsigned stackLongBusFault(Address faultAddress);
    void noteBusError(Address a, bool read, bool instruction, unsigned size,
                      unsigned functionCode, uint32_t data = 0);

    // registers before the instruction, to rerun after a fault
    struct RegisterSnapshot {
        std::array<uint32_t, 8> d{};
        std::array<uint32_t, 8> a{};
        uint16_t sr = 0;
        uint32_t pc = 0;
    };
    RegisterSnapshot preInstruction_{};

    // an access the fault handler did for the cpu
    struct BusCycleFixup {
        Address address = 0;
        unsigned size = 0;
        uint32_t data = 0;
        bool armed = false;
        // a faulted write the handler did or dropped
        bool write = false;
    };
    BusCycleFixup fixup_{};
    // set by RTE, used by its instruction only
    bool fixupFresh_ = false;
    unsigned long long fixupsArmed_ = 0;
    unsigned long long fixupsUsed_ = 0;

public:
    // repairs armed and used (diagnostic)
    unsigned long long busCycleFixupsArmed() const { return fixupsArmed_; }
    unsigned long long busCycleFixupsUsed() const { return fixupsUsed_; }

private:
    // (d8,An,Xn) and its pc twin
    uint32_t indexedAddress(uint32_t base);
    // the last index extension word, for 68040 timing
    uint16_t lastIndexExtension040_ = 0;
    void noteIndexRow040(bool pcBase);
    // any reason the instruction must stop
    bool faulted() const {
        return s_.addressError || s_.busError || s_.halted;
    }

public:
    // called on every line-a exception (diagnostic)
    using TrapObserver = std::function<void(uint16_t word, Address at)>;
    void setTrapObserver(TrapObserver f) { trapObserver_ = std::move(f); }

    // instrument: every exception taken
    using ExceptionObserver =
        std::function<void(uint8_t vector, Address pc, Address fault)>;
    void setExceptionObserver(ExceptionObserver f) {
        exceptionObserver_ = std::move(f);
    }

private:
    TrapObserver trapObserver_;
    ExceptionObserver exceptionObserver_;

    // group 0 address error frame (MC68000UM fig. 6-7)
    unsigned raiseAddressError(Address accessAddress, bool read,
                               bool instruction);

private:

    // alu operations shared by two encodings
    enum class AluOp { Or, And, Sub, Add, Eor, Cmp };
    uint32_t applyAlu(AluOp op, uint32_t src, uint32_t dst, Size size);

    // --- condition codes ---
    void setLogicalFlags(uint32_t value, Size size);
    void setAddFlags(uint32_t src, uint32_t dst, uint32_t result, Size size);
    // `affectX` false for CMP
    void setSubFlags(uint32_t src, uint32_t dst, uint32_t result, Size size,
                     bool affectX);

    static uint32_t truncate(uint32_t v, Size size);
    static int32_t signExtend(uint32_t v, Size size);

    static bool isFault(Termination t) {
        return t == Termination::Berr || t == Termination::TransferError;
    }

    Machine& machine_;
    Model model_ = Model::Mc68000;
    bool resetHeld_ = false;
    // the fpu, or null: line f faults
    Mc68881* fpu_ = nullptr;
    // the MC68851, or null
    Mc68851* pmmu_ = nullptr;
    InstructionCache icache_;
    // the 68030 cache holding register (11.2.2)
    struct HoldingRegister {
        bool valid = false;
        Address address = 0;       ///< long-word aligned, logical
        unsigned space = 0;
        uint32_t data = 0;
    };
    HoldingRegister holding_;
    // the previous instruction's tail (11-1)
    unsigned previousTail_ = 0;
    // data reads and cache hits (11.4)
    unsigned dataReadHits_ = 0;
    unsigned dataReadMisses_ = 0;
    // this instruction took its own exception
    bool exceptionTaken_ = false;
    // the last RTE's frame format
    unsigned lastRteFormat_ = 0;
    // untimed on the 68030, a diagnostic
    unsigned long long untimed030_ = 0;
    Cache030 icache30_;
    Cache030 dcache_;
    unsigned long long dcacheHits_ = 0;
    unsigned long long dcacheMisses_ = 0;
    std::unique_ptr<Mc68030Mmu> mmu_;
    unsigned long long icacheHits_ = 0;
    unsigned long long icacheMisses_ = 0;
    // bus cycles fetching this instruction's words
    unsigned instructionFetchCycles_ = 0;
    std::array<uint32_t, 256> exceptions_{};

public:
    // --- the mc68040 ---

    // cacr: DE bit 31, IE bit 15 (M68040UM fig. 4-4)
    static constexpr uint32_t kCacr040DataEnable = 1u << 31;
    static constexpr uint32_t kCacr040InstructionEnable = 1u << 15;
    static constexpr uint32_t kCacrStored040 =
        kCacr040DataEnable | kCacr040InstructionEnable;

    // the 68040's caches: four-way, 64 sets, physical (4.1)
    struct Cache040 {
        static constexpr unsigned kSets = 64;
        static constexpr unsigned kWays = 4;
        struct Line {
            uint32_t tag = 0;              ///< physical address >> 10
            bool valid = false;
            std::array<uint32_t, 4> data{};
            std::array<bool, 4> dirty{};
            bool isDirty() const {
                return dirty[0] || dirty[1] || dirty[2] || dirty[3];
            }
        };
        std::array<std::array<Line, kWays>, kSets> sets{};
        // the replacement counter (4.1)
        unsigned counter = 0;
        // each set's way last found, checked before the set is scanned
        std::array<uint8_t, kSets> hint{};
    };
    const Cache040& dataCache040() const { return dcache40_; }
    const Cache040& instructionCache040() const { return icache40_; }
    unsigned long long pushes040() const { return pushes040_; }

    // the bus snooper (4.5)
    void snoopWrite040(Address physical, unsigned bytes, uint32_t value,
                       bool invalidate);

    // TAS, CAS, CAS2 lock the bus (4.3.2)
    void setLockedAccess(bool locked) { locked040_ = locked; }

private:
    // 68040 read, write, fetch: mmu, cache, bus
    uint32_t read040(Address a, unsigned bytes, unsigned functionCode,
                     bool locked);
    void write040(Address a, unsigned bytes, uint32_t value,
                  unsigned functionCode, bool locked);
    // a data write that faulted: posted, or MOVEM's restart, or a double fault
    void postWriteFault040(Address a, unsigned bytes, uint32_t value,
                           unsigned fc, bool locked, bool atc);
    uint16_t fetch040(Address a);
    // one access through the data cache (4.3.3)
    bool dataRead040(Address physical, unsigned bytes, Mc68040Mmu::CacheMode cm,
                     bool allocate, uint32_t& value);
    bool dataWrite040(Address physical, unsigned bytes, uint32_t value,
                      Mc68040Mmu::CacheMode cm, bool allocate);
    // find a line; null on a miss
    Cache040::Line* findLine(Cache040& cache, Address physical);
    // the line a miss replaces
    Cache040::Line& victimLine(Cache040& cache, Address physical);
    // push a line's dirty longs
    bool pushLine(Cache040::Line& line, unsigned set);
    // read a line, wrapping from `physical` (4.6.1)
    bool readLine040(Address physical, std::array<uint32_t, 4>& data,
                     unsigned& failedAt, bool& inhibited);
    // an inhibited access pushes and invalidates (4.3.2)
    void evictForInhibited(Address physical, unsigned bytes);

    // instructions
    unsigned executeLineF040(uint16_t opcode);
    // fpu instruction on an lc040: format $4 frame
    unsigned unimplementedFloatingPointLc040(uint16_t opcode);
    unsigned executeCacheInstruction040(uint16_t opcode);   ///< CINV, CPUSH
    unsigned executeMmu040(uint16_t opcode);                ///< PFLUSH, PTEST
    unsigned executeMove16(uint16_t opcode);
    // MOVEC's 68040 registers
    bool movec040(unsigned control, bool toControl, uint32_t& general);

    // the 68040 fpu
    unsigned executeFpu040(uint16_t opcode);
    unsigned fpuGeneral040(uint16_t opcode);
    unsigned fpuConditional040(uint16_t opcode, unsigned type);
    unsigned fpuMoveOut040(uint16_t opcode, uint16_t command);
    // an implemented arithmetic instruction
    unsigned fpuArithmetic040(uint16_t command, const Mc68881::Extended& source,
                              unsigned stag, bool sourceE15,
                              const Mc68881::Extended& dest, unsigned dtag,
                              bool destE15, uint32_t instruction);
    bool fpuSource040(uint16_t opcode, unsigned format, Mc68881::Extended& out,
                      unsigned& tag, Address& ea, bool& packed,
                      uint32_t& packedHigh);
    unsigned raiseFloatingPointUnimplemented040(Address ea);
    unsigned raiseFloatingPointPost040(uint8_t vector, Address ea);
    unsigned fsave040(uint16_t opcode);
    unsigned frestore040(uint16_t opcode);

    // exception processing: no allocation; a fault doubles (4.3.3)
    bool exceptionProcessing040_ = false;
    struct ExceptionScope040 {
        explicit ExceptionScope040(M68000& cpu)
            : cpu_(cpu), was_(cpu.exceptionProcessing040_) {
            cpu.exceptionProcessing040_ = true;
        }
        ~ExceptionScope040() { cpu_.exceptionProcessing040_ = was_; }
        M68000& cpu_;
        bool was_;
    };
    bool locked040_ = false;
    // the last fetch's fault
    bool fetchFault040_ = false;
    bool fetchFaultAtc040_ = false;
    Address fetchFaultAddress040_ = 0;
    // a faulted MOVE16's line
    std::array<uint32_t, 4> move16Data040_{};

    // the access error frame, format $7 (8.4.6)
    unsigned stackAccessError040();
    // the format $2 address error frame (8.2.2)
    unsigned raiseAddressError040(Address address);
    // RTE of a format $7 frame
    unsigned returnFromAccessError040(uint32_t frame, uint16_t newSr,
                                      uint32_t pc);

    // what a faulted access left for the frame
    struct AccessFault040 {
        bool atc = false;          ///< an MMU fault rather than a bus error
        bool locked = false;       ///< LK
        bool misaligned = false;   ///< MA: the second page of a split access
        bool instruction = false;
        unsigned transferType = 0; ///< TT, 0 normal, 1 MOVE16
        unsigned sizeCode = 0;     ///< SIZ1-SIZ0: 00 long, 01 byte, 10 word, 11 line
    };
    AccessFault040 fault040_{};

    // a posted write that faulted completes its instruction (8.2.1)
    struct WriteBack040 {
        bool valid = false;
        Address address = 0;
        uint32_t data = 0;          ///< register-aligned, as WB2D and WB3D
        unsigned bytes = 0;
        unsigned functionCode = 0;
        unsigned transferType = 0;
    };
    // the faulted write, and one after it (WB3)
    WriteBack040 faultedWrite040_{};
    WriteBack040 laterWrite040_{};
    bool writeFaultPending040_ = false;
    bool writeFaultAtc040_ = false;

    // a MOVEM's faulted write restarts the MOVEM (8.4.6)
    bool movem040_ = false;
    Address movemEa040_ = 0;

    // prefetch faults deferred until used (8.2.1)
    std::array<bool, 2> prefetchFaulted040_{};

    // 68020/68030 prefetch faults deferred too (MC68020UM 6.1.2)
    std::array<bool, 2> prefetchBusFault_{};
    std::array<Address, 2> prefetchBusFaultAddress_{};
    std::array<unsigned, 2> prefetchBusFaultCode_{};
    // a 68020/68030 queue word, keeping its fault
    uint16_t prefetchWord(unsigned slot, Address a);
    std::array<Address, 2> prefetchFaultAddress040_{};
    std::array<bool, 2> prefetchFaultAtc040_{};

    // the 68040's cache line register (4.2)
    struct HalfLine040 {
        bool valid = false;
        Address logical = 0;       ///< 8-byte aligned
        bool supervisor = false;
        std::array<uint16_t, 4> words{};
    };
    HalfLine040 halfLine040_{};

    std::unique_ptr<Mc68040Mmu> mmu040_;
    Cache040 icache40_;
    Cache040 dcache40_;
    unsigned long long pushes040_ = 0;
    // lines the replacement counter chose
    unsigned long long counterVictims040_ = 0;
    State s_{};
};

}  // namespace happymac
