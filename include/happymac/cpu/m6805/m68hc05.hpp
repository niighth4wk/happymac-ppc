// m68hc05.hpp - the motorola m68hc05 processor core (egret, cuda)
// references: M68HC05 Family - Understanding Small Microcontrollers (M68HC05TB/D rev 2.0, "TB"); MC68HC05K3 Technical Data; MC146805E2 data sheet

#pragma once

#include <cstdint>
#include <functional>
#include <string>

namespace happymac {

// an m68hc05 core: registers only; the chip around it via Bus
class M68hc05 {
public:
    struct Bus {
        virtual ~Bus() = default;
        virtual uint8_t read(uint16_t address) = 0;
        virtual void write(uint16_t address, uint8_t value) = 0;
        /// The vector address of the highest-priority maskable interrupt
        /// pending, or 0 for none. The core decides whether I lets it in.
        virtual uint16_t pendingInterrupt() = 0;
        /// Called as that interrupt is taken.
        virtual void acceptInterrupt(uint16_t vector) = 0;
        /// The IRQ pin's level, for BIH and BIL ("Branch if IRQ Pin High").
        virtual bool irqPinHigh() = 0;
        /// The vector addresses of reset and SWI, the top two of the part's
        /// map ("the program counter is loaded from the two highest memory
        /// locations").
        virtual uint16_t resetVector() = 0;
        // the part's lowest stack address; the top is always $00FF
        virtual uint8_t stackFloor() = 0;
    };

    /// CCR, TB figure "1 1 1 H I N Z C": bits 7-5 read as ones.
    enum Flag : uint8_t {
        kC = 1u << 0, kZ = 1u << 1, kN = 1u << 2, kI = 1u << 3, kH = 1u << 4,
    };
    static constexpr uint8_t kCcrFixed = 0xE0;

    struct Registers {
        uint8_t a = 0, x = 0, ccr = kCcrFixed | kI;
        uint8_t sp = 0xFF;      ///< the low byte; the page is $00
        uint16_t pc = 0;
    };

    explicit M68hc05(Bus& bus) : bus_(bus) {}

    /// TB, "Resets": "Stack pointer forced to $00FF", "I bit in the CCR set to
    /// 1", "STOP latch cleared", "WAIT latch cleared", and the PC from the
    /// reset vector, high byte first.
    void reset();

    /// One instruction, one interrupt entry, or one cycle of waiting.
    /// Returns internal processor (bus) cycles.
    unsigned step();

    Registers& registers() { return r_; }
    const Registers& registers() const { return r_; }

    // WAIT stops the cpu clock; STOP the oscillator too
    bool waiting() const { return waiting_; }
    bool stopped() const { return stopped_; }

    /// An opcode the opcode map leaves blank. The TB does not say what the
    /// silicon does with one, so the core stops and says so rather than
    /// invent it.
    bool halted() const { return halted_; }
    uint8_t haltOpcode() const { return haltOpcode_; }
    uint16_t haltAddress() const { return haltAddress_; }

    unsigned long long instructions() const { return instructions_; }

    // everything step() changes in the core, to put back
    struct State {
        Registers r;
        bool waiting = false, stopped = false, halted = false;
        uint8_t haltOpcode = 0;
        uint16_t haltAddress = 0;
        unsigned long long instructions = 0;
    };
    State state() const { return {r_, waiting_, stopped_, halted_, haltOpcode_, haltAddress_, instructions_}; }
    void setState(const State& s) {
        r_ = s.r;
        waiting_ = s.waiting;
        stopped_ = s.stopped;
        halted_ = s.halted;
        haltOpcode_ = s.haltOpcode;
        haltAddress_ = s.haltAddress;
        instructions_ = s.instructions;
    }

    /// The operand address the next step() will write, or -1 when it writes
    /// none (stack pushes are not counted). Reads only the instruction's bytes.
    int nextOperandWrite();

    bool hooked() const { return bool(hook_); }

    /// **An instrument**: the address of each instruction before it runs.
    void onInstruction(std::function<void(uint16_t pc)> hook) {
        hook_ = std::move(hook);
    }

    // data access cycles within an instruction, from 1
    // MC146805E2 table 11: stores in the last cycle
    struct AccessCycles { unsigned read = 0, write = 0; };
    static AccessCycles accessCycles(uint8_t opcode);

    /// The accesses of what `step()` will do next: an instruction's, or none
    /// when it will wait, take an interrupt or stop.
    AccessCycles upcomingAccesses();

    struct Disassembly { std::string text; unsigned length; };
    static Disassembly disassemble(uint16_t address,
                                   const std::function<uint8_t(uint16_t)>& read);

private:
    uint8_t read(uint16_t a) { return bus_.read(a); }
    void write(uint16_t a, uint8_t v) { bus_.write(a, v); }
    uint8_t fetch() { return read(r_.pc++); }
    uint16_t fetch16() {
        const uint8_t hi = fetch();                 // high byte first
        return static_cast<uint16_t>((hi << 8) | fetch());
    }
    /// The pointer's upper bits are fixed by the part (`stackFloor`); only the
    /// low bits count, so the stack wraps within its range. The floor is a
    /// power-of-two-aligned block ending at $FF in both parts cited.
    void push(uint8_t v) {
        const uint8_t floor = bus_.stackFloor();
        const uint8_t mask = static_cast<uint8_t>(~floor);
        write(static_cast<uint16_t>(floor | (r_.sp & mask)), v);
        r_.sp = static_cast<uint8_t>(floor | ((r_.sp - 1) & mask));
    }
    uint8_t pull() {
        const uint8_t floor = bus_.stackFloor();
        const uint8_t mask = static_cast<uint8_t>(~floor);
        r_.sp = static_cast<uint8_t>(floor | ((r_.sp + 1) & mask));
        return read(static_cast<uint16_t>(floor | (r_.sp & mask)));
    }
    uint16_t vectorAt(uint16_t a) {
        return static_cast<uint16_t>((read(a) << 8) | read(uint16_t(a + 1)));
    }

    void setNz(uint8_t v) {
        r_.ccr = static_cast<uint8_t>((r_.ccr & ~(kN | kZ)) |
                                      ((v & 0x80u) ? kN : 0) | (v == 0 ? kZ : 0));
    }
    void setFlag(uint8_t f, bool on) {
        r_.ccr = static_cast<uint8_t>(on ? (r_.ccr | f) : (r_.ccr & ~f));
    }
    bool flag(uint8_t f) const { return (r_.ccr & f) != 0; }

    uint8_t add(uint8_t a, uint8_t m, bool carryIn);
    uint8_t subtract(uint8_t a, uint8_t m, bool borrowIn);
    uint8_t readModifyWrite(unsigned kind, uint8_t v);
    unsigned branch(bool taken);
    unsigned takeInterrupt(uint16_t vector, unsigned cycles);
    unsigned execute(uint8_t op);
    unsigned undefined(uint8_t op);

    Bus& bus_;
    Registers r_;
    bool waiting_ = false;
    bool stopped_ = false;
    bool halted_ = false;
    uint8_t haltOpcode_ = 0;
    uint16_t haltAddress_ = 0;
    unsigned long long instructions_ = 0;
    std::function<void(uint16_t)> hook_;
};

}  // namespace happymac
