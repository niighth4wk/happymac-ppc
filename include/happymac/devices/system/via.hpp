// via.hpp - the 6522 versatile interface adapter
// references: WDC W65C22 data sheet (Feb 2024); Rockwell R6522 data sheet; Inside Macintosh Vol III

#pragma once

#include <cstdint>
#include <string>

#include "happymac/core/device.hpp"
#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the 6522 alone; boards wire its lines
// counted in phase-2 clocks, a constructor argument
class Via : public Device {
public:
    bool isIo() const override { return true; }  // Device::isIo
    // registers, W65C22 table 2-1
    enum Reg : unsigned {
        kOrb = 0x0,  // output/input register b
        kOra = 0x1,  // output/input register a, handshake
        kDdrb = 0x2,
        kDdra = 0x3,
        kT1cl = 0x4,  // T1 low counter (read) / latch (write)
        kT1ch = 0x5,  // T1 high counter; a write starts it
        kT1ll = 0x6,  // T1 low latch
        kT1lh = 0x7,  // T1 high latch
        kT2cl = 0x8,
        kT2ch = 0x9,
        kSr = 0xA,    ///< shift register
        kAcr = 0xB,  // auxiliary control
        kPcr = 0xC,  // peripheral control
        kIfr = 0xD,  // interrupt flags
        kIer = 0xE,  // interrupt enable
        kOraNoHandshake = 0xF,  // "same as reg 1 except no handshake"
    };

    // flag and enable bits, tables 2-11/2-12
    enum Irq : uint8_t {
        kIrqCa2 = 1u << 0,
        kIrqCa1 = 1u << 1,
        kIrqShift = 1u << 2,
        kIrqCb2 = 1u << 3,
        kIrqCb1 = 1u << 4,
        kIrqT2 = 1u << 5,
        kIrqT1 = 1u << 6,
        kIrqAny = 1u << 7,  // IFR7 is IRQB's state, not a flag
    };

    // which address line carries RS0 (9 on a mac)
    Via(std::string name, Machine& machine, Hertz phase2, unsigned registerSelectShift);

    const std::string& name() const override { return name_; }
    void access(BusCycle& cycle, Address deviceAddress) override;
    void reset(bool asserted) override;

    // --- wiring ---
    // an attached pin is a real net

    void attachPortA(unsigned bit, Signal& line);
    void attachPortB(unsigned bit, Signal& line);
    void attachCa1(Signal& line);
    void attachCa2(Signal& line);
    void attachCb1(Signal& line);
    void attachCb2(Signal& line);
    // a shift clock apart from CB1 (the duo's msc)
    void attachShiftClock(Signal& line);

    // a glu-built via: port access leaves the flags (pb 140)
    void setPortAccessClearsFlags(bool clears) { portAccessClearsFlags_ = clears; }

    // CA2's flag follows the line (primetime's dreq)
    void setCa2FlagFollowsLevel(bool follows);

    // pins with fixed directions (whitney's via2)
    void setFixedDirections(uint8_t aMask, uint8_t aOutputs, uint8_t bMask, uint8_t bOutputs) {
        fixedA_ = aMask; fixedAOut_ = static_cast<uint8_t>(aOutputs & aMask);
        fixedB_ = bMask; fixedBOut_ = static_cast<uint8_t>(bOutputs & bMask);
        ddra_ = withFixedA(ddra_);
        ddrb_ = withFixedB(ddrb_);
    }

    // active CA1 edges latched
    unsigned long long ca1Edges() const { return ca1Edges_; }
    // active CB1 edges latched
    unsigned long long cb1Edges() const { return cb1Edges_; }

    Signal& interruptRequest() { return irq_; }

    // --- inspection, for tests ---
    uint8_t readRegisterForTest(unsigned reg) { return readRegister(reg); }
    uint16_t timer1Counter() const { return counterAt(t1Start_, t1LoadTick_); }
    uint16_t timer2Counter() const { return counterAt(t2Start_, t2LoadTick_); }
    uint8_t interruptFlags() const { return static_cast<uint8_t>(ifr_ | (irqAsserted() ? kIrqAny : 0)); }
    uint8_t interruptEnable() const { return ier_; }
    // ACR bit 4: shifting out
    bool shiftsOut() const { return (acr_ & 0x10u) != 0; }
    // timer 2 time-outs while armed
    unsigned timer2Timeouts() const { return t2Timeouts_; }

private:
    uint8_t readRegister(unsigned reg);
    void writeRegister(unsigned reg, uint8_t value);

    // --- ports ---
    uint8_t readPortA();
    uint8_t readPortB();
    void updatePortA();
    void updatePortB();
    bool pinLevel(Signal* const* port, unsigned bit, uint8_t outputRegister) const;

    // --- control lines ---
    void onCa1(bool level);
    void onCa2(bool level);
    void onCb1(bool level);
    void onCb2(bool level);
    // an edge of the external shift clock
    void onExternalShiftClock(bool rising, bool falling);
    void handshakeOnPortARead();
    void handshakeOnPortAWrite();
    void handshakeOnPortBWrite();

    // --- timers ---
    uint16_t counterAt(uint16_t start, Tick loadTick) const;
    void startTimer1();
    void timer1TimedOut();
    void startTimer2();
    void timer2TimedOut();
    void countPb6Pulse();
    void setPb7(bool high);

    // --- shift register ---
    unsigned shiftMode() const { return (acr_ >> 2) & 7u; }
    void restartShift();
    // drive or release CB2
    void updateCb2Drive();
    // CB1 is an output only when clocked inside
    void updateCb1Drive();
    void shiftPulse();

    // --- interrupts ---
    void setFlag(uint8_t bit);
    void clearFlag(uint8_t bit);
    bool irqAsserted() const { return (ifr_ & ier_ & 0x7Fu) != 0; }
    void updateIrq();

    std::string name_;
    bool portAccessClearsFlags_ = true;
    bool ca2FlagFollowsLevel_ = false;
    // restore CA2's flag to the line's level
    void refreshCa2Level();
    Machine& machine_;
    Hertz phase2_;
    // master ticks per phase-2 cycle, read on use
    Tick phase2Ticks() const {
        return const_cast<Machine&>(machine_).clock().ticksPerCycle(phase2_);
    }
    unsigned registerShift_;

    Signal& irq_;
    int irqDriver_ = 0;

    Signal* portA_[8] = {};
    Signal* portB_[8] = {};
    int portADriver_[8] = {};
    int portBDriver_[8] = {};
    Signal* ca1_ = nullptr;
    Signal* ca2_ = nullptr;
    Signal* cb1_ = nullptr;
    Signal* cb2_ = nullptr;
    Signal* shiftClock_ = nullptr;
    bool shiftClockLevel_ = true;
    int ca2Driver_ = 0;
    int cb1Driver_ = 0;
    int cb2Driver_ = 0;

    Scheduler::Handle t1Event_ = 0, t2Event_ = 0, shiftEvent_ = 0, shiftFlagEvent_ = 0;
    uint16_t t2PulseCounter_ = 0;

    uint8_t ora_ = 0, orb_ = 0, ddra_ = 0, ddrb_ = 0;
    uint8_t fixedA_ = 0, fixedAOut_ = 0, fixedB_ = 0, fixedBOut_ = 0;
    uint8_t withFixedA(uint8_t v) const { return static_cast<uint8_t>((v & ~fixedA_) | fixedAOut_); }
    uint8_t withFixedB(uint8_t v) const { return static_cast<uint8_t>((v & ~fixedB_) | fixedBOut_); }
    uint8_t ira_ = 0, irb_ = 0;  // input latches (ACR bits 0 and 1)
    unsigned long long ca1Edges_ = 0;
    unsigned long long cb1Edges_ = 0;
    uint8_t acr_ = 0, pcr_ = 0, ifr_ = 0, ier_ = 0;
    uint8_t sr_ = 0;
    unsigned shiftCount_ = 0;
    bool shifting_ = false;
    // cb2's level as an output
    unsigned t2Timeouts_ = 0;
    bool cb2Output_ = false;
    // cb1's level as a shift-clock output
    bool cb1Output_ = true;

    uint16_t t1Latch_ = 0, t2Latch_ = 0;
    uint16_t t1Start_ = 0, t2Start_ = 0;
    Tick t1LoadTick_ = 0, t2LoadTick_ = 0;
    bool t1Armed_ = false;  // one-shot: interrupt logic still live
    bool t2Armed_ = false;
    bool pb7_ = true;
    bool ca1Level_ = false, ca2Level_ = false;
    bool cb1Level_ = false, cb2Level_ = false;
    bool pb6Level_ = false;
    bool inReset_ = false;
};

}  // namespace happymac
