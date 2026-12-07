// egret.hpp - egret, the 68hc05 adb, clock and pram microcontroller
// references: Macintosh LC Developer Note; MC68HC05K3 data sheet; M68HC05 Technical Book; Egret firmware 341S0850

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "happymac/cpu/m6805/m68hc05.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// egret: adb, clock, pram, reset and nmi in one 68hc05
// its map is derived from the firmware:
// rom $0F00-$1FFF; ram $0090-$01FF, pram at $0100
// ports $00-$02, directions $04-$06 (K3 layout)
// $07 clock: bit 3 pll on, bit 6 fast (2.097 MHz)
// $12 one-second tick: flag 6, enable 4
// $08/$09 timer (K3 TSCR); flags clear by writing 0
// stack $00E0-$00FF
class Egret : private M68hc05::Bus {
public:
    static constexpr uint16_t kRomBase = 0x0F00;
    static constexpr size_t kRomBytes = 0x1100;
    static constexpr uint16_t kRamLowBase = 0x0090;
    static constexpr uint16_t kRamTop = 0x0200;
    static constexpr unsigned kPorts = 3;

    // time in fast bus cycles; a slow cycle is 128
    static constexpr uint64_t kFastHz = 2'097'152;
    static constexpr unsigned kSlowCycle = 128;

    struct Pins {
        // pin level where the chip is not driving
        std::function<uint8_t(unsigned port)> portLevel;
        // driven mask and latch changed
        std::function<void(unsigned port, uint8_t driven, uint8_t level)> portDriven;
        // irq pin level
        std::function<bool()> irqLevel;
    };

    explicit Egret(std::vector<uint8_t> rom);

    void setPins(Pins pins) { pins_ = std::move(pins); }

    // the reset pin: held low and released
    void reset();

    // run alone, accesses at instruction start (instrument)
    uint64_t run(uint64_t fastCycles);

    // run on a board's clock, reads and writes at their own cycles
    void runOn(Scheduler& scheduler, Tick ticksPerFastCycle);

    // a port pin or irq pin changed outside
    void irqChanged();

    // the emulator's own: between its port writes the chip is run ahead of
    // the board's time, its port reads kept; an input pin that changes first
    // (inputChanged) puts it back and runs it again to that time. off by default
    void setRunAhead(bool on);
    void inputChanged() { settle(); }
    unsigned long long aheadInstructions() const { return aheadInstructions_; }
    unsigned long long aheadSettles() const { return aheadSettles_; }

    M68hc05& cpu() { settle(); return cpu_; }
    uint8_t peek(uint16_t a) { settle(); return read(a); }
    // write ram from outside, as a battery restore
    void poke(uint16_t a, uint8_t v) {
        settle();
        if (a >= kRamLowBase && a < kRamTop) ram_[a - kRamLowBase] = v;
    }
    uint8_t latch(unsigned p) const { return latch_[p]; }
    uint8_t direction(unsigned p) const { return ddr_[p]; }
    bool fastClock() const { return (clock_ & kPllOn) && (clock_ & kBusFast); }
    uint8_t parameterRam(unsigned i) {
        settle();
        return ram_[0x0100 - kRamLowBase + (i & 0xFF)];
    }
    void setParameterRam(unsigned i, uint8_t v) {
        settle();
        ram_[0x0100 - kRamLowBase + (i & 0xFF)] = v;
    }
    // instrument: the firmware's own ram writes
    using RamHook = std::function<void(uint16_t address, uint8_t value, uint16_t pc)>;
    void onRamWrite(RamHook h) { ramHook_ = std::move(h); }

private:
    uint8_t read(uint16_t a) override;
    void write(uint16_t a, uint8_t v) override;
    uint16_t pendingInterrupt() override;
    void acceptInterrupt(uint16_t vector) override;
    bool irqPinHigh() override { return pins_.irqLevel ? pins_.irqLevel() : true; }
    uint16_t resetVector() override { return 0x1FFE; }
    uint8_t stackFloor() override { return 0xE0; }

    void advanceTimer(unsigned busCycles);
    void drive(unsigned p);
    void beginInstruction();
    void carryOut(uint64_t unit, unsigned readAt, unsigned writeAt);
    void flushDrives();
    uint64_t stepOnce(uint64_t unit);

    // --- running ahead ---
    struct Saved {
        M68hc05::State cpu;
        std::array<uint8_t, kRamTop - kRamLowBase> ram{};
        uint8_t port3 = 0, clock = 0, timer = 0, tick = 0;
        uint32_t timerCycles = 0;
        uint64_t secondPhase = 0;
        bool irqLatched = false, irqLevel = true;
    };
    void save(Saved& s) const;
    void load(const Saved& s);
    bool writesPortNext();
    bool mayRunAhead() const;
    void runAhead(Tick begin);
    void settle();
    // instructions per run ahead: halved by a run put back, doubled by one that stands
    static constexpr unsigned kAheadLeast = 16, kAheadMost = 4096;

    enum : uint8_t { kClock = 0x07, kTimer = 0x08, kCounter = 0x09, kTick = 0x12 };
    enum : uint8_t { kTimerRate = 0x03 };
    enum : uint8_t { kPllOn = 1u << 3, kBusFast = 1u << 6 };
    enum : uint8_t { kTickFlag = 1u << 6, kTickEnable = 1u << 4 };
    enum : uint8_t {
        kTimerFlagA = 1u << 7, kTimerFlagB = 1u << 6,
        kTimerEnableA = 1u << 5, kTimerEnableB = 1u << 4,
    };
    static constexpr uint16_t kVectorIrq = 0x1FFA;
    static constexpr uint16_t kVectorTimer = 0x1FF8;
    static constexpr uint16_t kVectorTick = 0x1FF6;

    M68hc05 cpu_{*this};
    std::vector<uint8_t> rom_;
    std::array<uint8_t, kRamTop - kRamLowBase> ram_{};
    Pins pins_;
    std::array<uint8_t, kPorts> latch_{};
    std::array<uint8_t, kPorts> ddr_{};
    uint8_t port3_ = 0;
    uint8_t clock_ = 0;
    uint8_t timer_ = 0;
    uint32_t timerCycles_ = 0;     // bus cycles since reset: the ripple counter's input
    uint8_t tick_ = 0;
    uint64_t secondPhase_ = 0;     // fast cycles into the current second
    bool irqLatched_ = false;
    bool irqLevel_ = true;
    RamHook ramHook_;
    // the board's scheduler; drives wait for their cycle
    Scheduler* scheduler_ = nullptr;
    Tick ticksPerFastCycle_ = 0;
    Scheduler::Handle next_ = 0, flush_ = 0;
    bool holdDrives_ = false;
    uint8_t heldDrives_ = 0;
    // run ahead: the chip at the run's start, its first instruction's start,
    // how many ran, and each port read's value in order
    bool runAheadOn_ = false;
    bool ahead_ = false, recording_ = false, replaying_ = false;
    Saved saved_;
    Tick savedBegin_ = 0;
    unsigned aheadCount_ = 0, aheadLimit_ = kAheadMost;
    std::vector<uint8_t> reads_;
    size_t replayAt_ = 0;
    unsigned long long aheadInstructions_ = 0, aheadSettles_ = 0;
};

}  // namespace happymac
