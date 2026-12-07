// egret.cpp - egret, the 68hc05 adb, clock and pram microcontroller
// references: Macintosh LC Developer Note; MC68HC05K3 data sheet; M68HC05 Technical Book; Egret firmware 341S0850

#include "happymac/devices/adb/egret.hpp"

#include <algorithm>

namespace happymac {

Egret::Egret(std::vector<uint8_t> rom) : rom_(std::move(rom)) {
    rom_.resize(kRomBytes, 0xFF);
}

void Egret::reset() {
    settle();
    // reset clears the ddrs and irq latch (K3 7.3.2)
    ddr_.fill(0);
    irqLatched_ = false;
    // the firmware writes clock and interrupts before use
    clock_ = 0;
    tick_ = 0;
    timer_ = 0;
    timerCycles_ = 0;
    for (unsigned p = 0; p < kPorts; ++p) drive(p);
    cpu_.reset();
}

uint8_t Egret::read(uint16_t a) {
    a &= 0x1FFF;
    if (a >= kRomBase) return rom_[a - kRomBase];
    if (a >= kRamLowBase && a < kRamTop) return ram_[a - kRamLowBase];
    switch (a) {
    case 0x00: case 0x01: case 0x02: {
        if (replaying_) return reads_[replayAt_++];
        // input pins read the pin; outputs the latch (K3 7.3.1)
        const uint8_t pins = pins_.portLevel ? pins_.portLevel(a) : 0xFF;
        const uint8_t v = static_cast<uint8_t>((latch_[a] & ddr_[a]) | (pins & ~ddr_[a]));
        if (recording_) reads_.push_back(v);
        return v;
    }
    case 0x03: return port3_;
    case 0x04: case 0x05: case 0x06: return ddr_[a - 4];
    case kClock: return clock_;
    case kTimer: return timer_;
    case kCounter: return static_cast<uint8_t>(timerCycles_ >> 2);
    case kTick: return tick_;
    default: return 0xFF;   // nothing the firmware reads
    }
}

void Egret::write(uint16_t a, uint8_t v) {
    a &= 0x1FFF;
    if (a >= kRamLowBase && a < kRamTop) {
        if (ramHook_) ramHook_(a, v, cpu_.registers().pc);
        ram_[a - kRamLowBase] = v;
        return;
    }
    switch (a) {
    case 0x00: case 0x01: case 0x02: latch_[a] = v; drive(a); return;
    case 0x03: port3_ = v; return;
    case 0x04: case 0x05: case 0x06: ddr_[a - 4] = v; drive(a - 4); return;
    case kClock: clock_ = v; return;
    case kTimer:
        // flags clear by writing 0 ($1E84)
        timer_ = static_cast<uint8_t>((v & ~(kTimerFlagA | kTimerFlagB)) |
                                      (timer_ & v & (kTimerFlagA | kTimerFlagB)));
        return;
    case kTick:
        // flag clears by writing 0 ($1E2A)
        tick_ = static_cast<uint8_t>((v & ~kTickFlag) | (tick_ & v & kTickFlag));
        return;
    default: return;
    }
}

void Egret::advanceTimer(unsigned busCycles) {
    // ripple counter: TOF every 1024 cycles, rti per K3 8.1
    const uint32_t before = timerCycles_;
    timerCycles_ += busCycles;
    if ((before >> 10) != (timerCycles_ >> 10)) timer_ = static_cast<uint8_t>(timer_ | kTimerFlagA);
    const unsigned tap = 14u + (timer_ & kTimerRate);
    if ((before >> tap) != (timerCycles_ >> tap)) timer_ = static_cast<uint8_t>(timer_ | kTimerFlagB);
}

void Egret::drive(unsigned p) {
    if (holdDrives_) {
        heldDrives_ = static_cast<uint8_t>(heldDrives_ | (1u << p));
        return;
    }
    if (pins_.portDriven) pins_.portDriven(p, ddr_[p], latch_[p]);
}

void Egret::flushDrives() {
    const uint8_t held = heldDrives_;
    heldDrives_ = 0;
    for (unsigned p = 0; p < kPorts; ++p)
        if (held & (1u << p)) drive(p);
}

void Egret::runOn(Scheduler& scheduler, Tick ticksPerFastCycle) {
    if (scheduler_) {
        settle();
        scheduler_->cancel(next_);
        scheduler_->cancel(flush_);
    }
    holdDrives_ = false;
    flushDrives();
    scheduler_ = &scheduler;
    ticksPerFastCycle_ = ticksPerFastCycle;
    beginInstruction();
}

void Egret::beginInstruction() {
    // time has reached every instruction run ahead of it
    if (ahead_) {
        ahead_ = false;
        if (aheadCount_ == aheadLimit_) aheadLimit_ = std::min(aheadLimit_ * 2, kAheadMost);
    }
    if (mayRunAhead() && !writesPortNext()) {
        runAhead(scheduler_->now());
        return;
    }
    // the clock at the instruction's start times it all
    const uint64_t unit = fastClock() ? 1u : kSlowCycle;
    const M68hc05::AccessCycles at = cpu_.upcomingAccesses();
    const unsigned readAt = at.read ? at.read - 1 : 0;   // cycles in
    const unsigned writeAt = at.write ? at.write - 1 : 0;
    if (readAt == 0) {
        carryOut(unit, 0, writeAt);
        return;
    }
    next_ = scheduler_->scheduleAfter(
        ticksPerFastCycle_ * unit * readAt,
        [this, unit, readAt, writeAt] { carryOut(unit, readAt, writeAt); }, "Egret");
}

// one instruction, interrupt or waiting cycle, with the timer and tick it moves
uint64_t Egret::stepOnce(uint64_t unit) {
    holdDrives_ = true;
    const unsigned cycles = cpu_.step();
    holdDrives_ = false;
    advanceTimer(cycles);
    const uint64_t spent = cycles * unit;
    secondPhase_ += spent;
    if (secondPhase_ >= kFastHz) {
        secondPhase_ -= kFastHz;
        tick_ = static_cast<uint8_t>(tick_ | kTickFlag);
    }
    return spent;
}

void Egret::carryOut(uint64_t unit, unsigned readAt, unsigned writeAt) {
    const uint64_t spent = stepOnce(unit);
    bool flushing = false;
    if (heldDrives_) {
        if (writeAt > readAt) {
            flush_ = scheduler_->scheduleAfter(ticksPerFastCycle_ * unit * (writeAt - readAt),
                                               [this] { flushDrives(); }, "Egret write");
            flushing = true;
        } else {
            flushDrives();
        }
    }
    const uint64_t rest = spent > unit * readAt ? spent - unit * readAt : 1;
    // the instructions after a write still to land read the pins it drives: they wait for it
    if (!flushing && mayRunAhead()) {
        runAhead(scheduler_->now() + ticksPerFastCycle_ * rest);
        return;
    }
    next_ = scheduler_->scheduleAfter(ticksPerFastCycle_ * rest,
                                      [this] { beginInstruction(); }, "Egret");
}

// --- running ahead ---

void Egret::setRunAhead(bool on) {
    if (!on) settle();
    runAheadOn_ = on;
}

bool Egret::mayRunAhead() const {
    // never past an instrument, nor an irq pin something else drives
    return runAheadOn_ && scheduler_ && !ramHook_ && !cpu_.hooked() && !pins_.irqLevel;
}

bool Egret::writesPortNext() {
    const int a = cpu_.nextOperandWrite();
    if (a < 0) return false;
    const unsigned m = unsigned(a) & 0x1FFF;
    return m <= 6 && m != 3;   // ports A-C and their directions
}

void Egret::save(Saved& s) const {
    s.cpu = cpu_.state();
    s.ram = ram_;
    s.port3 = port3_;
    s.clock = clock_;
    s.timer = timer_;
    s.tick = tick_;
    s.timerCycles = timerCycles_;
    s.secondPhase = secondPhase_;
    s.irqLatched = irqLatched_;
    s.irqLevel = irqLevel_;
}

void Egret::load(const Saved& s) {
    cpu_.setState(s.cpu);
    ram_ = s.ram;
    port3_ = s.port3;
    clock_ = s.clock;
    timer_ = s.timer;
    tick_ = s.tick;
    timerCycles_ = s.timerCycles;
    secondPhase_ = s.secondPhase;
    irqLatched_ = s.irqLatched;
    irqLevel_ = s.irqLevel;
}

// run from an instruction starting at begin up to the next one that writes a
// port, which gets its own event at its start, as every instruction had
void Egret::runAhead(Tick begin) {
    save(saved_);
    savedBegin_ = begin;
    reads_.clear();
    aheadCount_ = 0;
    recording_ = true;
    Tick b = begin;
    while (aheadCount_ < aheadLimit_ && !writesPortNext()) {
        const uint64_t unit = fastClock() ? 1u : kSlowCycle;
        const M68hc05::AccessCycles at = cpu_.upcomingAccesses();
        const unsigned readAt = at.read ? at.read - 1 : 0;
        const Tick r = b + ticksPerFastCycle_ * unit * readAt;
        const uint64_t spent = stepOnce(unit);
        const uint64_t rest = spent > unit * readAt ? spent - unit * readAt : 1;
        b = r + ticksPerFastCycle_ * rest;
        ++aheadCount_;
    }
    recording_ = false;
    ahead_ = aheadCount_ > 0;
    aheadInstructions_ += aheadCount_;
    next_ = scheduler_->schedule(b, [this] { beginInstruction(); }, "Egret");
}

// back to the board's time: the run's start again, and its instructions up
// to now run once more with the pins they read then. an instruction whose
// read falls on this very tick ran before what changes now, as an event due
// now runs before the processor's access
void Egret::settle() {
    if (!ahead_) return;
    ahead_ = false;
    ++aheadSettles_;
    aheadLimit_ = std::max(aheadLimit_ / 2, kAheadLeast);
    const Tick t = scheduler_->now();
    scheduler_->cancel(next_);
    load(saved_);
    replaying_ = true;
    replayAt_ = 0;
    Tick b = savedBegin_;
    for (unsigned i = 0;; ++i) {
        const uint64_t unit = fastClock() ? 1u : kSlowCycle;
        const M68hc05::AccessCycles at = cpu_.upcomingAccesses();
        const unsigned readAt = at.read ? at.read - 1 : 0;
        const unsigned writeAt = at.write ? at.write - 1 : 0;
        const Tick r = b + ticksPerFastCycle_ * unit * readAt;
        if (i == aheadCount_ || r > t) {
            replaying_ = false;
            if (b > t)
                next_ = scheduler_->schedule(b, [this] { beginInstruction(); }, "Egret");
            else
                next_ = scheduler_->schedule(
                    r, [this, unit, readAt, writeAt] { carryOut(unit, readAt, writeAt); }, "Egret");
            return;
        }
        const uint64_t spent = stepOnce(unit);
        const uint64_t rest = spent > unit * readAt ? spent - unit * readAt : 1;
        b = r + ticksPerFastCycle_ * rest;
    }
}

void Egret::irqChanged() {
    settle();
    // irq is negative-edge sensitive; an edge latches
    const bool level = irqPinHigh();
    if (irqLevel_ && !level) irqLatched_ = true;
    irqLevel_ = level;
}

uint16_t Egret::pendingInterrupt() {
    if (irqLatched_) return kVectorIrq;
    if ((timer_ & kTimerFlagA && timer_ & kTimerEnableA) ||
        (timer_ & kTimerFlagB && timer_ & kTimerEnableB))
        return kVectorTimer;
    if ((tick_ & kTickFlag) && (tick_ & kTickEnable)) return kVectorTick;
    return 0;
}

void Egret::acceptInterrupt(uint16_t vector) {
    if (vector == kVectorIrq) irqLatched_ = false;
}

uint64_t Egret::run(uint64_t fastCycles) {
    uint64_t done = 0;
    while (done < fastCycles) {
        const unsigned cycles = cpu_.step();
        advanceTimer(cycles);
        const uint64_t spent = fastClock() ? cycles : uint64_t(cycles) * kSlowCycle;
        done += spent;
        // the one-second tick counts the crystal
        secondPhase_ += spent;
        if (secondPhase_ >= kFastHz) {
            secondPhase_ -= kFastHz;
            tick_ = static_cast<uint8_t>(tick_ | kTickFlag);
        }
    }
    return done;
}

}  // namespace happymac
