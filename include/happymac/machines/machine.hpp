// machine.hpp - a machine: devices, decode rules, signals, clocks
// references: MC68030 User's Manual sec. 6; M68000PRM (RESET); Guide to the Macintosh Family Hardware 2e ch. 3, 4

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "happymac/core/address_decoder.hpp"
#include "happymac/core/bus.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// a composition and wiring, not per-model special cases
class Machine {
public:
    // a bus watchdog: the se's 265 ms; the classic has none (GMFH ch. 3)
    static constexpr Tick kNoWatchdog = 0;

    // a harness limit, not hardware: the emulator giving up
    // hung() tells it from a real /BERR; off by default
    static constexpr Tick kNoStallLimit = 0;

    Machine(std::string name, AddressDecoder::Unmapped unmapped)
        : name_(std::move(name)), decoder_(unmapped) {}

    const std::string& name() const { return name_; }
    Scheduler& scheduler() { return scheduler_; }
    MasterClock& clock() { return clock_; }
    AddressDecoder& decoder() { return decoder_; }

    // bus ticks per re-presentation of a stalled cycle
    void setBusClockTicks(Tick t) { busClockTicks_ = t; }

    void setBusWatchdog(Tick ticks) { watchdogTicks_ = ticks; }
    Tick busWatchdog() const { return watchdogTicks_; }

    // in master ticks, not processor cycles
    void setStallLimit(Tick ticks) { stallLimitTicks_ = ticks; }
    Tick stallLimit() const { return stallLimitTicks_; }

    // true once an access has stalled past the limit; latched
    bool hung() const { return hung_; }
    // the address the machine hung on
    Address hungAddress() const { return hungAddress_; }
    void clearHung() { hung_ = false; hungAddress_ = 0; }

    Signal& addSignal(std::string signalName, Combine combine, bool idle = false) {
        signals_.push_back(
            std::make_unique<Signal>(std::move(signalName), combine, idle));
        return *signals_.back();
    }

    // one bus cycle to completion; a pending cycle lets time pass
    // an observer of completed cycles, for diagnostics only
    // the RESET instruction's wire to the board (M68000PRM)
    using ResetOutput = std::function<void()>;
    void setResetOutput(ResetOutput reset) { resetOutput_ = std::move(reset); }
    // pulse the reset line
    void driveResetOutput() { if (resetOutput_) resetOutput_(); }

    using AccessObserver = std::function<void(const BusCycle&)>;
    // an address translator between processor and decoder (the ii's amu)
    void setAddressTranslator(std::function<Address(Address)> translate) {
        translate_ = std::move(translate);
        decoder_.touch();
    }
    // whether anything is translating addresses now
    bool translating() const { return static_cast<bool>(translate_); }

    // the wait states the board's general logic inserts (GMFH ch. 3)
    using WaitStates = std::function<unsigned(const BusCycle&)>;
    void setWaitStates(WaitStates waits) {
        waitStates_ = std::move(waits);
        decoder_.touch();
    }

    // wait states where they fall: before the device sees the cycle
    // the total is unchanged; off by default
    void setWaitStatesWhereTheyFall(bool on) {
        waitsWhereTheyFall_ = on;
        decoder_.touch();
    }
    // set around each step, so instruments move no time
    void setProcessorActive(bool on) { processorActive_ = on; }

    // plain ram and rom answered by the decoder itself: the same result, faster
    void setDirectMemory(bool on) { directMemory_ = on; }

    // when the cpu last finished an i/o cycle; for the faster processor
    static constexpr Tick kNever = ~Tick(0);
    Tick lastIoAccess() const { return lastIoAccess_; }
    // bus cycles that may have changed something: writes, i/o, faults,
    // stalls, a new map; for telling whether the processor made any
    unsigned long long busEffects() const { return effects_; }

    // wait states since last called, in processor clocks
    unsigned takeWaitStates() {
        const unsigned taken = pendingWaitStates_;
        pendingWaitStates_ = 0;
        return taken;
    }

    void setAccessObserver(AccessObserver observer) {
        accessObserver_ = std::move(observer);
        decoder_.touch();
    }
    bool observed() const { return static_cast<bool>(accessObserver_); }

    // which decode rule claimed an address, or nullptr
    const DecodeRule* ruleFor(Address a) const {
        a = decoder_.decodedAddress(a);
        for (const auto& r : decoder_.rules())
            if (r.matches(a, decoder_.mode())) return &r;
        return nullptr;
    }

    // an instrument's read: memory devices only, asked directly, no time
    // charged and no decoder state moved; false for anything else
    bool inspect(Address a, unsigned size, BusData& out) {
        if (translate_) a = translate_(a);
        const Address d = decoder_.decodedAddress(a);
        for (const auto& r : decoder_.rules()) {
            if (!r.matches(d, decoder_.mode()) || r.acknowledgeOnly) continue;
            if (r.io || r.device == nullptr || r.device->isIo() ||
                (r.portBytes != 0 && size > r.portBytes) || !r.device->holdsMemory(r.deviceAddress(d), size))
                return false;
            BusCycle c;
            c.address = d;
            c.size = size;
            c.kind = AccessKind::Read;
            r.device->access(c, r.deviceAddress(d));
            if (c.termination != Termination::Dtack) return false;
            out = c.data;
            return true;
        }
        return false;
    }

    // an instrument's write, as inspect reads: memory devices only, no time
    // charged; a cpu cache is not told
    bool deposit(Address a, unsigned size, BusData value) {
        if (translate_) a = translate_(a);
        const Address d = decoder_.decodedAddress(a);
        for (const auto& r : decoder_.rules()) {
            if (!r.matches(d, decoder_.mode()) || r.acknowledgeOnly) continue;
            if (r.io || r.device == nullptr || r.device->isIo() ||
                (r.portBytes != 0 && size > r.portBytes))
                return false;
            BusCycle c;
            c.address = d;
            c.size = size;
            c.kind = AccessKind::Write;
            c.data = value;
            r.device->access(c, r.deviceAddress(d));
            return c.termination == Termination::Dtack;
        }
        return false;
    }

    Termination access(BusCycle& cycle) {
        const MapMode modeBefore = decoder_.mode();
        // translate once, but never an interrupt acknowledge (GMFH ch. 3)
        if (translate_ && cycle.kind != AccessKind::InterruptAck)
            cycle.address = translate_(cycle.address);
        bool waited = false;
        if (waitsWhereTheyFall_ && processorActive_ && waitStates_ &&
            cycle.kind != AccessKind::InterruptAck) {
            const unsigned waits = waitStates_(cycle);
            if (waits) scheduler_.runUntil(scheduler_.now() + Tick(waits) * busClockTicks_);
            waited = true;
        }
        const Tick started = scheduler_.now();

        for (;;) {
            if (!directMemory_ || !decoder_.presentDirect(cycle)) decoder_.present(cycle);
            if (cycle.finished()) {
                if (processorActive_ && decoder_.lastAccessIo()) lastIoAccess_ = scheduler_.now();
                if (waitStates_ && !waited) pendingWaitStates_ += waitStates_(cycle);
                // only a memory read that ended normally leaves everything as it was
                if (cycle.kind != AccessKind::Read || decoder_.lastAccessIo() ||
                    cycle.termination != Termination::Dtack || decoder_.mode() != modeBefore)
                    ++effects_;
                if (accessObserver_) accessObserver_(cycle);
                return cycle.termination;
            }

            // stalled: advance one bus clock so other devices run
            ++effects_;
            scheduler_.runUntil(scheduler_.now() + busClockTicks_);

            if (watchdogTicks_ != kNoWatchdog &&
                scheduler_.now() - started >= watchdogTicks_) {
                // the machine's own timeout ends the stall with /BERR
                cycle.termination = Termination::Berr;
                if (accessObserver_) accessObserver_(cycle);
                return cycle.termination;
            }

            if (stallLimitTicks_ != kNoStallLimit &&
                scheduler_.now() - started >= stallLimitTicks_) {
                // the emulator giving up: the result is not to be believed
                hung_ = true;
                hungAddress_ = cycle.address;
                cycle.termination = Termination::Berr;
                if (accessObserver_) accessObserver_(cycle);
                return cycle.termination;
            }
        }
    }

    // CIIN, the 68030's cache inhibit input, by physical address (MC68030UM 6.1)
    void setCacheInhibitIn(std::function<bool(Address)> f) {
        cacheInhibitIn_ = std::move(f);
    }
    bool cacheInhibitIn(Address physical) const {
        return cacheInhibitIn_ ? cacheInhibitIn_(physical) : false;
    }

    BusData read(Address a, unsigned size, Termination* how = nullptr,
                 bool burstRequest = false) {
        BusCycle c;
        c.address = a;
        c.size = size;
        c.kind = AccessKind::Read;
        c.burstRequest = burstRequest;
        const Termination t = access(c);
        if (how) *how = t;
        return c.data;
    }

    Termination write(Address a, unsigned size, BusData value) {
        BusCycle c;
        c.address = a;
        c.size = size;
        c.kind = AccessKind::Write;
        c.data = value;
        return access(c);
    }

private:
    std::string name_;
    Scheduler scheduler_;
    MasterClock clock_;
    AddressDecoder decoder_;
    std::vector<std::unique_ptr<Signal>> signals_;
    AccessObserver accessObserver_;
    WaitStates waitStates_;
    unsigned pendingWaitStates_ = 0;
    bool waitsWhereTheyFall_ = false;
    bool processorActive_ = false;
    bool directMemory_ = false;
    Tick lastIoAccess_ = kNever;
    unsigned long long effects_ = 0;
    ResetOutput resetOutput_;
    Tick busClockTicks_ = 1;
    std::function<Address(Address)> translate_;
    std::function<bool(Address)> cacheInhibitIn_;
    Tick watchdogTicks_ = kNoWatchdog;
    Tick stallLimitTicks_ = kNoStallLimit;
    bool hung_ = false;
    Address hungAddress_ = 0;
};

}  // namespace happymac
