// power_supply.hpp - a power supply software can switch off
// references: GMFH ch. 9; Macintosh IIsi Developer Note ch. 5

#pragma once

#include <cstdint>
#include <functional>
#include <utility>

#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// off by /POWEROFF (ii family) or PFW (iisi), after 2 ms
// a level changed back in time cancels the change
class PowerSupply {
public:
    // GMFH: "switch off after 2 ms"
    static constexpr unsigned kSwitchMicroseconds = 2000;

    // the state when plugged in
    explicit PowerSupply(Machine& machine, bool on = true) : machine_(machine), on_(on) {}

    // /POWEROFF, active low: off for good
    void attachPowerOff(Signal& line) {
        line.observe([this](bool level) {
            if (level || switchingOff_) return;
            switchingOff_ = true;
            follow(false);
        });
    }

    // PFW: on while high, off while low
    void attachPowerFailWarning(Signal& line) {
        line.observe([this](bool level) { follow(level); });
    }

    bool on() const { return on_; }
    // told each time it comes on or goes off
    void observe(std::function<void(bool)> f) { observer_ = std::move(f); }

private:
    void follow(bool want) {
        const uint64_t generation = ++generation_;
        const Tick delay = Tick(machine_.clock().masterRate()) * kSwitchMicroseconds / 1'000'000u;
        machine_.scheduler().scheduleAfter(delay, [this, want, generation] {
            if (generation != generation_ || on_ == want) return;
            on_ = want;
            if (observer_) observer_(on_);
        }, "power supply");
    }

    Machine& machine_;
    bool on_;
    bool switchingOff_ = false;
    uint64_t generation_ = 0;
    std::function<void(bool)> observer_;
};

}  // namespace happymac
