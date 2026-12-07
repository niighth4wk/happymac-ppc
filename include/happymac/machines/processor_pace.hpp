// processor_pace.hpp - machine time charged per instruction
// references: none (the faster processor is an experimental fiction)

#pragma once

#include "happymac/core/types.hpp"

namespace happymac {

// an instruction's cost: its cycles, or a fraction with the faster processor
// devices keep the master clock, so system clocks keep real speed
// near i/o an instruction costs full time, for counted handshakes
class ProcessorPace {
public:
    // how long after i/o the processor stays at its own speed (a choice)
    static constexpr double kIoWindowSeconds = 200e-6;

    ProcessorPace(Tick ticksPerCycle, unsigned multiplier, Tick ioWindowTicks = 0)
        : tick_(ticksPerCycle), multiplier_(multiplier ? multiplier : 1),
          ioWindow_(ioWindowTicks) {}

    // machine time for cycles; the fraction left carries to the next
    // the plain case small enough to inline into the run loop
    Tick charge(unsigned cycles, Tick now = 0, Tick lastIo = ~Tick(0)) {
        if (multiplier_ == 1) return Tick(cycles) * tick_;
        return chargeFaster(cycles, now, lastIo);
    }

    Tick ticksPerCycle() const { return tick_; }
    unsigned multiplier() const { return multiplier_; }
    // instructions charged in full because they were near i/o
    unsigned long long nearIo() const { return nearIo_; }

private:
    [[gnu::noinline]] Tick chargeFaster(unsigned cycles, Tick now, Tick lastIo) {
        const Tick full = Tick(cycles) * tick_;
        if (lastIo != ~Tick(0) && now >= lastIo && now - lastIo < ioWindow_) {
            ++nearIo_;
            return full;
        }
        const Tick whole = full + carry_;
        // the same quotient in 64 bits when it fits, far cheaper
        if (whole <= Tick(UINT64_MAX)) {
            const uint64_t w = uint64_t(whole);
            carry_ = w % multiplier_;
            return w / multiplier_;
        }
        carry_ = whole % multiplier_;
        return whole / multiplier_;
    }

    Tick tick_;
    unsigned multiplier_;
    Tick ioWindow_;
    Tick carry_ = 0;
    unsigned long long nearIo_ = 0;
};

}  // namespace happymac
