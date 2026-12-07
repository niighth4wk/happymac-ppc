// mouse.hpp - the macintosh quadrature mouse
// references: Inside Macintosh Vol III "The Mouse"

#pragma once

#include <string>

#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// two wheels, each an interrupt and a quadrature line
// interrupts go to the scc, quadrature to the via
// transitions are paced; faster travel is lost
class Mouse {
public:
    // counts a second; measured, not documented
    static constexpr unsigned kCountsPerSecond = 8000;

    // one frame of travel at that rate
    static constexpr int kMaxPending = kCountsPerSecond / 50;

    // settable, for measuring the rate
    void setCountsPerSecond(unsigned rate) {
        if (rate) countsPerSecond_ = rate;
    }
    unsigned countsPerSecond() const { return countsPerSecond_; }
    void setMaxPending(int counts) { maxPending_ = counts; }
    int maxPending() const { return maxPending_; }
    // travel lost to a full queue
    unsigned long long discarded() const { return discarded_; }

    Mouse(std::string name, Machine& machine)
        : name_(std::move(name)), machine_(machine) {}

    void start();

    const std::string& name() const { return name_; }

    // X1, Y1 to the scc's /DCD inputs
    void attachXInterrupt(Signal& line);
    void attachYInterrupt(Signal& line);
    // X2, Y2 to via port B
    void attachXQuadrature(Signal& line);
    void attachYQuadrature(Signal& line);
    // button to via port B bit 3, low when down
    void attachButton(Signal& line);

    // one step at once; +x right, +y down
    void step(int dx, int dy);
    // queue travel, released over time
    void move(int dx, int dy);
    void setButton(bool down);

    int pendingX() const { return pendingX_; }
    int pendingY() const { return pendingY_; }

    int phaseX() const { return phaseX_; }
    int phaseY() const { return phaseY_; }

private:
    // not "emit": a qt macro
    void advanceWheel(Signal* interrupt, Signal* quadrature, int& phase, int driverA,
              int driverB, int direction);

    void releaseOneCount();

    std::string name_;
    Machine& machine_;
    int pendingX_ = 0;
    int pendingY_ = 0;
    bool running_ = false;
    Signal* xInterrupt_ = nullptr;
    Signal* yInterrupt_ = nullptr;
    Signal* xQuadrature_ = nullptr;
    Signal* yQuadrature_ = nullptr;
    Signal* button_ = nullptr;
    int xInterruptDriver_ = 0, yInterruptDriver_ = 0;
    int xQuadratureDriver_ = 0, yQuadratureDriver_ = 0;
    int buttonDriver_ = 0;
    int phaseX_ = 0;
    int phaseY_ = 0;
    unsigned countsPerSecond_ = kCountsPerSecond;
    int maxPending_ = kMaxPending;
    unsigned long long discarded_ = 0;
};

}  // namespace happymac
