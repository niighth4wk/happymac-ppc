// mouse.cpp - the macintosh quadrature mouse
// references: Inside Macintosh Vol III "The Mouse"

#include "happymac/devices/adb/mouse.hpp"

namespace happymac {

namespace {

// the quadrature cycle; index is the phase
constexpr bool kInterrupt[4] = {false, true,  true,  false};
constexpr bool kQuadrature[4] = {false, false, true,  true};

}  // namespace

void Mouse::attachXInterrupt(Signal& line) {
    xInterrupt_ = &line;
    xInterruptDriver_ = line.addDriver();
    line.drive(xInterruptDriver_, kInterrupt[phaseX_]);
}

void Mouse::attachYInterrupt(Signal& line) {
    yInterrupt_ = &line;
    yInterruptDriver_ = line.addDriver();
    line.drive(yInterruptDriver_, kInterrupt[phaseY_]);
}

void Mouse::attachXQuadrature(Signal& line) {
    xQuadrature_ = &line;
    xQuadratureDriver_ = line.addDriver();
    line.drive(xQuadratureDriver_, kQuadrature[phaseX_]);
}

void Mouse::attachYQuadrature(Signal& line) {
    yQuadrature_ = &line;
    yQuadratureDriver_ = line.addDriver();
    line.drive(yQuadratureDriver_, kQuadrature[phaseY_]);
}

void Mouse::attachButton(Signal& line) {
    button_ = &line;
    buttonDriver_ = line.addDriver();
    // "0 = mouse button is down"
    line.drive(buttonDriver_, true);
}

void Mouse::advanceWheel(Signal* interrupt, Signal* quadrature, int& phase,
                 int interruptDriver, int quadratureDriver, int direction) {
    if (direction == 0) return;
    phase = (phase + (direction > 0 ? 1 : 3)) & 3;
    // quadrature settles before the interrupt edge
    if (quadrature) quadrature->drive(quadratureDriver, kQuadrature[phase]);
    if (interrupt) interrupt->drive(interruptDriver, kInterrupt[phase]);
}

void Mouse::step(int dx, int dy) {
    // right and down run the wheels opposite ways
    advanceWheel(xInterrupt_, xQuadrature_, phaseX_, xInterruptDriver_,
         xQuadratureDriver_, dx);
    advanceWheel(yInterrupt_, yQuadrature_, phaseY_, yInterruptDriver_,
         yQuadratureDriver_, -dy);
}

void Mouse::start() {
    if (running_) return;
    running_ = true;
    releaseOneCount();
}

void Mouse::move(int dx, int dy) {
    // queue travel; the scc latches one edge at a time
    pendingX_ += dx;
    pendingY_ += dy;
    // the wheel has no memory; count what is lost
    auto clamp = [this](int& pending) {
        if (pending > maxPending_) {
            discarded_ += unsigned(pending - maxPending_);
            pending = maxPending_;
        } else if (pending < -maxPending_) {
            discarded_ += unsigned(-maxPending_ - pending);
            pending = -maxPending_;
        }
    };
    clamp(pendingX_);
    clamp(pendingY_);
}

void Mouse::releaseOneCount() {
    const int stepX = (pendingX_ > 0) ? 1 : (pendingX_ < 0 ? -1 : 0);
    const int stepY = (pendingY_ > 0) ? 1 : (pendingY_ < 0 ? -1 : 0);
    if (stepX || stepY) {
        step(stepX, stepY);
        pendingX_ -= stepX;
        pendingY_ -= stepY;
    }
    machine_.scheduler().scheduleAfter(
        machine_.clock().masterRate() / countsPerSecond_,
        [this] { releaseOneCount(); }, "mouse count");
}

void Mouse::setButton(bool down) {
    if (button_) button_->drive(buttonDriver_, !down);
}

}  // namespace happymac
