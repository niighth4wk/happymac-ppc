// keyboard.cpp - the macintosh plus keyboard
// references: GMFH 2nd ed. ch. 7

#include "happymac/devices/adb/keyboard.hpp"

#include <cstdio>
#include <utility>

#include "happymac/core/log.hpp"

namespace happymac {

namespace {

// sending: 160 us low, 170 us high (GMFH ch. 7)
constexpr unsigned kSendLowMicroseconds = 160;
constexpr unsigned kSendHighMicroseconds = 170;

// receiving: 180 us low, 220 us high
constexpr unsigned kReceiveLowMicroseconds = 180;
constexpr unsigned kReceiveHighMicroseconds = 220;

}  // namespace

// one multiply and divide for any master rate, in 128 bits
Tick MacintoshKeyboard::microseconds(unsigned us) const {
    return static_cast<Tick>(static_cast<unsigned __int128>(machine_.clock().masterRate()) *
                             us / 1000000u);
}

MacintoshKeyboard::MacintoshKeyboard(std::string name, Machine& machine)
    : name_(std::move(name)), machine_(machine) {}

void MacintoshKeyboard::attachClock(Signal& line) {
    clock_ = &line;
    clockDriver_ = line.addDriver();
    // only the keyboard drives the clock, normally high
    line.drive(clockDriver_, true);
    clockHigh_ = true;
}

void MacintoshKeyboard::attachData(Signal& line) {
    data_ = &line;
    dataDriver_ = line.addDriver();
    releaseData();
    line.observe([this](bool level) { onData(level); });
}

void MacintoshKeyboard::releaseData() {
    // released when not driving; the pull-up decides
    if (data_) data_->driveTristate(dataDriver_, true, false);
}

void MacintoshKeyboard::start() {
    running_ = true;
    if (data_ && !data_->level()) onData(false);
}

void MacintoshKeyboard::reset() {
    machine_.scheduler().cancel(edge_);
    phase_ = Phase::Idle;
    halfCycles_ = 0;
    inbound_ = outbound_ = 0;
    pending_.clear();
    releaseData();
    if (clock_) clock_->drive(clockDriver_, true);
    clockHigh_ = true;
}

void MacintoshKeyboard::key(uint8_t downCode, bool down) {
    // one byte per transition; keypad keys get a prefix
    if (downCode & kKeypadKey) {
        pending_.push_back(kKeypad);
        downCode = static_cast<uint8_t>(downCode & ~kKeypadKey);
    }
    pending_.push_back(static_cast<uint8_t>(down ? downCode
                                                 : (downCode | kUpFlag)));
    // a waiting inquiry reports it in this exchange
    if (phase_ == Phase::Waiting) {
        const uint8_t transition = pending_.front();
        pending_.pop_front();
        send(transition);
    }
}

// --- the handshake ---

void MacintoshKeyboard::onData(bool level) {
    if (!running_) return;
    // the computer pulls data low to start
    if (phase_ == Phase::Idle && !level) {
        phase_ = Phase::Receiving;
        clockHigh_ = true;
        halfCycles_ = 0;
        inbound_ = 0;
            scheduleEdge(microseconds(kReceiveHighMicroseconds));
        return;
    }
    // data high: ready for the response
    if (phase_ == Phase::AwaitingRelease && level) beginSending();
}

void MacintoshKeyboard::scheduleEdge(Tick delay) {
    // one oscillator: one pending edge
    machine_.scheduler().cancel(edge_);
    edge_ = machine_.scheduler().scheduleAfter(
        delay, [this] { clockEdge(); }, "keyboard clock");
}

void MacintoshKeyboard::beginSending() {
    // "If no key transition has occurred after 0.25 second,
    // the keyboard sends back a Null response" (GMFH ch. 7)
    if (inbound_ == kInquiry && pending_.empty()) {
        lastCommand_ = inbound_;
        phase_ = Phase::Waiting;
        releaseData();
        machine_.scheduler().cancel(edge_);
        edge_ = machine_.scheduler().scheduleAfter(
            microseconds(kInquiryWaitMicroseconds), [this] {
                edge_ = 0;
                if (phase_ == Phase::Waiting) send(kNull);
            }, "keyboard inquiry");
        return;
    }
    send(answer(inbound_));
}

void MacintoshKeyboard::send(uint8_t byte) {
    phase_ = Phase::Sending;
    halfCycles_ = 0;
    outbound_ = byte;
    releaseData();
    scheduleEdge(microseconds(kSendHighMicroseconds));
}

uint8_t MacintoshKeyboard::answer(uint8_t command) {
    lastCommand_ = command;
    if (Log::debugEnabled()) {
        char detail[64];
        std::snprintf(detail, sizeof detail, "%s: command $%02X",
                      name_.c_str(), command);
        Log::debug("kbd", detail);
    }
    switch (command) {
        case kModelNumber:
            // model number: reset and identify
            pending_.clear();
            return kModelResponse;
        case kTest:
            return kAck;
        case kInquiry:
        case kInstant:
        default:
            break;
    }
    // instant, or an inquiry with a key already waiting
    if (pending_.empty()) return kNull;
    const uint8_t transition = pending_.front();
    pending_.pop_front();
    return transition;
}

void MacintoshKeyboard::clockEdge() {
    edge_ = 0;                      // this one has fired; nothing to cancel
    if (phase_ == Phase::Idle) return;
    const bool sending = phase_ == Phase::Sending;

    if (clockHigh_) {
        // falling edge: the bit goes out first
        if (sending) {
            const bool bit = (outbound_ & 0x80u) != 0;
            outbound_ = static_cast<uint8_t>(outbound_ << 1);
            if (data_) data_->driveTristate(dataDriver_, bit, true);
        }
        clockHigh_ = false;
        if (clock_) clock_->drive(clockDriver_, false);
        scheduleEdge(microseconds(sending ? kSendLowMicroseconds
                                          : kReceiveLowMicroseconds));
    } else {
        // rising edge: read the computer's bit
        if (!sending && data_)
            inbound_ = static_cast<uint8_t>((inbound_ << 1) |
                                            (data_->level() ? 1u : 0u));
        clockHigh_ = true;
        if (clock_) clock_->drive(clockDriver_, true);
        ++halfCycles_;
        if (halfCycles_ < 8) {
            scheduleEdge(microseconds(sending ? kSendHighMicroseconds
                                              : kReceiveHighMicroseconds));
            return;
        }
        // eight cycles: the byte is done
        if (sending) {
            releaseData();
            phase_ = Phase::Idle;
            ++exchanges_;
            return;
        }
        phase_ = Phase::AwaitingRelease;
        // the line may already be released
        if (data_ && data_->level()) beginSending();
    }
}

}  // namespace happymac
