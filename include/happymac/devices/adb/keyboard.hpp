// keyboard.hpp - the macintosh plus keyboard
// references: GMFH 2nd ed. ch. 7

#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the keyboard clocks every byte; only the computer starts
class MacintoshKeyboard {
public:
    // GMFH table 7-4
    enum Command : uint8_t {
        kInquiry = 0x10,      ///< key transition code, or Null after 0.25 s
        kInstant = 0x14,      ///< the same, without the wait
        kModelNumber = 0x16,  ///< resets the keyboard and identifies it
        kTest = 0x36,         ///< self-test: ACK or NAK
    };

    // fixed responses
    static constexpr uint8_t kNull = 0x7B;
    static constexpr uint8_t kAck = 0x7D;
    static constexpr uint8_t kNak = 0x77;
    // keypad prefix
    static constexpr uint8_t kKeypad = 0x79;
    static constexpr uint8_t kShiftDown = 0x71;

    // model 3, next device 1, nothing after it
    static constexpr uint8_t kModelResponse = 0x01 | (3u << 1) | (1u << 4);

    // bit 7 high is a key-up
    static constexpr uint8_t kUpFlag = 0x80;

    // marks an arrow key, sent by the keypad protocol
    static constexpr uint8_t kKeypadKey = 0x80;

    MacintoshKeyboard(std::string name, Machine& machine);

    const std::string& name() const { return name_; }

    void attachClock(Signal& line);
    void attachData(Signal& line);

    void start();
    void reset();

    // queue a transition by its key-down code
    void key(uint8_t downCode, bool down);

    bool pending() const { return !pending_.empty(); }
    uint8_t lastCommand() const { return lastCommand_; }
    // complete exchanges so far
    unsigned exchanges() const { return exchanges_; }

private:
    // inquiry waits for a key before it answers (GMFH ch. 7)
    enum class Phase { Idle, Receiving, AwaitingRelease, Waiting, Sending };
    static constexpr unsigned kInquiryWaitMicroseconds = 250000;

    void onData(bool level);
    void scheduleEdge(Tick delay);
    void clockEdge();
    void beginSending();
    void send(uint8_t byte);
    uint8_t answer(uint8_t command);
    void releaseData();
    Tick microseconds(unsigned us) const;

    std::string name_;
    Machine& machine_;
    Signal* clock_ = nullptr;
    Signal* data_ = nullptr;
    int clockDriver_ = 0;
    int dataDriver_ = 0;

    Phase phase_ = Phase::Idle;
    bool running_ = false;
    bool clockHigh_ = true;
    // half-cycles in this byte; sixteen per byte
    unsigned halfCycles_ = 0;
    uint8_t inbound_ = 0;
    uint8_t outbound_ = 0;
    uint8_t lastCommand_ = 0;
    unsigned exchanges_ = 0;
    Scheduler::Handle edge_ = 0;
    std::deque<uint8_t> pending_;
};

}  // namespace happymac
