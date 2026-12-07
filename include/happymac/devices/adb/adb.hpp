// adb.hpp - adb devices and the se and ii transceiver
// references: GMFH ch. 8; Inside Macintosh: Devices ch. 5

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "happymac/machines/machine.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// an adb device: four registers, speaks when asked
class AdbDevice {
public:
    virtual ~AdbDevice() = default;

    AdbDevice(std::string name, uint8_t address, uint8_t handler)
        : name_(std::move(name)), address_(address), handler_(handler),
          defaultAddress_(address), defaultHandler_(handler) {}

    const std::string& name() const { return name_; }
    uint8_t address() const { return address_; }
    uint8_t handler() const { return handler_; }

    // holds the bus low to ask for a poll
    virtual bool serviceRequested() const { return false; }
    // register 3 bit 13, service request enable
    bool serviceRequestEnabled() const { return srqEnabled_; }

    // an empty answer is a timeout on the wire
    virtual std::vector<uint8_t> talk(unsigned reg) {
        if (reg == 3) return registerThree();
        return {};
    }

    virtual void listen(unsigned reg, const std::vector<uint8_t>& data) {
        if (reg == 3) setRegisterThree(data);
    }

    virtual void flush() {}

    // SendReset: back to "their power-on states" - address, handler, and
    // able to "assert Service Request signals" (GMFH ch. 8)
    virtual void reset() {
        address_ = defaultAddress_;
        handler_ = defaultHandler_;
        srqEnabled_ = true;
    }

protected:
    // register 3 (IM Devices table 5-2); talked, its address field is a
    // random number, not the address (IM Devices p. 5-15)
    std::vector<uint8_t> registerThree() {
        return {static_cast<uint8_t>(0x40u | (srqEnabled_ ? 0x20u : 0x00u) |
                                     randomAddress()),
                handler_};
    }

    // a 16-bit lfsr stands in for the device's free-running count
    uint8_t randomAddress() {
        const unsigned out = random_ & 1u;
        random_ = static_cast<uint16_t>(random_ >> 1);
        if (out) random_ ^= 0xB400u;
        return static_cast<uint8_t>(random_ & 0x0Fu);
    }

    // listen register 3: the handler byte decides (GMFH table 8-17)
    // $FE moves the address, $00 address and enable, others stored
    void setRegisterThree(const std::vector<uint8_t>& data) {
        if (data.size() < 2) return;
        const uint8_t address = static_cast<uint8_t>(data[0] & 0x0Fu);
        switch (data[1]) {
        case 0xFF:
        case 0xFD:
            return;
        case 0xFE:
            address_ = address;
            return;
        case 0x00:
            address_ = address;
            srqEnabled_ = (data[0] & 0x20u) != 0;
            return;
        default:
            if (recognisesHandler(data[1])) handler_ = data[1];
            return;
        }
    }

    // unrecognised handlers are ignored
    virtual bool recognisesHandler(uint8_t handler) const {
        (void)handler;
        return true;
    }

    std::string name_;
    uint8_t address_;
    uint8_t handler_;
    uint8_t defaultAddress_;
    uint8_t defaultHandler_;
    bool srqEnabled_ = true;
    // seeded apart, so two devices do not answer alike
    uint16_t random_ = static_cast<uint16_t>(0xACE1u ^ (defaultAddress_ * 0x1F1u));
};

// an adb keyboard at address 2 (GMFH tables 8-7, 8-8)
// register 2 answers the modifiers; 0 is down
class AdbKeyboard : public AdbDevice {
public:
    AdbKeyboard() : AdbDevice("ADB keyboard", 2, 0x01) {}

    // register 2 bits, table 8-8
    struct Modifier {
        uint8_t code;
        unsigned bit;
    };
    static constexpr Modifier kModifiers[] = {
        {0x33, 14},   // Delete
        {0x39, 13},   // Caps Lock
        {0x7F, 12},   // Reset: the power key
        {0x3B, 11},   // Control
        {0x38, 10},   // Shift
        {0x3A, 9},    // Option
        {0x37, 8},    // Command
    };

    // the power key's code, sent in both halves (figure 8-9: "7F 7F")
    static constexpr uint8_t kPowerKey = 0x7F;

    // queue a transition; false is a release
    void key(uint8_t code, bool down) {
        held_[code & 0x7Fu] = down;
        pending_.push_back(static_cast<uint8_t>((down ? 0u : 0x80u) |
                                                (code & 0x7Fu)));
        // modifiers go to the queue and register 2
        for (const Modifier& m : kModifiers) {
            if (m.code != (code & 0x7Fu)) continue;
            if (down) modifiers_ |= (1u << m.bit);
            else modifiers_ &= ~(1u << m.bit);
        }
    }

    bool serviceRequested() const override { return !pending_.empty(); }

    // transitions waiting to be collected
    size_t pendingTransitions() const { return pending_.size(); }

    // register 0 answers only with data
    std::vector<uint8_t> talk(unsigned reg) override {
        if (reg == 3) return registerThree();
        if (reg == 2) {
            // active low; reserved bits read 1
            const uint16_t live = static_cast<uint16_t>(~modifiers_);
            return {static_cast<uint8_t>(live >> 8),
                    static_cast<uint8_t>(live & 0xFFu)};
        }
        if (reg != 0) return {};
        // "only a device with data responds"
        if (pending_.empty()) return {};
        uint8_t first = 0xFF, second = 0xFF;
        if (!pending_.empty()) {
            first = pending_.front();
            pending_.pop_front();
        }
        if ((first & 0x7Fu) == kPowerKey) return {first, first};
        if (!pending_.empty() && (pending_.front() & 0x7Fu) != kPowerKey) {
            second = pending_.front();
            pending_.pop_front();
        }
        return {first, second};
    }

    void flush() override { pending_.clear(); }

    // a reset forgets reports, not held keys
    void reset() override {
        AdbDevice::reset();
        pending_.clear();
        for (unsigned code = 0; code < held_.size(); ++code)
            if (held_[code]) pending_.push_back(static_cast<uint8_t>(code));
    }

    // held modifiers; inverted only in talk
    uint16_t heldModifiers() const { return modifiers_; }
    // any key held now
    bool anyKeyDown() const {
        for (bool k : held_) if (k) return true;
        return false;
    }

private:
    std::array<bool, 128> held_{};
    std::deque<uint8_t> pending_;
    uint16_t modifiers_ = 0;
};

// an adb mouse at address 3; signed relative counts
class AdbMouse : public AdbDevice {
public:
    AdbMouse() : AdbDevice("ADB mouse", 3, 0x01) {}

    void move(int dx, int dy) {
        x_ += dx;
        y_ += dy;
        moved_ = true;
    }
    void setButton(bool down) {
        if (down != button_) moved_ = true;
        button_ = down;
    }

    bool serviceRequested() const override { return moved_; }

    // travel not yet reported, and reports sent
    unsigned long long reportsSent() const { return reports_; }
    uint16_t lastReport() const { return last_; }

    int pendingX() const { return x_; }
    int pendingY() const { return y_; }

    // "only a device with data responds"
    std::vector<uint8_t> talk(unsigned reg) override {
        if (reg == 3) return registerThree();
        if (reg != 0) return {};
        if (!moved_) return {};
        const int8_t dy = clamp(y_);
        const int8_t dx = clamp(x_);
        x_ -= dx;
        y_ -= dy;
        moved_ = (x_ != 0 || y_ != 0);
        const uint8_t high = static_cast<uint8_t>((button_ ? 0x00u : 0x80u) |
                                                  (static_cast<uint8_t>(dy) &
                                                   0x7Fu));
        const uint8_t low = static_cast<uint8_t>(0x80u |
                                                 (static_cast<uint8_t>(dx) &
                                                  0x7Fu));
        ++reports_;
        last_ = static_cast<uint16_t>((unsigned(high) << 8) | low);
        return {high, low};
    }

    void flush() override { x_ = y_ = 0; moved_ = false; }

protected:
    // handlers 1 and 2 only (GMFH ch. 8)
    bool recognisesHandler(uint8_t handler) const override {
        return handler == 0x01 || handler == 0x02;
    }

private:
    // seven signed bits; the rest carries over
    static int8_t clamp(int v) {
        if (v > 63) return 63;
        if (v < -64) return -64;
        return static_cast<int8_t>(v);
    }

    mutable unsigned long long reports_ = 0;
    mutable uint16_t last_ = 0;
    int x_ = 0, y_ = 0;
    bool button_ = false;
    bool moved_ = false;
};

// the adb transceiver of the se and macintosh ii
// st0 and st1 select one of four states (GMFH table 8-12)
// devices answer by transaction; bus timing is charged
class AdbTransceiver {
public:
    enum class State : unsigned { Command = 0, Even = 1, Odd = 2, Idle = 3 };

    // idle repeats the last talk every 11 ms
    static constexpr unsigned kAutopollMilliseconds = 11;

    // command start delay; the ii rom needs over 30 us
    static constexpr unsigned kCommandResponseMicroseconds = 100;

    AdbTransceiver(std::string name, Machine& machine);

    void attachClock(Signal& line);
    void attachData(Signal& line);
    void attachState0(Signal& line);
    void attachState1(Signal& line);
    void attachInterrupt(Signal& line);

    void addDevice(AdbDevice& device) { devices_.push_back(&device); }

    void start();
    void reset();

    // --- diagnostics --------------------------------------------------------
    State state() const { return state_; }
    unsigned commands() const { return commands_; }
    uint8_t lastCommand() const { return lastCommand_; }
    unsigned bytesToHost() const { return bytesToHost_; }

    // the last few command bytes, oldest first
    std::string recentCommands() const;

    // what the transceiver is doing
    const char* phaseName() const {
        return phase_ == Phase::Idle ? "idle"
             : phase_ == Phase::Sending ? "sending" : "receiving";
    }
    unsigned halfCyclesDone() const { return halfCycles_; }
    bool edgePending() const { return edge_ != 0; }
    bool started() const { return running_; }
    unsigned bytesFromHost() const { return bytesFromHost_; }
    // how often each command byte was issued
    const unsigned* commandHistogram() const { return commandHistogram_; }

private:
    enum class Phase { Idle, Receiving, Sending };

    void onStateLines();
    void evaluateState();
    // clock the next data byte when the bus is free
    void startDataByte();
    void clockDataByte();
    void deliverListen();
    // clock one byte; the idle poll keeps its first
    void beginByte(bool sending, bool consume = true);
    void scheduleEdge(Tick delay);
    void clockEdge();
    void completeCommand(uint8_t command);
    void updateInterrupt();
    // a service request from some other device
    void updateServiceRequest(const AdbDevice* to);
    void autopoll();
    Tick microseconds(unsigned us) const;
    AdbDevice* deviceAt(unsigned address);

    std::string name_;
    Machine& machine_;
    Signal* clock_ = nullptr;
    Signal* data_ = nullptr;
    Signal* st0_ = nullptr;
    Signal* st1_ = nullptr;
    Signal* interrupt_ = nullptr;
    int clockDriver_ = 0, dataDriver_ = 0, interruptDriver_ = 0;

    std::vector<AdbDevice*> devices_;

    State state_ = State::Idle;
    Phase phase_ = Phase::Idle;
    bool clockHigh_ = true;
    unsigned halfCycles_ = 0;
    uint8_t inbound_ = 0;
    uint8_t outbound_ = 0;

    uint8_t lastCommand_ = 0;
    bool listening_ = false;
    // a talk, and whether it was answered
    bool expectedReply_ = false;
    bool answered_ = false;
    // the reply state's byte is past the reply
    bool replyExhausted_ = false;
    bool otherWantsService_ = false;
    std::deque<uint8_t> toHost_;
    std::vector<uint8_t> fromHost_;

    unsigned commands_ = 0;
    unsigned bytesToHost_ = 0;
    static constexpr size_t kCommandRing = 48;
    uint8_t commandRing_[kCommandRing] = {};
    size_t commandAt_ = 0, commandCount_ = 0;
    unsigned bytesFromHost_ = 0;
    unsigned commandHistogram_[256] = {};

    Scheduler::Handle edge_ = 0;
    Scheduler::Handle settle_ = 0;
    Scheduler::Handle autopoll_ = 0;
    // when the bus frees for the next byte
    Tick busReadyAt_ = 0;
    Scheduler::Handle start_ = 0;
    bool running_ = false;
};

}  // namespace happymac
