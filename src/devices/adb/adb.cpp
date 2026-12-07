// adb.cpp - the adb transceiver of the se and macintosh ii
// references: GMFH ch. 8 (tables 8-12, 8-13, 8-14)

#include "happymac/devices/adb/adb.hpp"

namespace happymac {
namespace {

// via link bit time; undocumented, kept short
constexpr unsigned kBitMicroseconds = 10;

// bus timing, GMFH table 8-14
constexpr unsigned kBusBitCellMicroseconds = 100;
constexpr unsigned kAttentionMicroseconds = 800;
constexpr unsigned kSyncMicroseconds = 65;
constexpr unsigned kStopToStartMicroseconds = 200;
constexpr unsigned kDeviceTimeoutMicroseconds = 260;
// a byte is eight bit cells
constexpr unsigned kByteMicroseconds = 8 * kBusBitCellMicroseconds;
// attention, sync, command byte, stop bit
constexpr unsigned kCommandMicroseconds =
    kAttentionMicroseconds + kSyncMicroseconds +
    kByteMicroseconds + kBusBitCellMicroseconds;
// command end to an answer's first byte
constexpr unsigned kFirstByteMicroseconds =
    kStopToStartMicroseconds + kBusBitCellMicroseconds + kByteMicroseconds;

// command encoding, GMFH table 8-13
constexpr uint8_t commandAddress(uint8_t c) { return (c >> 4) & 0x0Fu; }
constexpr unsigned commandCode(uint8_t c) { return (c >> 2) & 3u; }
constexpr unsigned commandRegister(uint8_t c) { return c & 3u; }
constexpr unsigned kCodeReserved0 = 0;   ///< SendReset / Flush live here
constexpr unsigned kCodeListen = 2;
constexpr unsigned kCodeTalk = 3;

}  // namespace

AdbTransceiver::AdbTransceiver(std::string name, Machine& machine)
    : name_(std::move(name)), machine_(machine) {}

void AdbTransceiver::attachClock(Signal& line) {
    clock_ = &line;
    clockDriver_ = line.addDriver();
    // the transceiver clocks the via's shift register
    line.drive(clockDriver_, true);
    clockHigh_ = true;
}

void AdbTransceiver::attachData(Signal& line) {
    data_ = &line;
    dataDriver_ = line.addDriver();
    line.driveTristate(dataDriver_, true, false);
}

void AdbTransceiver::attachState0(Signal& line) {
    st0_ = &line;
    line.observe([this](bool) { onStateLines(); });
}

void AdbTransceiver::attachState1(Signal& line) {
    st1_ = &line;
    line.observe([this](bool) { onStateLines(); });
}

void AdbTransceiver::attachInterrupt(Signal& line) {
    interrupt_ = &line;
    interruptDriver_ = line.addDriver();
    // active low; nothing pending is released
    line.drive(interruptDriver_, true);
}

void AdbTransceiver::start() {
    running_ = true;
    // reset samples the state lines
    reset();
}

void AdbTransceiver::reset() {
    // "the default transaction state on startup or reset is 3"
    state_ = State::Idle;
    phase_ = Phase::Idle;
    halfCycles_ = 0;
    toHost_.clear();
    fromHost_.clear();
    listening_ = false;
    machine_.scheduler().cancel(edge_);
    edge_ = 0;
    machine_.scheduler().cancel(settle_);
    settle_ = 0;
    machine_.scheduler().cancel(start_);
    start_ = 0;
    busReadyAt_ = 0;
    for (AdbDevice* d : devices_) d->reset();

    // read the pins again; the rom may already hold state 0
    if (running_) onStateLines();

    updateInterrupt();
}

Tick AdbTransceiver::microseconds(unsigned us) const {
    // 128-bit: rate times delay can pass 2^64
    return Tick(machine_.clock().masterRate()) * us / 1000000u;
}

AdbDevice* AdbTransceiver::deviceAt(unsigned address) {
    for (AdbDevice* d : devices_)
        if (d->address() == address) return d;
    return nullptr;
}

void AdbTransceiver::onStateLines() {
    if (!running_ || !st0_ || !st1_) return;
    // both state lines are sampled together, once settled
    machine_.scheduler().cancel(settle_);
    settle_ = machine_.scheduler().scheduleAfter(
        0, [this] { settle_ = 0; evaluateState(); }, "ADB state settle");
}

void AdbTransceiver::deliverListen() {
    if (!listening_ || fromHost_.empty()) return;
    // a listen ends when the host stops sending
    AdbDevice* d = deviceAt(commandAddress(lastCommand_));
    if (d) d->listen(commandRegister(lastCommand_), fromHost_);
    fromHost_.clear();
}

void AdbTransceiver::evaluateState() {
    if (!running_ || !st0_ || !st1_) return;
    const unsigned bits = (st1_->level() ? 2u : 0u) | (st0_->level() ? 1u : 0u);
    const State next = static_cast<State>(bits);
    if (next == state_) return;
    state_ = next;
    // a waiting byte belongs to the state just left
    machine_.scheduler().cancel(start_);
    start_ = 0;

    switch (state_) {
        case State::Command:
            // release the line as the next command begins
            updateInterrupt();
            deliverListen();
            // state 0 starts a command and aborts any other
            toHost_.clear();
            fromHost_.clear();
            listening_ = false;
            // not at once: the host may still load the byte
            phase_ = Phase::Idle;
            machine_.scheduler().cancel(edge_);
            edge_ = 0;
            start_ = machine_.scheduler().scheduleAfter(
                microseconds(AdbTransceiver::kCommandResponseMicroseconds),
                [this] { start_ = 0; beginByte(/*sending=*/false); }, "ADB command");
            break;

        case State::Even:
        case State::Odd:
            // set the reply flag on the way into the state
            replyExhausted_ = !listening_ && toHost_.empty();
            updateInterrupt();
            // states 1 and 2 alternate for data bytes
            startDataByte();
            break;

        case State::Idle:
            // idle: repeat the last talk every 11 ms
            phase_ = Phase::Idle;
            machine_.scheduler().cancel(edge_);
            edge_ = 0;
            deliverListen();
            machine_.scheduler().cancel(autopoll_);
            autopoll_ = machine_.scheduler().scheduleAfter(
                microseconds(kAutopollMilliseconds * 1000),
                [this] { autopoll(); }, "ADB autopoll");
            updateInterrupt();
            break;
    }
}

void AdbTransceiver::startDataByte() {
    machine_.scheduler().cancel(start_);
    start_ = 0;
    const Tick now = machine_.scheduler().now();
    if (busReadyAt_ <= now) {
        clockDataByte();
        return;
    }
    start_ = machine_.scheduler().scheduleAfter(
        busReadyAt_ - now, [this] { start_ = 0; clockDataByte(); }, "ADB bus");
}

void AdbTransceiver::clockDataByte() {
    const bool sending = !listening_;
    const Tick now = machine_.scheduler().now();
    beginByte(sending);
    // reply bytes follow a byte time apart
    if (sending)
        busReadyAt_ += microseconds(kByteMicroseconds);
    else
        busReadyAt_ = (busReadyAt_ > now ? busReadyAt_ : now) +
                      microseconds(kByteMicroseconds);
}

void AdbTransceiver::beginByte(bool sending, bool consume) {
    if (sending) {
        // the shift clock runs even when nobody answers; zeros
        outbound_ = 0;
        if (!toHost_.empty()) {
            outbound_ = toHost_.front();
            if (consume) {
                toHost_.pop_front();
                ++bytesToHost_;
            }
        }
    }
    phase_ = sending ? Phase::Sending : Phase::Receiving;
    inbound_ = 0;
    halfCycles_ = 0;
    clockHigh_ = true;
    if (clock_) clock_->drive(clockDriver_, true);
    if (!sending && data_) data_->driveTristate(dataDriver_, true, false);
    scheduleEdge(microseconds(kBitMicroseconds / 2));
}

void AdbTransceiver::scheduleEdge(Tick delay) {
    machine_.scheduler().cancel(edge_);
    edge_ = machine_.scheduler().scheduleAfter(
        delay, [this] { clockEdge(); }, "ADB clock");
}

void AdbTransceiver::clockEdge() {
    edge_ = 0;
    if (phase_ == Phase::Idle) return;
    const bool sending = phase_ == Phase::Sending;

    if (clockHigh_) {
        // falling edge: the sender's bit goes out first
        if (sending && data_) {
            const bool bit = (outbound_ & 0x80u) != 0;
            outbound_ = static_cast<uint8_t>(outbound_ << 1);
            data_->driveTristate(dataDriver_, bit, true);
        }
        clockHigh_ = false;
        if (clock_) clock_->drive(clockDriver_, false);
        scheduleEdge(microseconds(kBitMicroseconds / 2));
        return;
    }

    // rising edge: the bit is latched
    if (!sending && data_)
        inbound_ = static_cast<uint8_t>((inbound_ << 1) |
                                        (data_->level() ? 1u : 0u));
    clockHigh_ = true;
    if (clock_) clock_->drive(clockDriver_, true);
    ++halfCycles_;
    if (halfCycles_ < 8) {
        scheduleEdge(microseconds(kBitMicroseconds / 2));
        return;
    }

    // eight cycles; the via raises its own interrupt
    phase_ = Phase::Idle;
    if (sending) {
        if (data_) data_->driveTristate(dataDriver_, true, false);
        return;
    }
    if (state_ == State::Command) {
        completeCommand(inbound_);
        return;
    }
    // a listen's data byte for the device
    fromHost_.push_back(inbound_);
    ++bytesFromHost_;
}

void AdbTransceiver::completeCommand(uint8_t command) {
    lastCommand_ = command;
    ++commands_;
    commandRing_[commandAt_] = command;
    commandAt_ = (commandAt_ + 1) % kCommandRing;
    ++commandCount_;
    ++commandHistogram_[command];

    listening_ = false;
    toHost_.clear();
    fromHost_.clear();

    // the command occupies the bus first (table 8-14)
    const Tick commandEnd =
        machine_.scheduler().now() + microseconds(kCommandMicroseconds);
    busReadyAt_ = commandEnd;

    const unsigned code = commandCode(command);
    const unsigned reg = commandRegister(command);
    const unsigned address = commandAddress(command);
    updateServiceRequest(deviceAt(address));
    // only a talk expects a reply
    expectedReply_ = false;
    answered_ = false;

    if (code == kCodeReserved0) {
        // SendReset ignores the address; Flush does not
        if (reg == 0) {
            for (AdbDevice* d : devices_) d->reset();
        } else if (reg == 1) {
            if (AdbDevice* d = deviceAt(address)) d->flush();
        }
        // reserved encodings do nothing
        updateInterrupt();
        return;
    }

    if (code == kCodeTalk) {
        expectedReply_ = true;
        answered_ = false;
        if (AdbDevice* d = deviceAt(address)) {
            for (uint8_t b : d->talk(reg)) toHost_.push_back(b);
            answered_ = !toHost_.empty();
        }
        busReadyAt_ = commandEnd + microseconds(answered_
                                                    ? kFirstByteMicroseconds
                                                    : kDeviceTimeoutMicroseconds);
        updateInterrupt();
        return;
    }

    if (code == kCodeListen) {
        listening_ = true;
        busReadyAt_ = commandEnd + microseconds(kStopToStartMicroseconds +
                                                kBusBitCellMicroseconds);
        return;
    }
    // command code 01 is reserved
}

void AdbTransceiver::autopoll() {
    autopoll_ = 0;
    if (!running_ || state_ != State::Idle) return;
    // idle repeats only a talk, every 11 ms
    AdbDevice* polled = deviceAt(commandAddress(lastCommand_));

    updateServiceRequest(polled);

    if (commandCode(lastCommand_) == kCodeTalk && toHost_.empty() && polled) {
        expectedReply_ = true;
        answered_ = false;
        for (uint8_t b : polled->talk(commandRegister(lastCommand_)))
            toHost_.push_back(b);
        answered_ = !toHost_.empty();
    }
    updateInterrupt();

    if (phase_ == Phase::Idle && (!toHost_.empty() || otherWantsService_)) {
        // a poll takes bus time like any command
        const unsigned busMicroseconds =
            kCommandMicroseconds + (answered_ ? kFirstByteMicroseconds : 0);
        machine_.scheduler().cancel(start_);
        start_ = machine_.scheduler().scheduleAfter(
            microseconds(busMicroseconds),
            [this] {
                start_ = 0;
                if (state_ != State::Idle || phase_ != Phase::Idle) return;
                if (toHost_.empty() && !otherWantsService_) return;
                busReadyAt_ = machine_.scheduler().now();
                beginByte(/*sending=*/true, /*consume=*/false);
            },
            "ADB poll");
    }
    autopoll_ = machine_.scheduler().scheduleAfter(
        microseconds(kAutopollMilliseconds * 1000), [this] { autopoll(); },
        "ADB autopoll");
}

std::string AdbTransceiver::recentCommands() const {
    std::string out;
    char buf[8];
    const size_t n = commandCount_ < kCommandRing ? commandCount_ : kCommandRing;
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(buf, sizeof buf, " $%02X",
                      commandRing_[(commandAt_ + kCommandRing - n + i) %
                                   kCommandRing]);
        out += buf;
    }
    return out;
}

void AdbTransceiver::updateServiceRequest(const AdbDevice* to) {
    // an addressed device is answering, not requesting service
    otherWantsService_ = false;
    for (const AdbDevice* d : devices_)
        if (d != to && d->serviceRequested()) {
            otherWantsService_ = true;
            return;
        }
}

void AdbTransceiver::updateInterrupt() {
    if (!interrupt_) return;
    // low: a reply byte not from a device, or a service request
    // the rom reads it at the even byte as "device absent" ($403650)
    // between commands it is a service request
    // a reply also ends where the line goes low (centris 610 rom)
    const bool serviceRequest = state_ == State::Idle && otherWantsService_;
    const bool notReplyByte =
        (state_ == State::Even || state_ == State::Odd) && expectedReply_ &&
        replyExhausted_;
    interrupt_->drive(interruptDriver_, !(serviceRequest || notReplyByte));
}

}  // namespace happymac
