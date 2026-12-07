// adb_wire.cpp - the adb bus as a wire, the device end
// references: GMFH ch. 8 table 8-14

#include "happymac/devices/adb/adb_wire.hpp"

namespace happymac {

namespace {

// decoder thresholds between the nominal times
constexpr unsigned kOneZeroSplitUs = 50;
constexpr unsigned kBitLowMaxUs = 130;
constexpr unsigned kAttentionMinUs = 560;
constexpr unsigned kResetMinUs = 3000;
// stop to start: 140-260 us
constexpr unsigned kTurnaroundUs = 200;
// "service request low time 300 us"
constexpr unsigned kServiceRequestUs = 300;
// bit cell 100 us: 35/65 for a 1
constexpr unsigned kOneLowUs = 35, kOneHighUs = 65;
constexpr unsigned kZeroLowUs = 65, kZeroHighUs = 35;
// listen data ends after a long high
constexpr unsigned kListenEndUs = 300;

}  // namespace

AdbWire::AdbWire(Machine& machine, Signal& line)
    : machine_(machine), line_(line) {
    driver_ = line_.addDriver();
    // a device end at rest releases the line
    line_.drive(driver_, true);
    level_ = line_.level();
    line_.observe([this](bool level) { edge(level); });
}

void AdbWire::edge(bool level) {
    if (level == level_) return;
    level_ = level;
    const Tick now = machine_.scheduler().now();
    if (!level) {
        fallingEdge(now);
    } else {
        const Tick low = now - fellAt_;
        risingEdge(now, low);
    }
}

void AdbWire::fallingEdge(Tick now) {
    fellAt_ = now;
    if (state_ == State::CommandStop && !srqDriving_) {
        // service request: stretch the stop bit to 300 us
        const uint8_t address = static_cast<uint8_t>(command_ >> 4);
        for (AdbDevice* d : devices_) {
            if (d->address() != address && d->serviceRequested() &&
                d->serviceRequestEnabled()) {
                srqDriving_ = true;
                line_.drive(driver_, false);
                machine_.scheduler().scheduleAfter(
                    us(kServiceRequestUs),
                    [this] {
                        srqDriving_ = false;
                        line_.drive(driver_, true);
                    },
                    "ADB service request");
                break;
            }
        }
    }
}

void AdbWire::risingEdge(Tick now, Tick low) {
    (void)now;
    if (hook_)
        hook_(double(low) * 1e6 / double(machine_.clock().masterRate()),
              static_cast<unsigned>(state_));
    if (state_ == State::Talking) return;          // our own edges
    if (low >= us(kResetMinUs)) {
        // "bus low >= 3.0 ms" is a global reset
        for (AdbDevice* d : devices_) d->reset();
        state_ = State::Idle;
        return;
    }
    if (low >= us(kAttentionMinUs) && state_ != State::CommandStop) {
        state_ = State::CommandBits;
        bits_ = 0;
        shift_ = 0;
        return;
    }
    switch (state_) {
    case State::CommandBits:
        if (low > us(kBitLowMaxUs)) { state_ = State::Idle; return; }
        shift_ = (shift_ << 1) | (low < us(kOneZeroSplitUs) ? 1u : 0u);
        if (++bits_ == 8) {
            command_ = static_cast<uint8_t>(shift_);
            state_ = State::CommandStop;
        }
        return;
    case State::CommandStop:
        commandComplete();
        return;
    case State::ListenData: {
        if (low > us(kBitLowMaxUs)) { state_ = State::Idle; return; }
        listenBits_.push_back(low < us(kOneZeroSplitUs));
        const uint64_t generation = ++listenGeneration_;
        machine_.scheduler().scheduleAfter(
            us(kListenEndUs),
            [this, generation] {
                if (generation == listenGeneration_ &&
                    state_ == State::ListenData && level_)
                    finishListen();
            },
            "ADB listen end");
        return;
    }
    default:
        return;
    }
}

void AdbWire::commandComplete() {
    ++commands_;
    lastCommand_ = command_;
    ++histogram_[command_];
    if (hook_) hook_(-1.0, command_);
    state_ = State::Idle;
    const uint8_t address = static_cast<uint8_t>(command_ >> 4);
    const unsigned code = command_ & 0x0Fu;
    const unsigned reg = command_ & 0x03u;
    if (code == 0x0) {                       // 0000 SendReset
        for (AdbDevice* d : devices_) d->reset();
        return;
    }
    AdbDevice* target = nullptr;
    for (AdbDevice* d : devices_)
        if (d->address() == address) { target = d; break; }
    if (target == nullptr) return;           // nobody there: a timeout
    if (code == 0x1) { target->flush(); return; }   // 0001 Flush
    if ((code & 0xC) == 0x8) {               // 10rr Listen
        listener_ = target;
        listenBits_.clear();
        state_ = State::ListenData;
        return;
    }
    if ((code & 0xC) == 0xC) {               // 11rr Talk
        std::vector<uint8_t> data = target->talk(reg);
        if (data.empty()) return;            // "times out"
        state_ = State::Talking;
        machine_.scheduler().scheduleAfter(
            us(kTurnaroundUs),
            [this, target, data] { startTalk(*target, data); }, "ADB talk");
    }
}

void AdbWire::startTalk(AdbDevice& device, std::vector<uint8_t> data) {
    (void)device;
    ++talksAnswered_;
    talk_.clear();
    talkAt_ = 0;
    auto bit = [this](bool one) {
        talk_.push_back({false, one ? kOneLowUs : kZeroLowUs});
        talk_.push_back({true, one ? kOneHighUs : kZeroHighUs});
    };
    bit(true);                               // start bit: a 1
    for (uint8_t byte : data)
        for (int b = 7; b >= 0; --b) bit(((byte >> b) & 1u) != 0);
    // stop bit: a 0, then released
    talk_.push_back({false, kZeroLowUs});
    talk_.push_back({true, 0});
    driveNextHalf();
}

void AdbWire::driveNextHalf() {
    if (talkAt_ >= talk_.size()) {
        state_ = State::Idle;
        line_.drive(driver_, true);
        return;
    }
    const auto [level, duration] = talk_[talkAt_++];
    line_.drive(driver_, level);
    if (duration == 0) { state_ = State::Idle; return; }
    machine_.scheduler().scheduleAfter(us(duration),
                                       [this] { driveNextHalf(); },
                                       "ADB talk bit");
}

void AdbWire::finishListen() {
    state_ = State::Idle;
    // start bit, data, stop bit: drop the ends
    if (listener_ == nullptr || listenBits_.size() < 10) return;
    std::vector<uint8_t> bytes;
    const size_t dataBits = listenBits_.size() - 2;
    for (size_t i = 0; i + 8 <= dataBits; i += 8) {
        uint8_t v = 0;
        for (size_t b = 0; b < 8; ++b)
            v = static_cast<uint8_t>((v << 1) | (listenBits_[1 + i + b] ? 1u : 0u));
        bytes.push_back(v);
    }
    listener_->listen(command_ & 0x03u, bytes);
}

}  // namespace happymac
