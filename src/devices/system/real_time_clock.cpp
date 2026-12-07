// real_time_clock.cpp - the macintosh real-time clock and pram
// references: Inside Macintosh Vol III "The Real-Time Clock"

#include "happymac/devices/system/real_time_clock.hpp"

#include <cstdio>

#include "happymac/core/log.hpp"

namespace happymac {

RealTimeClock::RealTimeClock(std::string name, Machine& machine)
    : name_(std::move(name)), machine_(machine) {}

void RealTimeClock::attachData(Signal& line) {
    data_ = &line;
    dataDriver_ = line.addDriver();
    // released except while sending
    line.driveTristate(dataDriver_, false, false);
}

void RealTimeClock::attachClock(Signal& line) {
    clock_ = &line;
    clockLevel_ = line.level();
    line.observe([this](bool level) { onClock(level); });
}

void RealTimeClock::attachEnable(Signal& line) {
    enable_ = &line;
    line.observe([this](bool level) { onEnable(level); });
}

void RealTimeClock::attachOneSecond(Signal& line) {
    oneSecond_ = &line;
    oneSecondDriver_ = line.addDriver();
}

uint32_t RealTimeClock::secondsFromDate(int year, unsigned month,
                                        unsigned day, unsigned hour,
                                        unsigned minute, unsigned second) {
    if (year < 1904 || month < 1 || month > 12 || day < 1) return 0;

    // days before each month, common year
    static const unsigned before[12] = {0, 31, 59, 90, 120, 151,
                                        181, 212, 243, 273, 304, 334};
    auto leap = [](int y) {
        return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    };

    long long days = 0;
    for (int y = 1904; y < year; ++y) days += leap(y) ? 366 : 365;
    days += before[month - 1];
    if (month > 2 && leap(year)) ++days;
    days += static_cast<long long>(day) - 1;

    const long long seconds = days * 86400LL +
                              static_cast<long long>(hour) * 3600 +
                              static_cast<long long>(minute) * 60 + second;
    if (seconds < 0) return 0;
    // 32 bits; wraps in 2040
    return static_cast<uint32_t>(seconds & 0xFFFFFFFFLL);
}

void RealTimeClock::start() {
    tickSecond();
}

void RealTimeClock::tickSecond() {
    ++seconds_;
    // the clock pulses; the via picks the edge
    if (oneSecond_) {
        oneSecond_->drive(oneSecondDriver_, true);
        oneSecond_->drive(oneSecondDriver_, false);
    }
    machine_.scheduler().scheduleAfter(machine_.clock().masterRate(),
                                       [this] { tickSecond(); }, "RTC second");
}

// --- serial link ---

void RealTimeClock::onEnable(bool level) {
    // enabled while rTCEnb is low
    const bool nowEnabled = !level;
    if (nowEnabled == enabled_) return;
    enabled_ = nowEnabled;
    if (enabled_) beginTransfer();
    else endTransfer();
}

void RealTimeClock::beginTransfer() {
    if (transactionLog_.size() < 4096) transactionLog_.push_back(Transaction{});
    expect_ = Expect::Command;
    shift_ = 0;
    bitCount_ = 0;
}

void RealTimeClock::endTransfer() {
    // an aborted transfer discards the partial byte
    expect_ = Expect::Command;
    shift_ = 0;
    bitCount_ = 0;
    holdingLastBit_ = false;
    if (data_) data_->driveTristate(dataDriver_, false, false);
}

void RealTimeClock::onClock(bool level) {
    // follow the clock pin even while disabled
    const bool rising = level && !clockLevel_;
    const bool falling = !level && clockLevel_;
    clockLevel_ = level;
    if (!enabled_) return;
    if (!data_) return;

    // the last bit stays until the next fall
    if (falling && holdingLastBit_) {
        holdingLastBit_ = false;
        data_->driveTristate(dataDriver_, false, false);
    }

    if (expect_ == Expect::ReadData) {
        // a bit takes a whole clock cycle; both edges count
        if (falling) {
            data_->driveTristate(dataDriver_, (outgoing_ & 0x80u) != 0, true);
            outgoing_ = static_cast<uint8_t>(outgoing_ << 1);
            return;
        }
        if (!rising) return;
        if (++bitCount_ == 8) {
            bitCount_ = 0;
            ++bytesTransferred_;
            holdingLastBit_ = true;
            expect_ = Expect::Command;
        }
        return;
    }

    // writes are sampled on the rising edge
    if (!rising) return;
    shift_ = static_cast<uint8_t>((shift_ << 1) | (data_->level() ? 1u : 0u));
    if (++bitCount_ < 8) return;
    bitCount_ = 0;
    ++bytesTransferred_;

    if (!transactionLog_.empty() && transactionLog_.size() < 4096 &&
        transactionLog_.back().sent.size() < 8)
        transactionLog_.back().sent.push_back(shift_);
    if (expect_ == Expect::ExtendedAddress) {
        extendedAddress_ = shift_;
        if (command_ & 0x80u) {
            outgoing_ = extendedRam_[extendedAddressOf(command_, extendedAddress_)];
            if (!transactionLog_.empty()) {
                transactionLog_.back().read = true;
                transactionLog_.back().answered = outgoing_;
            }
            expect_ = Expect::ReadData;
        } else {
            expect_ = Expect::WriteData;
        }
        shift_ = 0;
        return;
    }
    if (expect_ == Expect::Command) {
        command_ = shift_;
        commandComplete();
    } else {
        if (Log::debugEnabled()) {
            char d[64];
            std::snprintf(d, sizeof d, "write cmd $%02X <- $%02X", command_,
                          shift_);
            Log::debug("rtc", d);
        }
        if (extendedCommand_)
            extendedRam_[extendedAddressOf(command_, extendedAddress_)] = shift_;
        else
            writeRegister(shift_);
        expect_ = Expect::Command;
    }
    shift_ = 0;
}

void RealTimeClock::commandComplete() {
    // a two-byte command waits for its address
    if (isExtendedCommand(command_)) {
        extendedCommand_ = true;
        expect_ = Expect::ExtendedAddress;
        return;
    }
    extendedCommand_ = false;

    // bit 7 set: a read
    if (command_ & 0x80u) {
        outgoing_ = readRegister();
        if (!transactionLog_.empty()) {
            transactionLog_.back().read = true;
            transactionLog_.back().answered = outgoing_;
        }
        if (Log::debugEnabled()) {
            char d[64];
            std::snprintf(d, sizeof d, "read cmd $%02X -> $%02X", command_,
                          outgoing_);
            Log::debug("rtc", d);
        }
        expect_ = Expect::ReadData;
    } else {
        expect_ = Expect::WriteData;
    }
}

// --- registers ---

namespace {

// decode a command byte (IM III); "last two bits 01"
constexpr int kSecondsBase = -1;  // -1 .. -4: the four seconds bytes
constexpr int kTestRegister = -10;
constexpr int kWriteProtect = -11;
constexpr int kInvalid = -12;

int decodeAddress(uint8_t command) {
    if ((command & 0x03u) != 0x01u) return kInvalid;
    const uint8_t body = static_cast<uint8_t>(command & 0x7Cu);  // drop z and 01

    // z1aaaa01: ram $00-$0F
    if (command & 0x40u) return (command >> 2) & 0x0Fu;

    // z010aa01: ram $10-$13
    if ((body & 0x70u) == 0x20u) return 0x10 + ((command >> 2) & 0x03u);

    // test and write-protect: 00110001, 00110101
    if (body == 0x30) return kTestRegister;
    if (body == 0x34) return kWriteProtect;

    // seconds registers; bit 4 ignored (rom $40FD46)
    if ((command & 0x60u) == 0x00u)
        return kSecondsBase - static_cast<int>((command >> 2) & 0x03u);
    return kInvalid;
}

}  // namespace

uint8_t RealTimeClock::readRegister() const {
    const int address = decodeAddress(command_);
    if (address <= kSecondsBase && address > kSecondsBase - 4) {
        // seconds register 0 is the lowest byte
        const unsigned index = static_cast<unsigned>(kSecondsBase - address);
        ++secondsReads_[index];
        return static_cast<uint8_t>(seconds_ >> (8 * index));
    }
    if (address >= 0 && address < int(kParameterRamSize))
        return parameterByte(unsigned(address));
    // write-only registers read 0
    return 0;
}

void RealTimeClock::writeRegister(uint8_t value) {
    const int address = decodeAddress(command_);

    // write protect bit 7 blocks other writes
    if (address == kWriteProtect) { writeProtect_ = value; return; }
    if (writeProtected()) return;

    if (address == kTestRegister) { testRegister_ = value; return; }
    if (address <= kSecondsBase && address > kSecondsBase - 4) {
        const unsigned index = static_cast<unsigned>(kSecondsBase - address);
        const uint32_t mask = uint32_t(0xFF) << (8 * index);
        seconds_ = (seconds_ & ~mask) | (uint32_t(value) << (8 * index));
        return;
    }
    if (address >= 0 && address < int(kParameterRamSize))
        setParameterByte(unsigned(address), value);
}

// --- the battery file ---

void RealTimeClock::loadBatteryFile(const uint8_t* file, size_t size) {
    if (size < kParameterRamSize) return;
    const bool whole = size >= kBatteryFileBytes;
    if (whole)
        for (unsigned i = 0; i < kExtendedBytes; ++i)
            extendedRam_[i] = file[kParameterRamSize + i];
    // an old file's classic copy is the one its rom kept when only it is valid
    constexpr uint8_t kValid = 0xA8;
    const bool classicKept =
        !whole || (file[0] == kValid &&
                   file[kParameterRamSize + extendedIndexOfClassic(0)] != kValid);
    if (classicKept)
        for (unsigned i = 0; i < kParameterRamSize; ++i) setParameterByte(i, file[i]);
}

void RealTimeClock::saveBatteryFile(uint8_t* out) const {
    for (unsigned i = 0; i < kParameterRamSize; ++i) out[i] = parameterByte(i);
    for (unsigned i = 0; i < kExtendedBytes; ++i) out[kParameterRamSize + i] = extendedRam_[i];
}

}  // namespace happymac
