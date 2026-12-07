// real_time_clock.hpp - the macintosh real-time clock and pram
// references: Inside Macintosh Vol III "The Real-Time Clock"; Inside Macintosh Vol IV; GMFH

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include <string>

#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the rtc: a serial link on three via port b bits
// 20 bytes of pram, a seconds counter, a 1 Hz line
class RealTimeClock {
public:
    // extended pram: 256 bytes (GMFH), encoding from the ii rom
    // command $38 | (addr >> 5), then (addr & $1F) << 2
    static constexpr unsigned kExtendedBytes = 256;

    static unsigned extendedAddressOf(uint8_t command, uint8_t second) {
        return unsigned((command & 0x07u) << 5) | ((second >> 2) & 0x1Fu);
    }

    // classic pram, $00-$13
    static constexpr unsigned kParameterRamSize = 20;

    // seconds since 1904; fixed, for determinism
    static constexpr uint32_t kDefaultSeconds = 0;

    // a local calendar date as clock seconds
    static uint32_t secondsFromDate(int year, unsigned month, unsigned day,
                                    unsigned hour, unsigned minute,
                                    unsigned second);

    RealTimeClock(std::string name, Machine& machine);

    const std::string& name() const { return name_; }

    // rTCData bit 0, rTCClk bit 1, rTCEnb bit 2 (IM III)
    void attachData(Signal& line);
    void attachClock(Signal& line);
    void attachEnable(Signal& line);
    // the 1 Hz line to via ca2
    void attachOneSecond(Signal& line);

    // count one per second of machine time
    void start();

    void setSeconds(uint32_t seconds) { seconds_ = seconds; }
    uint32_t seconds() const { return seconds_; }
    // every transaction, with the bytes sent and the answer
    struct Transaction {
        std::vector<uint8_t> sent;
        bool read = false;
        uint8_t answered = 0;
    };
    const std::vector<Transaction>& transactionLog() const {
        return transactionLog_;
    }

    // the extended store, battery-backed like the rest
    uint8_t extendedByte(unsigned index) const {
        return extendedRam_[index % kExtendedBytes];
    }
    void setExtendedByte(unsigned index, uint8_t value) {
        extendedRam_[index % kExtendedBytes] = value;
    }

    // the classic 20 bytes are part of the 256 (IM: OS Utilities ch. 7);
    // apple's ReadPram reads 16 at extended $10 and 4 at extended $08
    static unsigned extendedIndexOfClassic(unsigned classic) {
        classic %= kParameterRamSize;
        return classic < 16u ? 0x10u + classic : 0x08u + (classic - 16u);
    }
    uint8_t parameterByte(unsigned classic) const {
        return extendedRam_[extendedIndexOfClassic(classic)];
    }
    void setParameterByte(unsigned classic, uint8_t value) {
        extendedRam_[extendedIndexOfClassic(classic)] = value;
    }

    // the battery file: the classic 20 bytes, then the 256
    static constexpr unsigned kBatteryFileBytes = kParameterRamSize + kExtendedBytes;
    // files kept two copies of the 20; the one marked valid ($A8) wins
    void loadBatteryFile(const uint8_t* file, size_t size);
    void saveBatteryFile(uint8_t* out) const;
    bool writeProtected() const { return (writeProtect_ & 0x80u) != 0; }
    // bytes carried, for tests
    unsigned bytesTransferred() const { return bytesTransferred_; }
    // reads of each seconds register (tally)
    const unsigned* secondsReads() const { return secondsReads_; }

private:
    // what the next eight bits mean
    enum class Expect { Command, ExtendedAddress, WriteData, ReadData };

    void onEnable(bool level);
    void onClock(bool level);
    void beginTransfer();
    void endTransfer();
    void commandComplete();
    // two-byte form: $38-$3F write, $B8-$BF read (ii rom $4080DDE8)
    static bool isExtendedCommand(uint8_t command) {
        return (command & 0x78u) == 0x38u;
    }
    uint8_t readRegister() const;
    void writeRegister(uint8_t value);
    void tickSecond();

    std::string name_;
    Machine& machine_;
    Signal* data_ = nullptr;
    Signal* clock_ = nullptr;
    Signal* enable_ = nullptr;
    Signal* oneSecond_ = nullptr;
    int dataDriver_ = 0;
    int oneSecondDriver_ = 0;

    bool enabled_ = false;
    bool clockLevel_ = false;
    // the last bit is held until the next fall
    bool holdingLastBit_ = false;
    Expect expect_ = Expect::Command;
    uint8_t shift_ = 0;
    unsigned bitCount_ = 0;
    uint8_t command_ = 0;
    uint8_t outgoing_ = 0;
    unsigned bytesTransferred_ = 0;
    mutable unsigned secondsReads_[4] = {0, 0, 0, 0};

    uint32_t seconds_ = kDefaultSeconds;
    std::vector<Transaction> transactionLog_;
    // one store: the classic commands reach 20 of these bytes
    uint8_t extendedRam_[kExtendedBytes] = {};
    // the extended address byte
    uint8_t extendedAddress_ = 0;
    bool extendedCommand_ = false;
    uint8_t writeProtect_ = 0;
    uint8_t testRegister_ = 0;
};

}  // namespace happymac
