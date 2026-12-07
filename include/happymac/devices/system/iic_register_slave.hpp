// iic_register_slave.hpp - an iic slave written a register and a value
// references: Cuda firmware's IIC routines (DFAC II, Valkyrie clock)

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "happymac/core/signal.hpp"

namespace happymac {

// open-drain iic slave as cuda's firmware drives it
// keeps each register's value and every transfer
class IicRegisterSlave {
public:
    // 7-bit address; 0 answers any (instrument)
    IicRegisterSlave(Signal& data, Signal& clock, uint8_t address)
        : data_(data), clock_(clock), address_(address) {
        dataDriver_ = data_.addDriver();
        data_.driveTristate(dataDriver_, true, false);
        data_.observe([this](bool level) { dataChanged(level); });
        clock_.observe([this](bool level) { clockChanged(level); });
    }

    struct Transfer {
        uint8_t address;            ///< the byte after the start, with R/W in bit 0
        std::vector<uint8_t> bytes; ///< what followed, written or read
    };
    const std::vector<Transfer>& transfers() const { return transfers_; }
    // every byte written after the address
    const std::vector<uint8_t>& writes() const { return writes_; }
    // last value of each register (0 until written)
    const std::array<uint8_t, 256>& registers() const { return registers_; }
    using Hook = std::function<void(uint8_t byte, bool isAddress, bool acked)>;
    void onByte(Hook h) { hook_ = std::move(h); }

private:
    enum class State { Idle, Address, Write, Read };

    void dataChanged(bool level) {
        if (ownDrive_) return;
        if (!clock_.level()) return;
        if (!level) {                        // SDA falls while SCL is high: START
            state_ = State::Address;
            bits_ = 0;
            byte_ = 0;
            ackPending_ = false;
            release();
        } else {                             // SDA rises while SCL is high: STOP
            state_ = State::Idle;
            release();
        }
    }

    void clockChanged(bool level) {
        if (state_ == State::Idle) return;
        if (level) {                         // a bit is sampled on the rising edge
            if (ackPending_) return;         // the master is reading our ACK
            if (state_ == State::Read) {
                if (bits_ == 8) {            // the master's acknowledge of our byte
                    masterAcked_ = data_.level() == false;
                }
                return;
            }
            if (bits_ < 8) {
                byte_ = static_cast<uint8_t>((byte_ << 1) | (data_.level() ? 1u : 0u));
                ++bits_;
            }
            return;
        }
        // falling edge: the slave changes its output
        if (state_ == State::Read) {
            if (bits_ == 8) {                // the master has taken the ACK slot
                bits_ = 0;
                if (!masterAcked_) { state_ = State::Idle; release(); return; }
            }
            const uint8_t out = readByte_;
            if (bits_ == 0) {
                readByte_ = 0xFF;
                if (!transfers_.empty()) transfers_.back().bytes.push_back(out);
            }
            const bool bit = ((out >> (7 - bits_)) & 1u) != 0;
            drive(!bit);
            ++bits_;
            return;
        }
        if (ackPending_) {                   // the 9th clock is over: release SDA
            ackPending_ = false;
            release();
            bits_ = 0;
            byte_ = 0;
            if (state_ == State::Read) {     // a read goes on with our first bit
                if (!transfers_.empty()) transfers_.back().bytes.push_back(readByte_);
                drive(((readByte_ >> 7) & 1u) == 0);
                bits_ = 1;
            }
            return;
        }
        if (bits_ == 8) {
            bool ack = true;
            if (state_ == State::Address) {
                const uint8_t addr = static_cast<uint8_t>(byte_ >> 1);
                ack = address_ == 0 || addr == address_;
                if (hook_) hook_(byte_, true, ack);
                if (ack) {
                    transfers_.push_back({byte_, {}});
                    state_ = (byte_ & 1u) ? State::Read : State::Write;
                    if (state_ == State::Read) { readByte_ = 0xFF; masterAcked_ = true; }
                } else {
                    state_ = State::Idle;
                }
            } else {
                writes_.push_back(byte_);
                if (!transfers_.empty()) {
                    auto& bytes = transfers_.back().bytes;
                    bytes.push_back(byte_);
                    if (bytes.size() == 2) registers_[bytes[0]] = byte_;
                }
                if (hook_) hook_(byte_, false, true);
            }
            if (ack) {
                ackPending_ = true;
                drive(true);                 // SDA low for the ACK clock
            }
            bits_ = 8;
        }
    }

    void drive(bool low) {
        ownDrive_ = true;
        data_.driveTristate(dataDriver_, false, low);
        ownDrive_ = false;
    }
    void release() {
        ownDrive_ = true;
        data_.driveTristate(dataDriver_, true, false);
        ownDrive_ = false;
    }

    Signal& data_;
    Signal& clock_;
    int dataDriver_ = 0;
    uint8_t address_;
    State state_ = State::Idle;
    unsigned bits_ = 0;
    uint8_t byte_ = 0;
    uint8_t readByte_ = 0xFF;
    bool ackPending_ = false;
    bool masterAcked_ = true;
    bool ownDrive_ = false;
    std::vector<Transfer> transfers_;
    std::vector<uint8_t> writes_;
    std::array<uint8_t, 256> registers_{};
    Hook hook_;
};

}  // namespace happymac
