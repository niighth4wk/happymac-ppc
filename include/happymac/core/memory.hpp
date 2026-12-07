// memory.hpp - ram, rom and the /vpa responder
// references: Guide to the Macintosh Family Hardware ch. 3

#pragma once

#include <cstring>
#include <string>
#include <vector>

#include "happymac/core/device.hpp"

namespace happymac {

// big-endian; byte swapping happens only at a bridge
inline BusData readBigEndian(const uint8_t* p, unsigned size) {
    // the processor's sizes at once, any other byte by byte
    if (size == 4) {
        uint32_t x;
        std::memcpy(&x, p, 4);
        return __builtin_bswap32(x);
    }
    if (size == 2) return BusData((unsigned(p[0]) << 8) | p[1]);
    if (size == 1) return p[0];
    BusData v = 0;
    for (unsigned i = 0; i < size; ++i) v = (v << 8) | p[i];
    return v;
}

inline void writeBigEndian(uint8_t* p, unsigned size, BusData v) {
    if (size == 4) {
        const uint32_t x = __builtin_bswap32(static_cast<uint32_t>(v));
        std::memcpy(p, &x, 4);
        return;
    }
    for (unsigned i = 0; i < size; ++i)
        p[size - 1 - i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
}

// read/write memory; aliasing comes from the decoder
class Ram : public Device {
public:
    Ram(std::string name, size_t bytes)
        : name_(std::move(name)), data_(bytes, 0) { storage_ = Storage::ReadWrite; }

    const std::string& name() const override { return name_; }

    size_t size() const { return data_.size(); }
    uint8_t* data() { return data_.data(); }
    const uint8_t* data() const { return data_.data(); }

    void access(BusCycle& c, Address a) override {
        if (a + c.size > data_.size()) return;  // not ours; leave pending
        if (c.kind == AccessKind::Write) {
            writeBigEndian(&data_[a], c.size, c.data);
            c.completeWrite();
        } else {
            c.completeRead(readBigEndian(&data_[a], c.size));
        }
    }

private:
    std::string name_;
    std::vector<uint8_t> data_;
};

// read-only memory; writes end normally, change nothing
class Rom : public Device {
public:
    Rom(std::string name, std::vector<uint8_t> image)
        : name_(std::move(name)), data_(std::move(image)) { storage_ = Storage::ReadOnly; }

    const std::string& name() const override { return name_; }

    size_t size() const { return data_.size(); }
    const uint8_t* data() const { return data_.data(); }
    // program the part, such as a station address prom
    void program(std::vector<uint8_t> image) { data_ = std::move(image); }

    void access(BusCycle& c, Address a) override {
        if (a + c.size > data_.size()) return;
        if (c.kind == AccessKind::Write) {
            c.completeWrite();  // GMFH ch. 3: such a write "doesn't change anything"
        } else {
            c.completeRead(readBigEndian(&data_[a], c.size));
        }
    }

private:
    std::string name_;
    std::vector<uint8_t> data_;
};

// answers with /VPA; on an acknowledge, an autovector (GMFH ch. 3)
class VpaResponder : public Device {
public:
    explicit VpaResponder(std::string name) : name_(std::move(name)) {}
    const std::string& name() const override { return name_; }

    // the glue answers fc 7 only; data cycles decode by address (MC68000UM 5.1.4)
    bool acknowledgeOnly() const override { return true; }

    void access(BusCycle& c, Address) override {
        if (c.kind != AccessKind::InterruptAck) return;
        // nothing drives the data bus on an autovector
        c.termination = Termination::Vpa;
    }

private:
    std::string name_;
};

}  // namespace happymac
