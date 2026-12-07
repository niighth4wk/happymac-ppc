// ethernet_cable.hpp - the ethernet wire and the loopback cable
// references: IEEE 802.3; DP83932B data sheet section 2.1

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace happymac {

// 10 Mbit/s; 8 preamble bytes, 96-bit gap
namespace ethernet {
constexpr double kBitSeconds = 1.0 / 10'000'000.0;
constexpr unsigned kPreambleBytes = 8;
constexpr unsigned kInterframeBits = 96;
// frames under 64 bytes are runts
constexpr size_t kMinimumFrame = 64;
// wire time of a frame with its fcs
constexpr double wireSeconds(size_t bytes) {
    return double((kPreambleBytes + bytes) * 8u + kInterframeBits) * kBitSeconds;
}
// idle poll: one shortest frame's time
constexpr double kCablePollSeconds = wireSeconds(kMinimumFrame);
// fcs: crc-32, least significant byte first
inline uint32_t fcs(const std::vector<uint8_t>& data) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint8_t b : data) {
        crc ^= b;
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
}  // namespace ethernet

// an ethernet segment: every station hears every frame
class EthernetCable {
public:
    virtual ~EthernetCable() = default;
    // send to every other station
    virtual void send(const std::vector<uint8_t>& frame) = 0;
    // the next frame from another station
    virtual bool receive(std::vector<uint8_t>& frame) = 0;
    // frames sent and taken by this end
    unsigned long long sent() const { return sent_; }
    unsigned long long received() const { return received_; }

protected:
    unsigned long long sent_ = 0;
    unsigned long long received_ = 0;
};

// a controller with a transceiver, as the machine sees it
class EthernetPort {
public:
    virtual ~EthernetPort() = default;
    // the cable (null: nothing else on it)
    virtual void attachCable(EthernetCable* cable) = 0;
    virtual unsigned long long framesSent() const = 0;
    virtual unsigned long long framesReceived() const = 0;
    // one report line: chip, counts, registers
    virtual std::string summary() const = 0;
};

// a cable between emulated machines, over loopback udp
// emulator plumbing; no collisions or deferral
class LoopbackCable final : public EthernetCable {
public:
    static constexpr unsigned kLoopbackCables = 8;
    static constexpr unsigned kLoopbackStations = 16;    ///< machines per cable
    // first port; 47000-47127 is unassigned
    static constexpr uint16_t kFirstPort = 47000;

    // join cable n (1-based); null with a reason
    static std::unique_ptr<LoopbackCable> join(unsigned number, std::string& error);
    ~LoopbackCable() override;

    void send(const std::vector<uint8_t>& frame) override;
    bool receive(std::vector<uint8_t>& frame) override;

    unsigned number() const { return number_; }
    unsigned station() const { return station_; }   ///< 0-based, the port's place

private:
    LoopbackCable(unsigned number, unsigned station, uintptr_t socket)
        : number_(number), station_(station), socket_(socket) {}
    uint16_t port(unsigned station) const {
        return uint16_t(kFirstPort + (number_ - 1) * kLoopbackStations + station);
    }
    unsigned number_;
    unsigned station_;
    uintptr_t socket_;
};

}  // namespace happymac
