// adb_wire.hpp - the adb bus as a wire, the device end
// references: GMFH ch. 8 table 8-14

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "happymac/devices/adb/adb.hpp"
#include "happymac/machines/machine.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the portable's power manager drives adb bit by bit
// this decodes the host's commands and answers talk
class AdbWire {
public:
    AdbWire(Machine& machine, Signal& line);

    void addDevice(AdbDevice& device) { devices_.push_back(&device); }

    unsigned long long commands() const { return commands_; }
    unsigned long long talksAnswered() const { return talksAnswered_; }
    uint8_t lastCommand() const { return lastCommand_; }
    // command bytes heard (instrument)
    const unsigned* commandHistogram() const { return histogram_.data(); }

    // instrument: each rising edge's low time and state
    void onEdge(std::function<void(double lowUs, unsigned state)> hook) {
        hook_ = std::move(hook);
    }

private:
    enum class State {
        Idle,          // waiting for an Attention
        CommandBits,   // receiving the 8 command bits
        CommandStop,   // the command's stop bit
        ListenData,    // receiving a Listen's start bit, data and stop bit
        Talking,       // this end is driving the line
    };

    void edge(bool level);
    void fallingEdge(Tick now);
    void risingEdge(Tick now, Tick low);
    void commandComplete();
    void startTalk(AdbDevice& device, std::vector<uint8_t> data);
    void driveNextHalf();
    void finishListen();
    Tick us(unsigned microseconds) const {
        return Tick(double(machine_.clock().masterRate()) * microseconds / 1e6);
    }

    Machine& machine_;
    Signal& line_;
    int driver_ = 0;
    std::vector<AdbDevice*> devices_;

    State state_ = State::Idle;
    bool level_ = true;
    Tick fellAt_ = 0;
    unsigned bits_ = 0;
    uint32_t shift_ = 0;
    uint8_t command_ = 0;
    AdbDevice* listener_ = nullptr;
    std::vector<bool> listenBits_;
    uint64_t listenGeneration_ = 0;

    // What this end is driving: a list of (level, duration us) steps.
    std::vector<std::pair<bool, unsigned>> talk_;
    size_t talkAt_ = 0;
    bool srqDriving_ = false;

    unsigned long long commands_ = 0;
    unsigned long long talksAnswered_ = 0;
    uint8_t lastCommand_ = 0;
    std::array<unsigned, 256> histogram_{};
    std::function<void(double, unsigned)> hook_;
};

}  // namespace happymac
