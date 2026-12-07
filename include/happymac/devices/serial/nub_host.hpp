// nub_host.hpp - a debugger host on an scc channel, for copland's debugger nub
// references: Copland D11E4's nub, as measured; DingusPPC wasm-port's worker.js (grade C)

#pragma once

// the modem port's far end, as power mac debugger on a second mac

#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "happymac/core/scheduler.hpp"
#include "happymac/devices/serial/scc.hpp"

namespace happymac {

class NubHost {
public:
    // --- the wire ---
    static constexpr uint8_t kSync = 0xBD;    ///< two start a packet
    static constexpr uint8_t kEscape = 0x9D;  ///< follows a sync byte inside one
    static constexpr unsigned kHeaderBytes = 6;  // header sum, body sum, length
    static constexpr unsigned kMaxBody = 4096;

    // --- packet types ---
    static constexpr uint16_t kTypeAcknowledge = 2;
    static constexpr uint16_t kTypeNoAcknowledge = 5;
    static constexpr uint16_t kTypeStopped = 1105;
    // an exception stop, with registers and no message (copland d7e1, as measured)
    static constexpr uint16_t kTypeException = 1101;
    static constexpr size_t kStopMessageAt = 22;  ///< the stop's message, in its payload
    static constexpr uint16_t kRequestCurrentProcess = 0x12C;
    static constexpr uint16_t kRequestProcessTasks = 0x064;
    static constexpr uint16_t kRequestResumeTask = 0x069;

    struct Packet {
        uint16_t sequence = 0;
        uint16_t type = 0;
        std::vector<uint8_t> payload;
        bool fromHost = false;
    };

    NubHost(Scc& scc, Scc::Channel channel, Scheduler& scheduler);
    ~NubHost();
    NubHost(const NubHost&) = delete;
    NubHost& operator=(const NubHost&) = delete;

    // --- what the guest says, on the machine's thread ---
    void onText(std::function<void(const std::string&)> f) { textHandler_ = std::move(f); }
    void onStopped(std::function<void()> f) { stoppedHandler_ = std::move(f); }
    void onPacket(std::function<void(const Packet&)> f) { packetHandler_ = std::move(f); }
    // a request that failed, or a resume that ended
    void onNote(std::function<void(const std::string&)> f) { noteHandler_ = std::move(f); }

    // --- commands ---
    // resume the stopped task; false when nothing is stopped or a resume is under way
    bool go();
    bool halted() const { return halted_; }
    unsigned long long packetsReceived() const { return received_; }
    unsigned long long badPackets() const { return bad_; }

private:
    static uint16_t wordSum(const uint8_t* bytes, size_t count);
    void byteSent(uint8_t c);
    void plainByte(uint8_t c);
    void flushPlain();
    void packetEnded();
    void reply(uint16_t sequence, const std::vector<uint8_t>& payload);
    void request(uint16_t type, const std::vector<uint8_t>& payload);
    void frame(const std::vector<uint8_t>& body);
    void pump();
    void say(const std::string& s) { if (textHandler_) textHandler_(s); }
    void note(const std::string& s) { if (noteHandler_) noteHandler_(s); }
    std::vector<std::string> strings(const std::vector<uint8_t>& b) const;

    Scc& scc_;
    Scc::Channel channel_;
    Scheduler& scheduler_;

    // receiving
    bool inPacket_ = false;
    int previous_ = -1;
    std::vector<uint8_t> packetBytes_;
    std::string plain_;
    unsigned long long received_ = 0;
    unsigned long long bad_ = 0;

    // sending, one character time apart
    std::deque<uint8_t> out_;
    bool sending_ = false;
    Scheduler::Handle sendEvent_ = 0;
    uint16_t hostSequence_ = 2;
    uint16_t pendingSequence_ = 0;
    uint16_t pendingType_ = 0;
    bool pending_ = false;

    // the stop
    bool halted_ = false;
    bool resuming_ = false;
    std::vector<uint8_t> process_;
    std::vector<uint8_t> task_;

    std::function<void(const std::string&)> textHandler_;
    std::function<void()> stoppedHandler_;
    std::function<void(const Packet&)> packetHandler_;
    std::function<void(const std::string&)> noteHandler_;
};

}  // namespace happymac
