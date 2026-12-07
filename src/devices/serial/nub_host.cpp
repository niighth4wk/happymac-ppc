// nub_host.cpp - a debugger host on an scc channel, for copland's debugger nub
// references: Copland D11E4's nub, as measured; DingusPPC wasm-port's worker.js (grade C)

#include "happymac/devices/serial/nub_host.hpp"

#include <algorithm>
#include <cstdio>

namespace happymac {

namespace {
constexpr unsigned kShortestText = 4;  // printable runs shorter than this are data
constexpr size_t kLongestLine = 240;

bool printable(uint8_t c) { return c >= 0x20 && c < 0x7F; }
}  // namespace

NubHost::NubHost(Scc& scc, Scc::Channel channel, Scheduler& scheduler)
    : scc_(scc), channel_(channel), scheduler_(scheduler) {
    scc_.onCharacterSent([this](Scc::Channel c, uint8_t value) {
        if (c == channel_) byteSent(value);
    });
}

// unplugged: the port hears nothing more from here
NubHost::~NubHost() {
    scc_.onCharacterSent(nullptr);
    scheduler_.cancel(sendEvent_);
}

// both checksums: big-endian words summed, carries dropped
uint16_t NubHost::wordSum(const uint8_t* bytes, size_t count) {
    uint32_t sum = 0;
    for (size_t i = 0; i + 1 < count; i += 2) sum += (uint32_t(bytes[i]) << 8) | bytes[i + 1];
    return static_cast<uint16_t>(sum);
}

// --- receiving ---

void NubHost::byteSent(uint8_t c) {
    if (!inPacket_) {
        if (c == kSync && previous_ == kSync) {
            flushPlain();
            inPacket_ = true;
            packetBytes_.clear();
            previous_ = -1;
            return;
        }
        previous_ = c;
        if (c != kSync) plainByte(c);
        return;
    }
    if (previous_ == kSync && c == kEscape) { previous_ = -1; return; }
    if (previous_ == kSync && c == kSync) {
        // a new packet before this one ended
        ++bad_;
        packetBytes_.clear();
        previous_ = -1;
        return;
    }
    packetBytes_.push_back(c);
    previous_ = c;
    if (packetBytes_.size() < kHeaderBytes) return;
    const size_t length = (size_t(packetBytes_[4]) << 8) | packetBytes_[5];
    if (length > kMaxBody) {
        ++bad_;
        inPacket_ = false;
        packetBytes_.clear();
        return;
    }
    if (packetBytes_.size() >= kHeaderBytes + length) packetEnded();
}

// text outside packets, a line at a time
void NubHost::plainByte(uint8_t c) {
    if (printable(c)) {
        plain_.push_back(char(c));
        if (plain_.size() >= kLongestLine) flushPlain();
    } else {
        flushPlain();
    }
}

void NubHost::flushPlain() {
    if (!plain_.empty()) say(plain_);
    plain_.clear();
}

void NubHost::packetEnded() {
    std::vector<uint8_t> b;
    b.swap(packetBytes_);
    inPacket_ = false;
    previous_ = -1;
    const uint16_t headerSum = uint16_t((b[0] << 8) | b[1]);
    const uint16_t bodySum = uint16_t((b[2] << 8) | b[3]);
    const size_t length = b.size() - kHeaderBytes;
    if (wordSum(b.data() + 2, 4) != headerSum || wordSum(b.data() + kHeaderBytes, length) != bodySum ||
        length < 4) {
        ++bad_;
        return;
    }
    ++received_;
    Packet p;
    p.sequence = uint16_t((b[6] << 8) | b[7]);
    p.type = uint16_t((b[8] << 8) | b[9]);
    p.payload.assign(b.begin() + 10, b.end());
    if (packetHandler_) packetHandler_(p);

    // a reply to the host's request carries its sequence
    if (pending_ && p.sequence == pendingSequence_) {
        pending_ = false;
        const uint16_t result = p.payload.size() >= 2 ? uint16_t((p.payload[0] << 8) | p.payload[1])
                                                      : 0xFFFF;
        const std::vector<uint8_t> data(p.payload.begin() + std::min<size_t>(2, p.payload.size()),
                                        p.payload.end());
        auto fail = [this](const char* what, uint16_t r) {
            resuming_ = false;
            char line[96];
            std::snprintf(line, sizeof line, "%s failed (result $%04X)", what, unsigned(r));
            note(line);
        };
        switch (pendingType_) {
            case kRequestCurrentProcess:
                if (result != 0 || data.size() < 16) return fail("current process", result);
                process_.assign(data.begin(), data.begin() + 16);
                {
                    std::vector<uint8_t> q = process_;
                    q.insert(q.end(), 4, 0);
                    request(kRequestProcessTasks, q);
                }
                return;
            case kRequestProcessTasks:
                if (result != 0 || data.size() < 8) return fail("the process's tasks", result);
                task_.assign(data.begin() + 4, data.begin() + 8);
                {
                    std::vector<uint8_t> q = task_;
                    q.insert(q.end(), process_.begin(), process_.end());
                    q.insert(q.end(), 2, 0);
                    request(kRequestResumeTask, q);
                }
                return;
            case kRequestResumeTask:
                if (result != 0) return fail("resume", result);
                resuming_ = false;
                halted_ = false;
                note("resumed");
                return;
            default:
                return;
        }
    }

    // a stop's message is a pascal string at 22, lines ending in returns (as measured)
    const size_t at = kStopMessageAt;
    if (p.type == kTypeStopped && p.payload.size() > at && at + 1 + p.payload[at] <= p.payload.size()) {
        std::string line;
        for (size_t i = at + 1; i < at + 1 + p.payload[at]; ++i) {
            const uint8_t c = p.payload[i];
            if (c == '\r' || c == '\n') { if (!line.empty()) say(line); line.clear(); }
            else if (printable(c) || c == '\t') line.push_back(char(c));
        }
        if (!line.empty()) say(line);
    } else if (p.type == kTypeException) {
        note("an exception stopped the machine");
    } else {
        for (const std::string& s : strings(p.payload)) say(s);
    }
    // the nub's own packets have odd sequences; each is acknowledged
    if ((p.sequence & 1u) && p.type != kTypeAcknowledge && p.type != kTypeNoAcknowledge)
        reply(p.sequence, {0, 0});
    if (p.type == kTypeStopped || p.type == kTypeException) {
        halted_ = true;
        resuming_ = false;
        if (stoppedHandler_) stoppedHandler_();
    }
}

// printable runs in a payload, for the console
std::vector<std::string> NubHost::strings(const std::vector<uint8_t>& b) const {
    std::vector<std::string> out;
    std::string run;
    auto end = [&] {
        if (run.size() >= kShortestText) out.push_back(run);
        run.clear();
    };
    for (uint8_t c : b) {
        if (printable(c)) run.push_back(char(c));
        else if (c == '\r' || c == '\n') end();
        else end();
    }
    end();
    return out;
}

// --- sending ---

bool NubHost::go() {
    if (!halted_ || resuming_) return false;
    resuming_ = true;
    request(kRequestCurrentProcess, {});
    return true;
}

// an acknowledgement: the packet's own sequence, type 2
void NubHost::reply(uint16_t sequence, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> body = {uint8_t(sequence >> 8), uint8_t(sequence), 0, kTypeAcknowledge};
    body.insert(body.end(), payload.begin(), payload.end());
    frame(body);
}

// the host's requests have even sequences
void NubHost::request(uint16_t type, const std::vector<uint8_t>& payload) {
    const uint16_t sequence = hostSequence_;
    hostSequence_ = uint16_t(hostSequence_ + 2);
    pending_ = true;
    pendingSequence_ = sequence;
    pendingType_ = type;
    std::vector<uint8_t> body = {uint8_t(sequence >> 8), uint8_t(sequence), uint8_t(type >> 8),
                                 uint8_t(type)};
    body.insert(body.end(), payload.begin(), payload.end());
    frame(body);
}

void NubHost::frame(const std::vector<uint8_t>& given) {
    std::vector<uint8_t> body = given;
    if (body.size() & 1u) body.push_back(0);
    const uint16_t bodySum = wordSum(body.data(), body.size());
    const uint8_t tail[4] = {uint8_t(bodySum >> 8), uint8_t(bodySum), uint8_t(body.size() >> 8),
                             uint8_t(body.size())};
    const uint16_t headerSum = wordSum(tail, 4);
    std::vector<uint8_t> packet = {uint8_t(headerSum >> 8), uint8_t(headerSum)};
    packet.insert(packet.end(), tail, tail + 4);
    packet.insert(packet.end(), body.begin(), body.end());
    out_.push_back(kSync);
    out_.push_back(kSync);
    for (uint8_t x : packet) {
        out_.push_back(x);
        if (x == kSync) out_.push_back(kEscape);
    }
    pump();
}

// one character at a time, at the guest's own rate
void NubHost::pump() {
    if (sending_ || out_.empty()) return;
    const Tick character = scc_.characterTicks(channel_);
    if (character == 0) {
        out_.clear();
        note("the port has no clock and the reply was lost");
        return;
    }
    sending_ = true;
    sendEvent_ = scheduler_.scheduleAfter(character, [this] {
        sending_ = false;
        sendEvent_ = 0;
        if (out_.empty()) return;
        const uint8_t c = out_.front();
        out_.pop_front();
        scc_.characterArrived(channel_, c);
        pump();
    }, "debugger host");
}

}  // namespace happymac
