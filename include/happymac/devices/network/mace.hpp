// mace.hpp - mace, the am79c940 ethernet controller of the av macs
// references: AMD Am79C940 MACE data sheet 1994; Apple MaceEqu.a, Mace.a, PSCEqu.a

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/devices/network/ethernet_cable.hpp"
#include "happymac/core/log.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// mace as the 840av and 660av wire it, via psc dma 1 and 2
// frames move whole; no collisions, watermarks or bswp
class Mace : public Device, public EthernetPort {
public:
    bool isIo() const override { return true; }
    explicit Mace(std::string name) : name_(std::move(name)) { hardwareReset(); }
    const std::string& name() const override { return name_; }

    // register numbers, pp. 56-73
    enum Reg : unsigned {
        kRcvFifo = 0, kXmtFifo = 1, kXmtFc = 2, kXmtFs = 3, kXmtRc = 4, kRcvFc = 5, kRcvFs = 6,
        kFifoFc = 7, kIr = 8, kImr = 9, kPr = 10, kBiucc = 11, kFifocc = 12, kMaccc = 13,
        kPlscc = 14, kPhycc = 15, kChipIdLow = 16, kChipIdHigh = 17, kIac = 18, kLadrf = 20,
        kPadr = 21, kMpc = 24, kRntpc = 26, kRcvcc = 27, kUtr = 29,
    };
    // registers 16 bytes apart (MaceEqu.a)
    static constexpr unsigned kRegisterShift = 4;
    static constexpr unsigned kRegisterCount = 32;

    /// IR and IMR: "JAB BABL CERR RCVCCO RNTPCO MPCO RCVINT XMTINT".
    enum Interrupt : uint8_t {
        kXmtInt = 0x01, kRcvInt = 0x02, kMpco = 0x04, kRntpco = 0x08, kRcvcco = 0x10,
        kCerr = 0x20, kBabl = 0x40, kJab = 0x80,
    };
    /// XMTFS: "XMTSV UFLO LCOL MORE ONE DEFER LCAR RTRY".
    enum TransmitStatus : uint8_t { kXmtsv = 0x80, kLcar = 0x02 };
    /// XMTFC: "DRTRY RES RES RES DXMTFCS RES RES APAD XMT".
    enum TransmitControl : uint8_t { kApadXmt = 0x01, kDxmtfcs = 0x08 };
    /// RCVFC: "RES RES RES RES LLRCV M/R RES ASTRP RCV".
    static constexpr uint8_t kAstrpRcv = 0x01;
    /// RFS1: "OFLO CLSN FRAM FCS RCVCNT [11:8]".
    static constexpr uint8_t kRfsFcs = 0x10;
    /// PR: "XMTSV TDTREQ RDTREQ RES ...".
    enum Poll : uint8_t { kPollXmtsv = 0x80, kPollTdtreq = 0x40 };
    /// BIUCC: "RES BSWP XMTSP [1-0] RES RES RES SWRST".
    static constexpr uint8_t kSwrst = 0x01;
    /// FIFOCC: "XMTFW[1-0] RCVFW [1-0] XMTFWU RCVFWU XMTBRST RCVBRST" - the
    /// two update bits are "cleared by the MACE device after the new ...
    /// value has been loaded".
    static constexpr uint8_t kFifoUpdates = 0x0C;
    /// MACCC: "PROM DXMT2PD EMBA RES DRCVPA DRCVBC ENXMT ENRCV".
    enum MacConfig : uint8_t {
        kEnRcv = 0x01, kEnXmt = 0x02, kDrcvbc = 0x04, kDrcvpa = 0x08, kProm = 0x80,
    };
    /// IAC: "ADDRCHG RES RES RES RES PHYADDR LOGADDR RES".
    enum AddressConfig : uint8_t { kLogAddr = 0x02, kPhyAddr = 0x04, kAddrChg = 0x80 };
    /// UTR: "RTRE RTRD RPA FCOLL RCVFCSE LOOP [1-0] RES"; LOOP 00 none, 01
    /// external, 10 internal without the MENDEC, 11 internal with it.
    static constexpr unsigned kLoopShift = 1;
    static constexpr uint8_t kRpa = 0x20;
    // "programmed to X940h"; apple's driver supports $0940
    static constexpr uint16_t kChipId = 0x0940;

    // master clock and scheduler for the wire
    void attachClock(Scheduler& scheduler, const MasterClock& clock) {
        scheduler_ = &scheduler;
        clock_ = &clock;
    }
    // INTR changed level
    void onInterruptChange(std::function<void()> f) { interruptChanged_ = std::move(f); }
    // INTR: an IR bit set and unmasked
    bool interruptRequest() const { return (ir_ & ~imr_) != 0; }

    // receive dma: frame and four status bytes; false if missed
    using ReceiveSink = std::function<bool(const std::vector<uint8_t>& frame,
                                           const std::array<uint8_t, 4>& status)>;
    void attachReceive(ReceiveSink sink) { receive_ = std::move(sink); }
    // transmit dma: next byte and its eof
    using TransmitSource = std::function<bool(uint8_t& value, bool& endOfFrame)>;
    void attachTransmit(TransmitSource source) { transmitSource_ = std::move(source); }
    // take a frame if the transmitter is free
    void pullTransmit() {
        while ((maccc_ & kEnXmt) && !transmitting_ && transmitSource_) {
            uint8_t v = 0;
            bool end = false;
            if (!transmitSource_(v, end)) return;
            loading_.push_back(v);
            if (end) {
                // XMTFC is latched at eof
                transmit(xmtfc_);
                return;
            }
        }
    }

    void attachCable(EthernetCable* cable) override {
        cable_ = cable;
        ++listenGeneration_;
        if (cable_) scheduleListen(ethernet::kCablePollSeconds);
    }
    unsigned long long framesSent() const override { return framesSent_; }
    unsigned long long framesReceived() const override { return framesReceived_; }
    std::string summary() const override {
        char line[160];
        std::snprintf(line, sizeof line,
                      "MACE: %llu frame(s) sent, %llu received, %u missed; MACCC $%02X IR $%02X IMR $%02X",
                      framesSent_, framesReceived_, missedTotal_, maccc_, ir_, imr_);
        return line;
    }

    void reset(bool asserted) override {
        if (asserted) hardwareReset();
    }

    void access(BusCycle& c, Address offset) override {
        if (c.kind == AccessKind::InterruptAck) return;
        const unsigned reg = unsigned(offset >> kRegisterShift) & (kRegisterCount - 1u);
        const unsigned lane = c.size > 0 ? c.size - 1u : 0u;
        if (c.kind == AccessKind::Write) {
            write(reg, uint8_t(c.data >> (8u * lane)));
            c.completeWrite();
            return;
        }
        c.completeRead(BusData(read(reg)) << (8u * lane));
    }

private:
    // SWRST defaults; address ram keeps its contents
    void hardwareReset() {
        xmtfc_ = kApadXmt;
        xmtfs_ = 0;
        xmtrc_ = 0;
        rcvfc_ = kAstrpRcv;
        ir_ = 0;
        imr_ = 0;
        biucc_ = 0x20;
        fifocc_ = 0x20;
        maccc_ = 0;
        plscc_ = 0;
        phycc_ = 0;
        iac_ = 0;
        addressPointer_ = 0;
        mpc_ = 0;
        rntpc_ = 0;
        rcvcc_ = 0;
        utr_ = 0;
        receiverEverEnabled_ = false;
        rcvfsIndex_ = 0;
        loading_.clear();
        transmitting_ = false;
        ++transmitGeneration_;
        updateInterrupt();
    }

    uint8_t read(unsigned reg) {
        switch (reg) {
        case kXmtFc: return xmtfc_;
        case kXmtFs: {
            // XMTFS clears on read with XMTSV set
            const uint8_t v = xmtfs_;
            if (v & kXmtsv) { xmtfs_ = 0; xmtrc_ = 0; }
            return v;
        }
        case kXmtRc: return xmtrc_;
        case kRcvFc: return rcvfc_;
        case kRcvFs: {
            // four reads give the last frame's status
            const uint8_t v = lastStatus_[rcvfsIndex_];
            rcvfsIndex_ = (rcvfsIndex_ + 1u) & 3u;
            return v;
        }
        case kFifoFc: return uint8_t(transmitting_ ? 1u : 0u);  // RCVFC 0: frames do not wait
        case kIr: {
            // IR clears on read
            const uint8_t v = ir_;
            ir_ = 0;
            updateInterrupt();
            return v;
        }
        case kImr: return imr_;
        case kPr: {
            uint8_t v = 0;
            if (xmtfs_ & kXmtsv) v |= kPollXmtsv;
            if ((maccc_ & kEnXmt) && !transmitting_) v |= kPollTdtreq;
            return v;
        }
        case kBiucc: return biucc_;
        case kFifocc: return fifocc_;
        case kMaccc: return maccc_;
        case kPlscc: return plscc_;
        case kPhycc: return phycc_;
        case kChipIdLow: return uint8_t(kChipId);
        case kChipIdHigh: return uint8_t(kChipId >> 8);
        case kIac: return iac_;
        case kLadrf: case kPadr: return addressAccess(reg, nullptr);
        case kMpc: { const uint8_t v = mpc_; mpc_ = 0; return v; }       // "reset to zero when read"
        case kRntpc: { const uint8_t v = rntpc_; rntpc_ = 0; return v; }
        case kRcvcc: { const uint8_t v = rcvcc_; rcvcc_ = 0; return v; }
        case kUtr: return utr_;
        default:
            // empty fifos and reserved registers read 0
            return 0;
        }
    }

    void write(unsigned reg, uint8_t v) {
        switch (reg) {
        case kXmtFc: xmtfc_ = uint8_t(v & 0x89u); break;
        case kRcvFc: rcvfc_ = uint8_t(v & 0x0Fu); break;
        case kImr: imr_ = v; updateInterrupt(); break;
        case kBiucc:
            if (v & kSwrst) {
                // SWRST clears itself at once
                hardwareReset();
                break;
            }
            biucc_ = uint8_t(v & 0x70u);
            break;
        case kFifocc: fifocc_ = uint8_t(v & ~kFifoUpdates); break;
        case kMaccc: {
            const bool wasEnabled = maccc_ & kEnXmt;
            maccc_ = uint8_t(v & 0xEFu);
            if (maccc_ & kEnRcv) receiverEverEnabled_ = true;
            if (!wasEnabled && (maccc_ & kEnXmt)) pullTransmit();
            break;
        }
        case kPlscc: plscc_ = uint8_t(v & 0x0Fu); break;
        case kPhycc: phycc_ = v; break;
        case kIac:
            // LOGADDR wins; ADDRCHG clears at once here
            if (v & kAddrChg) maccc_ = uint8_t(maccc_ & ~kEnRcv);
            iac_ = uint8_t(v & (kPhyAddr | kLogAddr));
            if (iac_ & kLogAddr) iac_ = kLogAddr;
            addressPointer_ = 0;
            break;
        case kLadrf: case kPadr: addressAccess(reg, &v); break;
        case kUtr:
            // RTRD locks the test register
            utr_ = uint8_t(v & 0x7Eu);
            break;
        case kXmtFifo:
            // a frame loaded by the cpu, never by apple's driver
            loading_.push_back(v);
            break;
        default:
            break;  // read-only or reserved
        }
    }

    // PADR and LADRF through IAC's auto-incrementing pointer
    uint8_t addressAccess(unsigned reg, const uint8_t* value) {
        const bool logical = reg == kLadrf;
        const uint8_t select = logical ? kLogAddr : kPhyAddr;
        if (!(iac_ & select)) return 0;
        uint8_t* bytes = logical ? ladrf_.data() : padr_.data();
        const unsigned count = logical ? 8u : 6u;
        uint8_t& b = bytes[addressPointer_];
        if (value) b = *value;
        const uint8_t v = b;
        if (++addressPointer_ == count) {
            addressPointer_ = 0;
            iac_ = uint8_t(iac_ & ~select);
        }
        return v;
    }

    void raise(uint8_t bits) {
        ir_ = uint8_t(ir_ | bits);
        updateInterrupt();
    }
    void updateInterrupt() {
        const bool now = interruptRequest();
        if (now != intr_) {
            intr_ = now;
            if (interruptChanged_) interruptChanged_();
        }
    }

    unsigned loop() const { return (utr_ >> kLoopShift) & 3u; }

    // pad to 64 bytes; APAD XMT forces the fcs
    void transmit(uint8_t control) {
        std::vector<uint8_t> frame;
        frame.swap(loading_);
        const bool pad = control & kApadXmt;
        if (pad && frame.size() < ethernet::kMinimumFrame - 4u) frame.resize(ethernet::kMinimumFrame - 4u, 0);
        if (pad || !(control & kDxmtfcs)) {
            const uint32_t crc = ethernet::fcs(frame);
            for (unsigned i = 0; i < 4; ++i) frame.push_back(uint8_t(crc >> (8u * i)));
        }
        transmitting_ = true;
        const uint64_t g = ++transmitGeneration_;
        const bool internal = loop() >= 2u;
        if (!internal && cable_) cable_->send(frame);
        ++framesSent_;
        // internal loopback hears itself; external via the cable
        if (loop() != 0u) sentLoopback_ = frame;
        after(ethernet::wireSeconds(frame.size()), [this, g] { transmissionEnded(g); });
    }

    // no transceiver: LCAR and CERR, except in loopback
    void transmissionEnded(uint64_t generation) {
        if (generation != transmitGeneration_) return;
        transmitting_ = false;
        uint8_t status = kXmtsv;
        uint8_t interrupts = kXmtInt;
        if (!cable_ && loop() < 2u) {
            status = uint8_t(status | kLcar);
            interrupts = uint8_t(interrupts | kCerr);
        }
        xmtfs_ = status;
        xmtrc_ = 0;
        raise(interrupts);
        if (loop() != 0u && !sentLoopback_.empty()) {
            std::vector<uint8_t> frame;
            frame.swap(sentLoopback_);
            if (loop() >= 2u || cable_) arrive(frame);
        }
        pullTransmit();
    }

    // physical, logical (crc hash) and broadcast filter
    bool accepts(const std::vector<uint8_t>& frame) const {
        if (frame.size() < 6) return false;
        if (maccc_ & kProm) return true;
        bool broadcast = true;
        for (unsigned i = 0; i < 6; ++i) broadcast = broadcast && frame[i] == 0xFF;
        if (broadcast) return !(maccc_ & kDrcvbc);
        if (frame[0] & 1u) {
            uint32_t crc = 0xFFFFFFFFu;
            for (unsigned i = 0; i < 6; ++i) {
                crc ^= frame[i];
                for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
            }
            const unsigned bit = crc >> 26;
            return (ladrf_[bit >> 3] >> (bit & 7u)) & 1u;
        }
        if (maccc_ & kDrcvpa) return false;
        for (unsigned i = 0; i < 6; ++i)
            if (frame[i] != padr_[i]) return false;
        return true;
    }

    // strip pad and fcs if ASTRP; runts need RPA
    void arrive(const std::vector<uint8_t>& wire) {
        if (wire.size() < 12u || !accepts(wire)) return;
        if (wire.size() < ethernet::kMinimumFrame && !(utr_ & kRpa)) {
            ++rntpc_;
            if (rntpc_ == 0) raise(kRntpco);
            return;
        }
        if (!(maccc_ & kEnRcv)) {
            missed();
            return;
        }
        std::vector<uint8_t> frame = wire;
        bool fcsError = false;
        if (frame.size() >= 4u) {
            std::vector<uint8_t> body(frame.begin(), frame.end() - 4);
            const uint32_t crc = ethernet::fcs(body);
            for (unsigned i = 0; i < 4; ++i)
                if (frame[body.size() + i] != uint8_t(crc >> (8u * i))) fcsError = true;
            if ((rcvfc_ & kAstrpRcv) && frame.size() >= 14u) {
                const unsigned length = (unsigned(frame[12]) << 8) | frame[13];
                if (length < 46u) frame.resize(14u + length);
            }
        }
        const unsigned count = unsigned(frame.size());
        std::array<uint8_t, 4> status{};
        status[0] = uint8_t(count);
        status[1] = uint8_t(((count >> 8) & 0x0Fu) | (fcsError ? kRfsFcs : 0u));
        status[2] = 0;  // RNTPC since the last good frame
        status[3] = 0;   // RCVCC
        if (!receive_ || !receive_(frame, status)) {
            missed();
            return;
        }
        lastStatus_ = status;
        rcvfsIndex_ = 0;
        ++framesReceived_;
        // RCVINT: the psc has read the frame
        raise(kRcvInt);
    }

    void missed() {
        if (!receiverEverEnabled_) return;
        ++missedTotal_;
        // MPC rolls over into MPCO
        if (++mpc_ == 0) raise(kMpco);
    }

    void after(double seconds, std::function<void()> f) {
        if (!scheduler_ || !clock_) { f(); return; }
        scheduler_->scheduleAfter(Tick(std::llround(seconds * double(clock_->masterRate()))),
                                  std::move(f), "MACE");
    }
    void scheduleListen(double seconds) {
        const uint64_t g = listenGeneration_;
        if (!scheduler_ || !clock_) return;
        scheduler_->scheduleHostPollAfter(
            Tick(std::llround(seconds * double(clock_->masterRate()))),
            [this, g] { listen(g); }, "MACE cable");
    }
    // next frame once the last has gone; not in loopback
    void listen(uint64_t generation) {
        if (generation != listenGeneration_ || !cable_) return;
        if (!cable_->receive(arriving_)) {
            scheduleListen(ethernet::kCablePollSeconds);
            return;
        }
        scheduler_->noteHostInput();
        if (loop() < 2u) arrive(arriving_);
        scheduleListen(ethernet::wireSeconds(arriving_.size()));
    }

    std::string name_;
    Scheduler* scheduler_ = nullptr;
    const MasterClock* clock_ = nullptr;
    std::function<void()> interruptChanged_;
    ReceiveSink receive_;
    TransmitSource transmitSource_;
    EthernetCable* cable_ = nullptr;

    uint8_t xmtfc_ = 0, xmtfs_ = 0, xmtrc_ = 0, rcvfc_ = 0, ir_ = 0, imr_ = 0;
    uint8_t biucc_ = 0, fifocc_ = 0, maccc_ = 0, plscc_ = 0, phycc_ = 0, iac_ = 0, utr_ = 0;
    uint8_t mpc_ = 0, rntpc_ = 0, rcvcc_ = 0;
    unsigned addressPointer_ = 0;
    std::array<uint8_t, 6> padr_{};
    std::array<uint8_t, 8> ladrf_{};
    std::array<uint8_t, 4> lastStatus_{};
    unsigned rcvfsIndex_ = 0;
    bool intr_ = false;
    bool receiverEverEnabled_ = false;
    bool transmitting_ = false;
    std::vector<uint8_t> loading_;
    std::vector<uint8_t> sentLoopback_;
    std::vector<uint8_t> arriving_;
    uint64_t transmitGeneration_ = 0;
    uint64_t listenGeneration_ = 0;
    unsigned long long framesSent_ = 0;
    unsigned long long framesReceived_ = 0;
    unsigned missedTotal_ = 0;
};

}  // namespace happymac
