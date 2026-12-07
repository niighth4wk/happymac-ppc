// scsi_bus.hpp - the scsi bus as wires with two ends
// references: NCR 5380 Design Manual SP-1051; Inside Macintosh: Devices ch. 3; PowerBook 160/180 Developer Note

#pragma once

#include <cstdint>
#include <string>
#include <functional>
#include <vector>

#include "happymac/core/log.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// the scsi cable as wires, not a protocol
// true means asserted, as the ncr manual writes it
class ScsiBus {
public:
    // a device on the bus that is not the initiator
    class Target {
    public:
        virtual ~Target() = default;
        // scsi id, 0-7
        virtual unsigned deviceId() const = 0;
        // the bus changed; the target looks at all of it
        virtual void busChanged(ScsiBus& bus) = 0;
        virtual void reset() = 0;
    };

    void attach(Target* target) { targets_.push_back(target); }
    // off the cable between cycles, driving nothing
    void detach(Target* target) {
        std::erase(targets_, target);
    }
    const std::vector<Target*>& targets() const { return targets_; }

    // --- driven by the initiator ---
    void driveSel(bool on) { initiatorSel_ = on; settle(); }
    void driveBsy(bool on) { initiatorBsy_ = on; settle(); }
    void driveAtn(bool on) { initiatorAtn_ = on; settle(); }
    void driveAck(bool on) { initiatorAck_ = on; settle(); }
    void driveRst(bool on) {
        initiatorRst_ = on;
        if (on) resetEverything();
        settle();
    }
    // initiator data drivers, gated by ASSERT DATA BUS
    void driveData(uint8_t value, bool enabled) {
        initiatorData_ = value;
        initiatorDataEnabled_ = enabled;
        settle();
    }

    // --- driven by the selected target ---
    void targetDriveBsy(bool on) { targetBsy_ = on; localDriven(); }
    void targetDriveReq(bool on) { targetReq_ = on; localDriven(); }
    void targetDrivePhase(bool msg, bool cd, bool io) {
        targetMsg_ = msg;
        targetCd_ = cd;
        targetIo_ = io;
        localDriven();
    }
    void targetDriveData(uint8_t value, bool enabled) {
        targetData_ = value;
        targetDataEnabled_ = enabled;
        localDriven();
    }

    // --- what anyone sampling the cable sees ---
    // open drain lines: asserted if anyone asserts
    bool bsy() const { return initiatorBsy_ || targetBsy_ || (remote_ & kLineBsy); }
    bool sel() const { return initiatorSel_ || (remote_ & kLineSel); }
    bool rst() const { return initiatorRst_ || (remote_ & kLineRst); }
    bool atn() const { return initiatorAtn_ || (remote_ & kLineAtn); }
    bool ack() const { return initiatorAck_ || (remote_ & kLineAck); }
    bool req() const { return targetReq_ || (remote_ & kLineReq); }
    bool msg() const { return targetMsg_ || (remote_ & kLineMsg); }
    bool cd() const { return targetCd_ || (remote_ & kLineCd); }
    bool io() const { return targetIo_ || (remote_ & kLineIo); }

    // data lines: every enabled driver, or'd
    uint8_t data() const {
        uint8_t v = static_cast<uint8_t>(remote_ >> kLineDataShift);
        if (targetDataEnabled_) v |= targetData_;
        if (initiatorDataEnabled_) v |= initiatorData_;
        return v;  // undriven: pulled to zero in this convention
    }

    // --- the other end of a cable ---
    // the lines as one word, for ScsiCable
    static constexpr uint32_t kLineBsy = 1u << 0, kLineSel = 1u << 1, kLineRst = 1u << 2,
                              kLineAtn = 1u << 3, kLineAck = 1u << 4, kLineReq = 1u << 5,
                              kLineMsg = 1u << 6, kLineCd = 1u << 7, kLineIo = 1u << 8;
    static constexpr unsigned kLineDataShift = 16;

    // what this machine asserts on the cable
    uint32_t localLines() const {
        uint32_t v = 0;
        if (initiatorBsy_ || targetBsy_) v |= kLineBsy;
        if (initiatorSel_) v |= kLineSel;
        if (initiatorRst_) v |= kLineRst;
        if (initiatorAtn_) v |= kLineAtn;
        if (initiatorAck_) v |= kLineAck;
        if (targetReq_) v |= kLineReq;
        if (targetMsg_) v |= kLineMsg;
        if (targetCd_) v |= kLineCd;
        if (targetIo_) v |= kLineIo;
        uint8_t d = 0;
        if (targetDataEnabled_) d |= targetData_;
        if (initiatorDataEnabled_) d |= initiatorData_;
        return v | (uint32_t(d) << kLineDataShift);
    }
    uint32_t remoteLines() const { return remote_; }

    // lines from other machines; RST resets local targets
    void setRemote(uint32_t lines) {
        if (lines == remote_) return;
        const bool rstRising = (lines & kLineRst) && !(remote_ & kLineRst) && !initiatorRst_;
        remote_ = lines;
        if (rstRising) resetEverything();
        settle();
    }

    // told when this machine's lines change
    using Publisher = std::function<void(uint32_t)>;
    void onLocalChange(Publisher p) {
        publisher_ = std::move(p);
        published_ = localLines();
        if (publisher_) publisher_(published_);
    }

    // bus free: neither BSY nor SEL
    bool free() const { return !bsy() && !sel(); }

    // the initiator watches the bus too
    using Watcher = std::function<void()>;
    void watch(Watcher w) { watchers_.push_back(std::move(w)); }

    // a target's byte time; zero, drive timing not modelled
    // the gap drivers wait for is the controller's
    // HAPPYMAC_BYTE_NS sets one for an experiment
    static constexpr unsigned kByteTimeNanoseconds = 0;
    static constexpr unsigned kReadGapInBytes = 0;
    static constexpr unsigned kWriteGapInBytes = 0;
    static constexpr unsigned kBlockGapInBytes = 0;
    // bytes at no byte time handshake within one settle, two passes each:
    // a 16-byte fifo filling at once needs 32, so the guard is well above
    static constexpr unsigned kSettlePasses = 1024;

    void useScheduler(Scheduler& scheduler, Tick byteTime) {
        scheduler_ = &scheduler;
        byteTime_ = byteTime;
    }

    // the machine's clock, for a target's own timing in seconds
    void useClock(const MasterClock& clock) { clock_ = &clock; }
    bool timed() const {
        return scheduler_ != nullptr && clock_ != nullptr && clock_->masterRate() != 0;
    }
    double seconds() const {
        return timed() ? double(scheduler_->now()) / double(clock_->masterRate()) : 0.0;
    }
    // at a time in seconds, or now if timeless or past; true if deferred
    bool at(double when, std::function<void()> what) {
        const double delay = when - seconds();
        if (!timed() || delay <= 0.0) {
            what();
            return false;
        }
        const Tick ticks = Tick(delay * double(clock_->masterRate()));
        if (ticks == 0) { what(); return false; }
        scheduler_->scheduleAfter(ticks, std::move(what), "scsi target");
        return true;
    }

    // after `times` byte times, or now; true if deferred
    bool after(unsigned times, std::function<void()> what) {
        if (scheduler_ == nullptr || byteTime_ == 0 || times == 0) {
            what();
            return false;
        }
        scheduler_->scheduleAfter(byteTime_ * times, std::move(what), "scsi byte");
        return true;
    }

    // settle to a fixed point; both ends answer each other
    void settle() {
        if (settling_) { dirty_ = true; return; }
        settling_ = true;
        for (unsigned pass = 0; pass < kSettlePasses; ++pass) {
            dirty_ = false;
            for (Target* t : targets_) t->busChanged(*this);
            for (const Watcher& w : watchers_) w();
            if (!dirty_) break;
            // the bound is a guard: report it if reached
            if (pass + 1 == kSettlePasses)
                Log::info("scsi", "the bus did not settle: an oscillation");
        }
        settling_ = false;
        publishIfChanged();
    }

    void resetEverything() {
        for (Target* t : targets_) t->reset();
        targetBsy_ = targetReq_ = false;
        targetMsg_ = targetCd_ = targetIo_ = false;
        targetDataEnabled_ = false;
        localDriven();
    }

private:
    // outside a settle a target's change goes out now
    void localDriven() {
        if (!settling_) publishIfChanged();
    }
    void publishIfChanged() {
        if (!publisher_) return;
        const uint32_t now = localLines();
        if (now == published_) return;
        published_ = now;
        publisher_(now);
    }

    uint32_t remote_ = 0;
    Publisher publisher_;
    uint32_t published_ = 0;
    bool dirty_ = false;
    std::vector<Watcher> watchers_;
    Scheduler* scheduler_ = nullptr;
    Tick byteTime_ = 0;
    const MasterClock* clock_ = nullptr;

    std::vector<Target*> targets_;
    bool initiatorSel_ = false, initiatorBsy_ = false, initiatorAtn_ = false;
    bool initiatorAck_ = false, initiatorRst_ = false;
    uint8_t initiatorData_ = 0;
    bool initiatorDataEnabled_ = false;
    bool targetBsy_ = false, targetReq_ = false;
    bool targetMsg_ = false, targetCd_ = false, targetIo_ = false;
    uint8_t targetData_ = 0;
    bool targetDataEnabled_ = false;
    bool settling_ = false;
};

}  // namespace happymac
