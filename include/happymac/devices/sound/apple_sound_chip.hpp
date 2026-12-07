// apple_sound_chip.hpp - the apple sound chip and its derivatives
// references: GMFH ch. 13; Macintosh II, IIsi, LC and Quadra 700 ROMs; .AppleSoundInput driver

#pragma once

#include <array>
#include <deque>
#include <functional>
#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/core/signal.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// the apple sound chip at $50014000
// GMFH gives modes; registers derived from apple's code
// 2 KB ram: four 512-byte wave tables or two FIFOs
// $801 mode: 0 stop, 1 FIFO, 2 four-voice
// $806 volume in bits 5-7; $810 four voices
// voice: 8.16 phase and increment (chime = C3, G3)
class AppleSoundChip : public Device {
public:
    bool isIo() const override { return true; }  // Device::isIo
    // 2 KB ram; the rom touches all of $000-$7FF
    static constexpr size_t kSoundRamBytes = 2048;
    // the register file starts here
    static constexpr size_t kRegisterBase = 0x800;
    // the window, GMFH figure 3-7
    static constexpr size_t kWindowBytes = 0x2000;

    // registers, at the offsets the rom uses
    static constexpr size_t kVersion = 0x800;
    static constexpr size_t kMode = 0x801;
    static constexpr size_t kVolume = 0x806;
    // per voice: phase, then increment
    static constexpr size_t kVoiceBase = 0x810;
    static constexpr size_t kVoiceStride = 8;
    static constexpr unsigned kVoices = 4;
    // four 512-byte wave tables
    static constexpr size_t kVoiceBufferBytes = 512;
    // the rom's chime and beep
    static constexpr uint8_t kModeFourVoice = 2;
    // the sound manager's sampled sound (measured)
    static constexpr uint8_t kModeFifo = 1;

    // one FIFO per kilobyte; any address within it
    static constexpr size_t kFifoBytes = 1024;
    // $804 bits 3-2 read 10: stop filling
    static constexpr size_t kFifoStatus = 0x804;
    static constexpr uint8_t kFifoFull = 0x08;
    static constexpr uint8_t kFifoStatusMask = 0x0Cu;

    // version 0: $804 holds events a read clears
    // bit 0 record half full; bit 2 output half empty
    // bit 3 output filling; set each sample while true
    // /ASCIRQ while bit 0 or 2 is waiting
    static constexpr uint8_t kEventRecordHalfFull = 0x01;
    // the first FIFO playing, as a/ux's fill loop reads it:
    // bit 1 its pointers meet (full or drained), bit 0 at most half
    static constexpr uint8_t kEventFirstHalfEmpty = 0x01;
    static constexpr uint8_t kEventFirstPointersEqual = 0x02;
    static constexpr uint8_t kEventSecondHalfEmpty = 0x04;
    static constexpr uint8_t kEventSecondFull = 0x08;
    static constexpr uint8_t kEventRequests = kEventRecordHalfFull | kEventSecondHalfEmpty;

    // $Bx part: $F09/$F29 mask each FIFO's request
    static constexpr size_t kFirstFifoMask = 0xF09;
    static constexpr size_t kSecondFifoMask = 0xF29;

    // $Bx part: mode 2 is cd-rom xa adpcm
    // 15-byte packets: filter/shift, 28 codes low nibble first
    // $F10-$F16 hold the filters, in 64ths
    static constexpr size_t kFirstFifoControl = 0xF08;
    static constexpr size_t kSecondFifoControl = 0xF28;
    static constexpr size_t kFirstFifoFilters = 0xF10;
    static constexpr size_t kSecondFifoFilters = 0xF30;
    static constexpr uint8_t kModeAdpcm = 2;
    static constexpr size_t kAdpcmPacketBytes = 15;
    // $Bx part: volume per FIFO per side; $FF full
    static constexpr size_t kFirstFifoLeftVolume = 0xF06;
    static constexpr size_t kSecondFifoLeftVolume = 0xF26;

    // what the rom writes: 6-bit wave tables, zero $20
    // the chip sums the four voices' bytes unmasked
    static constexpr unsigned kSampleMask = 0x3Fu;
    static constexpr unsigned kSampleZero = 0x20u;

    // 22.255 kHz; $807's rate select is not known
    static constexpr unsigned kSampleRate = 22255;

    // $80A record control: bit 0 records, bit 1 half rate
    // samples are read from the first kilobyte
    static constexpr size_t kRecordControl = 0x80A;
    static constexpr uint8_t kRecordEnable = 0x01;
    static constexpr uint8_t kRecordHalfRate = 0x02;
    static constexpr uint8_t kRecordHalfFull = 0x01;
    // the converter with nothing plugged in
    static constexpr uint8_t kInputSilence = 0x80;

    explicit AppleSoundChip(std::string name) : name_(std::move(name)) {}

    // a part built from the asc: v8, eagle, batman, spice
    struct Variant {
        // $800: top nibble family, bottom revision
        uint8_t version = 0;
        bool waveTables = true;
        // $Ex: bit 1 pointers equal, bit 0 at most half full
        bool fifoLevelBits = false;
        // bits 2-3 likewise for the second FIFO ($B0)
        bool secondFifoLevelBits = false;
        // a recording side (the iisi's)
        bool soundInput = false;
        // version not 0: rate bit set means 22 kHz
        bool recordRateBitInverted = false;
        // both channels to the speaker (the se/30)
        bool speakerMixesChannels = false;
        // no mode register: FIFOs always play (spice)
        bool alwaysStreams = false;
    };
    void setVariant(const Variant& v) { variant_ = v; }

    const std::string& name() const override { return name_; }

    using Device::reset;  // the base reset(bool) stays visible
    void reset() {
        storage_.fill(0); recorded_.clear(); events_ = 0;
        decoder_[0] = {}; decoder_[1] = {};
    }
    bool outputPowered() const { return outputPowered_; }

    // no clock: answers the bus, never plays
    void attachClock(Scheduler& scheduler, Tick tickRate) {
        scheduler_ = &scheduler;
        period_ = tickRate / kSampleRate;
        if (period_ == 0) period_ = 1;
        schedule();
    }

    // /ASCIRQ to via2 cb1 (GMFH table 4-20)
    void attachInterrupt(Signal& line) {
        irq_ = &line;
        irqDriver_ = line.addDriver();
        // released, and said so: a new driver starts low
        irqAsserted_ = false;
        line.drive(irqDriver_, true);
        updateIrq();
    }

    // once per sample period, the speaker level
    using SpeakerHook = std::function<void(uint8_t level)>;
    void onSpeaker(SpeakerHook hook) { speakerHook_ = std::move(hook); }
    // the output stage's power (powerbook 140)
    void setOutputPowered(bool on) {
        catchUp();
        outputPowered_ = on;
        if (quiet_) wake();
    }
    // whether the output reaches the speaker: an elsie board's dfac
    // passes it only as its auxiliary input
    void setOutputRouted(bool on) {
        catchUp();
        outputRouted_ = on;
        if (quiet_) wake();
    }
    bool outputRouted() const { return outputRouted_; }

    // the jack's input; none when nothing is plugged in
    using InputSource = std::function<uint8_t()>;
    void setInputSource(InputSource source) { input_ = std::move(source); }
    // whether a board's input selector passes the microphone now
    using MicrophoneGate = std::function<bool()>;
    void setMicrophoneGate(MicrophoneGate gate) { microphoneGate_ = std::move(gate); }
    bool microphoneRouted() const { return !microphoneGate_ || microphoneGate_(); }
    bool recording() const {
        return variant_.soundInput && (storage_[kRecordControl] & kRecordEnable);
    }
    size_t recorded() const { return recorded_.size(); }
    bool hasSoundInput() const { return variant_.soundInput; }

    // sample periods so far, the silent ones not yet given out too
    unsigned long long sampleCount() const { return samples_ + silentDue(); }

    // --- silence given out late ---
    // stopped and steady, every sample is the same level: no event is run
    // for each, and they are given out at the next access or catchUp. off
    // for a listener that reads the time of each (a cd bay's mixer)
    void setLateSilence(bool on) {
        catchUp();
        lateSilence_ = on;
        if (!on) wake();
    }
    // give out the silent samples due by now
    void catchUp() {
        if (!quiet_) return;
        for (unsigned long long n = silentDue(); n != 0; --n) {
            produce();
            nextDue_ += period_;
        }
    }
    // running its wave tables
    bool playing() const { return storage_[kMode] == kModeFourVoice; }
    // streaming; an always-streaming part stops to record
    bool streaming() const {
        if (variant_.alwaysStreams) return !recording();
        return storage_[kMode] == kModeFifo;
    }
    size_t queued() const { return left_.size(); }
    unsigned long long fifoWrites() const { return fifoWrites_; }
    unsigned long long irqAssertions() const { return irqAssertions_; }
    unsigned long long statusReads() const { return statusReads_; }
    // the three-bit amplitude, bits 5-7
    unsigned volume() const { return (storage_[kVolume] >> 5) & 7u; }

    // accesses answered, for bring-up
    unsigned long long accesses() const { return accesses_; }

    void access(BusCycle& c, Address offset) override {
        catchUp();
        handle(c, offset);
        // an access may start it: back to a sample each period
        if (quiet_ && !silent()) wake();
    }

private:
    void handle(BusCycle& c, Address offset) {
        ++accesses_;
        const size_t base = static_cast<size_t>(offset) % kWindowBytes;

        // recording: first-kilobyte reads take from the record FIFO
        if (recording() && base < kFifoBytes && c.kind == AccessKind::Read) {
            BusData value = 0;
            for (unsigned i = 0; i < c.size; ++i) {
                if (!recorded_.empty()) {
                    lastRecorded_ = recorded_.front();
                    recorded_.pop_front();
                }
                value = (value << 8) | lastRecorded_;
            }
            c.completeRead(value);
            updateIrq();
            c.termination = Termination::Dtack;
            return;
        }
        if (variant_.soundInput && base == kRecordControl &&
            c.kind == AccessKind::Write) {
            storage_[kRecordControl] = uint8_t(c.data);
            if (!recording()) { recorded_.clear(); halfRatePhase_ = false; }
            updateIrq();
            c.termination = Termination::Dtack;
            return;
        }

        // FIFO mode: the bottom is two queues
        if (streaming() && base < 2u * kFifoBytes &&
            c.kind == AccessKind::Write) {
            auto& queue = base < kFifoBytes ? left_ : right_;
            const bool wasFull = queue.size() >= kFifoBytes;
            for (unsigned i = 0; i < c.size; ++i) {
                const unsigned shift = (c.size - 1 - i) * 8;
                if (queue.size() < kFifoBytes)
                    queue.push_back(uint8_t((c.data >> shift) & 0xFFu));
            }
            if (latchedStatus() && &queue == &right_ && !wasFull &&
                right_.size() >= kFifoBytes)
                events_ |= kEventSecondFull;
            if (latchedStatus() && &queue == &left_ && !wasFull &&
                left_.size() >= kFifoBytes)
                events_ |= kEventFirstPointersEqual;
            ++fifoWrites_;
            updateIrq();
            c.termination = Termination::Dtack;
            return;
        }
        if (base == kVersion && c.kind == AccessKind::Read && variant_.version != 0) {
            c.completeRead(variant_.version);
            c.termination = Termination::Dtack;
            return;
        }
        if (base == kFifoStatus && c.kind == AccessKind::Read) {
            ++statusReads_;
            c.completeRead(static_cast<BusData>(fifoStatus()));
            if (latchedStatus()) { events_ = 0; updateIrq(); }
            c.termination = Termination::Dtack;
            return;
        }
        if (c.kind == AccessKind::Read) {
            BusData value = 0;
            for (unsigned i = 0; i < c.size; ++i)
                value = (value << 8) |
                        storage_[(base + i) % kWindowBytes];
            c.completeRead(value);
        } else if (c.kind == AccessKind::Write) {
            for (unsigned i = 0; i < c.size; ++i) {
                const unsigned shift = (c.size - 1 - i) * 8;
                storage_[(base + i) % kWindowBytes] =
                    static_cast<uint8_t>((c.data >> shift) & 0xFFu);
            }
            // a new FIFO mode resets its decoder
            if (base == kFirstFifoControl) decoder_[0] = {};
            if (base == kSecondFifoControl) decoder_[1] = {};
            // mode and masks decide the request
            updateIrq();
        }
        // glue's /DSACK0; its wait states not applied
        c.termination = Termination::Dtack;
    }

private:
    void schedule() {
        if (scheduler_ == nullptr) return;
        nextDue_ = scheduler_->now() + period_;
        next_ = scheduler_->schedule(nextDue_, [this] { sample(); }, "asc");
    }

    // every sample the same: no fifo, no recording, no wave tables
    // or FIFOs with nothing queued, which hold their last level
    bool silent() const {
        if (recording()) return false;
        if (streaming())
            return left_.empty() && right_.empty() && decoder_[0].out.empty() &&
                   decoder_[1].out.empty();
        return !(playing() && variant_.waveTables);
    }
    // silent samples due by now and not yet given out
    unsigned long long silentDue() const {
        if (!quiet_ || scheduler_ == nullptr || scheduler_->now() < nextDue_) return 0;
        return (scheduler_->now() - nextDue_) / period_ + 1u;
    }
    // a sample each period again, from the next one due
    void wake() {
        quiet_ = false;
        if (scheduler_ != nullptr)
            next_ = scheduler_->schedule(nextDue_, [this] { sample(); }, "asc");
    }

    // ask for more when a queue is half empty
    void updateIrq() {
        if (irq_ == nullptr) return;
        const bool wants = latchedStatus()
            ? (events_ & kEventRequests) != 0
            : variant_.secondFifoLevelBits
            ? (streaming() && right_.size() <= kFifoBytes / 2u &&
               storage_[kSecondFifoMask] == 0) ||
              (recording() && recorded_.size() >= kFifoBytes / 2u &&
               storage_[kFirstFifoMask] == 0)
            : (streaming() && left_.size() <= kFifoBytes / 2u) ||
              (recording() && recorded_.size() >= kFifoBytes / 2u);
        if (wants != irqAsserted_) {
            irqAsserted_ = wants;
            if (wants) ++irqAssertions_;
            // active low: pulled down to ask
            irq_->drive(irqDriver_, !wants);
        }
    }

    // version 0: $804 cleared by a read
    bool latchedStatus() const { return variant_.version == 0; }

    uint8_t fifoStatus() const {
        if (latchedStatus()) return events_;
        const size_t deepest = left_.size() > right_.size() ? left_.size()
                                                            : right_.size();
        uint8_t status = deepest >= kFifoBytes ? kFifoFull : 0u;
        if (recording() && recorded_.size() >= kFifoBytes / 2u)
            status |= kRecordHalfFull;
        if (variant_.fifoLevelBits) {
            if (left_.size() <= kFifoBytes / 2u) status |= 0x01u;
            if (left_.empty() || left_.size() >= kFifoBytes) status |= 0x02u;
        }
        if (variant_.secondFifoLevelBits) {
            status = uint8_t(status & ~0x0Cu);
            if (right_.size() <= kFifoBytes / 2u) status |= 0x04u;
            if (right_.empty() || right_.size() >= kFifoBytes) status |= 0x08u;
        }
        return status;
    }

    // $Bx FIFO mode: 2 is adpcm
    bool adpcm(unsigned fifo) const {
        return enhanced() &&
               (storage_[fifo ? kSecondFifoControl : kFirstFifoControl] & 3u) == kModeAdpcm;
    }
    bool enhanced() const { return (variant_.version & 0xF0u) == 0xB0u; }

    // one adpcm packet into its decoder
    void decodePacket(unsigned fifo, std::deque<uint8_t>& queue) {
        Decoder& d = decoder_[fifo];
        const uint8_t header = queue.front();
        queue.pop_front();
        const unsigned filter = (header >> 4) & 3u, shift = header & 15u;
        const size_t at = (fifo ? kSecondFifoFilters : kFirstFifoFilters) + 2u * filter;
        const int k1 = int(int8_t(storage_[at])), k0 = int(int8_t(storage_[at + 1]));
        for (size_t i = 1; i < kAdpcmPacketBytes; ++i) {
            const uint8_t byte = queue.front();
            queue.pop_front();
            for (unsigned code : {unsigned(byte & 15u), unsigned(byte >> 4)}) {
                const int residual = int(int16_t(uint16_t(code << 12))) >> shift;
                int sample = residual + ((d.s1 * k0 + d.s2 * k1 + 32) >> 6);
                sample = sample < -32768 ? -32768 : (sample > 32767 ? 32767 : sample);
                d.s2 = d.s1;
                d.s1 = sample;
                d.out.push_back(int16_t(sample));
            }
        }
    }

    // next level: a byte or a decoded sample; empty holds
    bool nextLevel(unsigned fifo, std::deque<uint8_t>& queue, uint8_t& level) {
        if (adpcm(fifo)) {
            Decoder& d = decoder_[fifo];
            bool took = false;
            if (d.out.empty() && queue.size() >= kAdpcmPacketBytes) {
                decodePacket(fifo, queue);
                took = true;
            }
            if (!d.out.empty()) {
                level = uint8_t((d.out.front() >> 8) + int(kRest));
                d.out.pop_front();
            }
            return took;
        }
        if (queue.empty()) return false;
        level = queue.front();
        queue.pop_front();
        return true;
    }

    void sampleFifo() {
        if (nextLevel(0, left_, fifoLevel_) && latchedStatus()) {
            if (left_.size() == kFifoBytes / 2u) events_ |= kEventFirstHalfEmpty;
            if (left_.empty()) events_ |= kEventFirstHalfEmpty | kEventFirstPointersEqual;
        }
        if (nextLevel(1, right_, rightLevel_) && latchedStatus() &&
            (right_.size() == kFifoBytes / 2u || right_.empty()))
            events_ |= kEventSecondHalfEmpty;
        updateIrq();
        // FIFOs carry 8-bit offset binary on every part
        if (enhanced()) {
            // $Bx volumes, each FIFO into the left
            const int left =
                ((int(fifoLevel_) - int(kRest)) * storage_[kFirstFifoLeftVolume] +
                 (int(rightLevel_) - int(kRest)) * storage_[kSecondFifoLeftVolume]) / 256;
            const int mixed = int(kRest) + left;
            driveSpeaker(uint8_t(mixed < 0 ? 0 : (mixed > 255 ? 255 : mixed)), true);
            return;
        }
        const int mixed = variant_.speakerMixesChannels
            ? (int(fifoLevel_) + int(rightLevel_)) / 2
            : int(fifoLevel_);
        driveSpeaker(uint8_t(mixed < 0 ? 0 : (mixed > 255 ? 255 : mixed)));
    }

    // one record sample each period, or each other
    void sampleInput() {
        if (!recording()) return;
        const bool halfRate = ((storage_[kRecordControl] & kRecordHalfRate) != 0) !=
                              variant_.recordRateBitInverted;
        if (halfRate) {
            halfRatePhase_ = !halfRatePhase_;
            if (!halfRatePhase_) return;
        }
        const uint8_t level = input_ ? input_() : kInputSilence;
        if (recorded_.size() < kFifoBytes) {
            recorded_.push_back(level);
            if (latchedStatus() && recorded_.size() == kFifoBytes / 2u)
                events_ |= kEventRecordHalfFull;
        }
        updateIrq();
    }

    void sample() {
        schedule();
        const int bias = bias_;
        produce();
        // settled: the samples to come are this one again
        if (lateSilence_ && silent() && bias_ == bias) {
            quiet_ = true;
            scheduler_->cancel(next_);
        }
    }

    // one sample period's work
    void produce() {
        ++samples_;
        sampleInput();
        if (streaming()) { sampleFifo(); return; }
        if (!playing() || !variant_.waveTables) { driveSpeaker(kRest); return; }

        int sum = 0;
        for (unsigned v = 0; v < kVoices; ++v) {
            const size_t at = kVoiceBase + v * kVoiceStride;
            const uint32_t increment = readLong(at + 4) & 0xFFFFFFu;
            uint32_t phase = readLong(at);
            // 16 fractional bits; the phase wraps at 512
            const size_t index = (phase >> 16) & (kVoiceBufferBytes - 1);
            const unsigned raw = storage_[v * kVoiceBufferBytes + index];
            sum += int(raw);
            phase += increment;
            writeLong(at, phase);
        }

        // the four voices' bytes summed; clipped at 255
        const int mixed = sum;
        driveSpeaker(uint8_t(mixed < 0 ? 0 : (mixed > 255 ? 255 : mixed)));
    }

    // attenuate, then block dc as a speaker would
    // the rom's rounding sinks the waveform; the coupling hides it
    void driveSpeaker(uint8_t level, bool attenuated = false) {
        if (!speakerHook_) return;
        if (!outputPowered_ || !outputRouted_) level = kRest;
        // one-pole high pass near 20 Hz
        bias_ += (int(level) * 256 - bias_) / kBiasTime;
        const int coupled = int(kRest) + int(level) - bias_ / 256;
        const int clamped = coupled < 0 ? 0 : (coupled > 255 ? 255 : coupled);
        const int swing = attenuated
            ? clamped - int(kRest)
            : (clamped - int(kRest)) * int(volume() + 1u) / 8;
        speakerHook_(uint8_t(int(kRest) + swing));
    }

    // 177 samples at 22.255 kHz: about 20 Hz
    static constexpr int kBiasTime = 177;

    uint32_t readLong(size_t at) const {
        return (uint32_t(storage_[at]) << 24) |
               (uint32_t(storage_[at + 1]) << 16) |
               (uint32_t(storage_[at + 2]) << 8) | storage_[at + 3];
    }
    void writeLong(size_t at, uint32_t v) {
        storage_[at] = uint8_t(v >> 24);
        storage_[at + 1] = uint8_t(v >> 16);
        storage_[at + 2] = uint8_t(v >> 8);
        storage_[at + 3] = uint8_t(v);
    }

    // silence: mid-scale
    static constexpr uint8_t kRest = 128;

    // starts at rest, so no first step
    int bias_ = int(kRest) * 256;
    unsigned long long fifoWrites_ = 0, statusReads_ = 0;
    // version 0's $804 events
    uint8_t events_ = 0;
    // the $Bx part's two adpcm decoders
    struct Decoder {
        int s1 = 0, s2 = 0;
        std::deque<int16_t> out;
    };
    Decoder decoder_[2];
    std::deque<uint8_t> left_, right_;
    std::deque<uint8_t> recorded_;
    uint8_t lastRecorded_ = kInputSilence;
    bool halfRatePhase_ = false;
    InputSource input_;
    MicrophoneGate microphoneGate_;
    uint8_t fifoLevel_ = kRest;
    uint8_t rightLevel_ = kRest;
    Variant variant_;

    Signal* irq_ = nullptr;
    unsigned irqDriver_ = 0;
    bool irqAsserted_ = false;
    unsigned long long irqAssertions_ = 0;

    Scheduler* scheduler_ = nullptr;
    Tick period_ = 0;
    // the next sample's event and time; quiet: no event, samples given late
    Scheduler::Handle next_ = 0;
    Tick nextDue_ = 0;
    bool quiet_ = false;
    bool lateSilence_ = true;
    SpeakerHook speakerHook_;
    bool outputPowered_ = true;
    bool outputRouted_ = true;
    unsigned long long samples_ = 0;
    std::string name_;
    // the whole window; above 2 KB stored, not interpreted
    std::array<uint8_t, kWindowBytes> storage_{};
    unsigned long long accesses_ = 0;
};

}  // namespace happymac
