// awacs.hpp - awacs, the power macintosh 6100's sound codec: its port and its speaker output
// references: Micronas Intermetall ASCO 2300 data sheet (6251-333-3DS); Power Macintosh 8100 schematic 051-0333 sheet 19;
//             AWACS chip specification 343S0150; PDM ERS 2.0 (the AMIC specification);
//             the 6100 rom's codec routine at $4030_551C; System 7.5.3's Sound control panel

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// the processor's side of the codec: an expanded-mode command is written to the
// port and sent with the aux control field; the aux status field reads back
class Awacs : public Device {
public:
    static constexpr uint32_t kBase = 0x50F14000;
    // --- the port, offsets from kBase ---
    static constexpr uint32_t kControl = 0x0;    // expand, command, address 9-4
    static constexpr uint32_t kWordHigh = 0x1;   // address 3-0, data 11-8
    static constexpr uint32_t kWordLow = 0x2;    // data 7-0
    static constexpr uint32_t kStatusLow = 0x6;  // aux status cells 17-24
    // expand sends an expanded-mode frame; command makes it a write (amic spec p. 41)
    static constexpr uint8_t kSend = 0x80, kCommand = 0x40, kAddressHighBits = 0x3F;
    // the address's low four bits pick the codec register, the rest its value
    static constexpr unsigned kRegisterShift = 12;
    // the control registers there are (awacs spec figure 9)
    static constexpr uint16_t kExistingRegisters = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 4);
    static constexpr unsigned kRegisters = 16;
    static constexpr uint16_t kValueMask = 0x0FFF;
    // the input pins P_IN_0-3 are bi1-bi4, aux status cells 21-24 (asco 2300 data sheet)
    static constexpr unsigned kInputPins = 4;

    // --- the codec registers, as Apple's sound driver sets them ---
    // register 0: the input mux and gain; 1: loopthrough and the mutes;
    // 2 and 4: the headphone (output a) and speaker (output c) attenuation
    static constexpr unsigned kInputRegister = 0, kControlRegister = 1, kHeadphoneRegister = 2,
                              kSpeakerRegister = 4;
    static constexpr uint16_t kGainBits = 0xF;  // right in bits 0-3, left in 4-7
    static constexpr unsigned kGainLeftShift = 4;
    static constexpr uint16_t kMuxCd = 1u << 9, kMuxMicrophone = 1u << 10, kMuxAvConnector = 1u << 11;
    static constexpr uint16_t kLoopThrough = 1u << 6, kSpeakerMute = 1u << 7, kHeadphoneMute = 1u << 9;
    static constexpr uint16_t kVolumeBits = 0xF;  // right in bits 0-3, left in 6-9
    static constexpr unsigned kVolumeLeftShift = 6;
    // 1.5 dB a step, 0 to 22.5 dB (ASCO 2300 2.2, 2.3; DN table 3-15)
    static constexpr double kStepDecibels = 1.5;

    // an analogue input pair over [from, to), full scale 1.0
    struct Analog { double left = 0, right = 0; };
    using AnalogInput = std::function<Analog(Tick from, Tick to)>;
    struct Frame { int16_t left = 0, right = 0; };

    using NotBuilt = std::function<void(const std::string& what)>;
    explicit Awacs(NotBuilt notBuilt) : notBuilt_(std::move(notBuilt)) {}

    // a board wires the cd drive's line out to input c
    void attachCdInput(AnalogInput cd) { cdInput_ = std::move(cd); }
    bool hasCdInput() const { return bool(cdInput_); }
    // a register taking a word, for a board that follows the loopthrough
    void onRegisterSent(std::function<void()> f) { registerSent_ = std::move(f); }
    bool loopsThrough() const { return registers_[kControlRegister] & kLoopThrough; }

    // the speaker's frame: dac data plus loopthrough, attenuated
    Frame speakerFrame(uint32_t dac, Tick from, Tick to) const {
        double left = int16_t(uint16_t(dac >> 16)) / 32768.0, right = int16_t(uint16_t(dac)) / 32768.0;
        const uint16_t input = registers_[kInputRegister];
        if (loopsThrough() && (input & kMuxCd) && cdInput_) {
            // the mux output before gain (awacs spec sheet 16)
            const Analog cd = cdInput_(from, to);
            left += cd.left;
            right += cd.right;
        }
        const uint16_t control = registers_[kControlRegister];
        if (control & kSpeakerMute) return {};
        const uint16_t volume = registers_[kSpeakerRegister];
        left *= decibels(-kStepDecibels * ((volume >> kVolumeLeftShift) & kVolumeBits));
        right *= decibels(-kStepDecibels * (volume & kVolumeBits));
        return {sample(left), sample(right)};
    }

    // the adc's frame: the selected input through register 0's gain
    Frame adcFrame(Tick from, Tick to) const {
        const uint16_t input = registers_[kInputRegister];
        Analog a;
        if ((input & kMuxCd) && cdInput_) a = cdInput_(from, to);
        // 0 to 22.5 dB of gain in 1.5 dB steps (asco 2300 2.2)
        const double left = a.left * decibels(kStepDecibels * ((input >> kGainLeftShift) & kGainBits));
        const double right = a.right * decibels(kStepDecibels * (input & kGainBits));
        return {sample(left), sample(right)};
    }

    const std::string& name() const override { return name_; }

    void clearRegisters() {
        // reset sets the command bit, clears the rest (PDM ERS, AMIC)
        control_ = kCommand;
        word_ = 0;
        for (auto& r : registers_) r = 0;
        sends_ = 0;
        sentAt_ = 0;
    }

    // a word's serial frame; 0 at an unbuilt rate
    void attachFrameClock(const Scheduler& scheduler, std::function<Tick()> frameTicks) {
        scheduler_ = &scheduler;
        frameTicks_ = std::move(frameTicks);
    }
    bool sending() const { return scheduler_ && scheduler_->now() < sentAt_; }

    // a board wires the input pins; bit n is P_IN_n's level
    void setInputPins(uint8_t levels) { inputs_ = uint8_t(levels & ((1u << kInputPins) - 1)); }

    uint8_t control() const { return control_; }
    uint16_t word() const { return word_; }
    uint16_t codecRegister(unsigned n) const { return registers_[n]; }
    unsigned long long sends() const { return sends_; }

    // cells 17-20 are reserved '0000'; bi1 is sent first, so it is bit 3
    uint8_t statusLow() const {
        uint8_t v = 0;
        for (unsigned n = 0; n < kInputPins; ++n)
            if (inputs_ & (1u << n)) v |= uint8_t(1u << (kInputPins - 1 - n));
        return v;
    }

    void access(BusCycle& c, Address a) override {
        if (c.kind == AccessKind::InterruptAck) return;
        const bool write = c.kind == AccessKind::Write;
        const uint32_t offset = uint32_t(a);
        if (c.size == 1 && write && (offset == kControl || offset == kWordHigh || offset == kWordLow)) {
            const uint8_t v = uint8_t(c.data);
            if (offset == kWordHigh) word_ = uint16_t((word_ & 0x00FF) | (v << 8));
            else if (offset == kWordLow) word_ = uint16_t((word_ & 0xFF00) | v);
            else {
                // the word goes out as the aux control field
                if (v & kSend) {
                    // another address, or a data request, is ignored (awacs spec sheet 23)
                    const unsigned address = word_ >> kRegisterShift;
                    if ((v & kCommand) && !(v & kAddressHighBits) && (kExistingRegisters & (1u << address)))
                        registers_[address] = uint16_t(word_ & kValueMask);
                    ++sends_;
                    if (registerSent_) registerSent_();
                    // out in the aux field of the next whole frame, then done
                    const Tick frame = frameTicks_ ? frameTicks_() : 0;
                    if (!scheduler_ || frame == 0) {
                        if (notBuilt_) notBuilt_("AWACS sending a word at a sample rate not built");
                    } else {
                        const Tick now = scheduler_->now();
                        sentAt_ = (now / frame + 2) * frame;
                    }
                }
                control_ = v;
            }
            c.completeWrite();
            return;
        }
        // the rom polls bit 7 after a send; the other bits read as written
        if (c.size == 1 && !write && offset == kControl) {
            c.completeRead(uint8_t((control_ & ~kSend) | (sending() ? kSend : 0)));
            return;
        }
        if (c.size == 1 && !write && offset == kStatusLow) {
            c.completeRead(statusLow());
            return;
        }
        // valid, overflow, error and revision cells, and the port's reads, are unsourced
        char what[80];
        std::snprintf(what, sizeof what, "AWACS ($%08X, a %s of %u byte%s)", unsigned(kBase + offset),
                      write ? "write" : "read", c.size, c.size == 1 ? "" : "s");
        if (notBuilt_) notBuilt_(what);
        if (write) c.completeWrite();
        else c.completeRead(0);  // the machine stops after this instruction
    }

private:
    static double decibels(double db) { return std::pow(10.0, db / 20.0); }
    static int16_t sample(double v) { return int16_t(std::clamp(v * 32768.0, -32768.0, 32767.0)); }

    NotBuilt notBuilt_;
    AnalogInput cdInput_;
    std::function<void()> registerSent_;
    std::string name_ = "AWACS";
    uint8_t control_ = 0, inputs_ = 0;
    uint16_t word_ = 0;
    uint16_t registers_[kRegisters] = {};
    unsigned long long sends_ = 0;
    const Scheduler* scheduler_ = nullptr;
    std::function<Tick()> frameTicks_;
    Tick sentAt_ = 0;
};

}  // namespace happymac
