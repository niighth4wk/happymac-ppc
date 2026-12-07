// classic_sound.hpp - the classic macintosh sound generator
// references: Inside Macintosh Vol III "The Sound Generator"; Inside Macintosh Vol IV ch. 28; GMFH ch. 4

#pragma once

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "happymac/devices/video/classic_video.hpp"
#include "happymac/machines/machine.hpp"
#include "happymac/core/memory.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// pwm sound fed by the video timing chain; not a device
// one word per scan line: 22.255 kHz
// high byte the sound, low byte the disk speed
class ClassicSound {
public:
    // one word per line, blanking included
    static constexpr unsigned kWordsPerFrame = ClassicVideo::kLinesPerFrame;

    // buffer offsets back from the top of ram (IM IV)
    static constexpr Address kMainSoundOffsetFromTop = 0x0300;
    static constexpr Address kAltSoundOffsetFromTop  = 0x5F00;

    ClassicSound(Machine& machine, Ram& ram, ClassicVideo& video)
        : ram_(ram),
          video_(video),
          soundPage2_(machine.addSignal("vSndPg2", Combine::Exclusive, true)),
          soundDisable_(machine.addSignal("vSndEnb", Combine::Exclusive)),
          samples_(kWordsPerFrame, 0),
          diskSpeed_(kWordsPerFrame, 0) {
        for (unsigned i = 0; i < kVolumeBits; ++i)
            volume_[i] = &machine.addSignal(
                i == 0 ? "vSound0" : (i == 1 ? "vSound1" : "vSound2"),
                Combine::Exclusive);
        video_.onScanLineEnd([this](unsigned line) { fetch(line); });
    }

    // vSndPg2, via a bit 3; 0 = alternate buffer
    Signal& soundPage() { return soundPage2_; }

    // whether the machine has a second buffer (not the se)
    void setHasAlternateBuffer(bool has) { hasAlternateBuffer_ = has; }
    bool hasAlternateBuffer() const { return hasAlternateBuffer_; }

    // vSndEnb, via b bit 7; 0 = enabled
    Signal& soundDisable() { return soundDisable_; }

    // vSound, via a bits 0-2; 111 maximum
    static constexpr unsigned kVolumeBits = 3;
    Signal& volumeBit(unsigned n) { return *volume_[n]; }

    unsigned volume() const {
        unsigned v = 0;
        for (unsigned i = 0; i < kVolumeBits; ++i)
            if (volume_[i]->level()) v |= 1u << i;
        return v;
    }

    Address mainSoundBase() const {
        return static_cast<Address>(ram_.size()) - kMainSoundOffsetFromTop;
    }
    Address alternateSoundBase() const {
        return static_cast<Address>(ram_.size()) - kAltSoundOffsetFromTop;
    }
    Address currentSoundBase() const {
        if (!hasAlternateBuffer_) return mainSoundBase();
        return soundPage2_.level() ? mainSoundBase() : alternateSoundBase();
    }

    // pulse widths, before the volume network
    const std::vector<uint8_t>& samples() const { return samples_; }

    // the low bytes: the disk speed
    const std::vector<uint8_t>& diskSpeed() const { return diskSpeed_; }

    // the asg's output: the mean of the fetched bytes
    uint8_t diskSpeedLevel() const {
        if (diskSpeed_.empty()) return 0;
        unsigned total = 0;
        for (uint8_t v : diskSpeed_) total += v;
        return static_cast<uint8_t>(total / diskSpeed_.size());
    }

    // vSndEnb asserted: no pulse
    bool silent() const { return soundDisable_.level(); }

    // the speaker level: the width, scaled by (volume + 1)/8
    // the volume law is a guess at the network
    uint8_t level(uint8_t sample) const {
        if (silent()) return kRest;
        const int gain = static_cast<int>(volume()) + 1;
        const int swing = (static_cast<int>(sample) - kRest) * gain / 8;
        return static_cast<uint8_t>(kRest + swing);
    }

    // half scale, the rest level
    static constexpr uint8_t kRest = 128;

    // called once per scan line
    using SpeakerHook = std::function<void(uint8_t level)>;
    void onSpeaker(SpeakerHook hook) { speakerHook_ = std::move(hook); }

    unsigned fetchCount() const { return fetches_; }

private:
    void fetch(unsigned line) {
        const size_t source =
            static_cast<size_t>(currentSoundBase()) + line * 2u;
        if (source + 2 > ram_.size()) return;
        // the fetch runs even when the sound is gated
        samples_[line] = ram_.data()[source];
        diskSpeed_[line] = ram_.data()[source + 1];
        ++fetches_;
        if (speakerHook_) speakerHook_(level(samples_[line]));
    }

    Ram& ram_;
    ClassicVideo& video_;
    Signal& soundPage2_;
    bool hasAlternateBuffer_ = true;
    Signal& soundDisable_;
    Signal* volume_[kVolumeBits] = {nullptr, nullptr, nullptr};
    std::vector<uint8_t> samples_;
    std::vector<uint8_t> diskSpeed_;
    SpeakerHook speakerHook_;
    unsigned fetches_ = 0;
};

}  // namespace happymac
