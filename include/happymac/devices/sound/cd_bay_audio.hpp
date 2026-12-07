// cd_bay_audio.hpp - a cd bay's audio mixed into the machine's
// references: Centris 610/650 Developer Note "Sound"; Quadra 610/650 and IIvx Developer Notes

#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>

#include "happymac/devices/sound/dfac2.hpp"
#include "happymac/devices/sound/apple_sound_chip.hpp"
#include "happymac/devices/scsi/scsi_cdrom.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// the board mixes the bay drive's line out after the chip
// to the speaker as the mean of its two channels
// relative level unsourced: full scale meets full scale
class CdBayAudio {
public:
    CdBayAudio(const ScsiCdRom& drive, const Scheduler& scheduler, Tick tickRate)
        : drive_(drive), scheduler_(scheduler),
          samplePeriod_(tickRate / AppleSoundChip::kSampleRate),
          lastSpeaker_(scheduler.now()), lastInput_(scheduler.now()) {}

    // speaker: chip level plus disc, 16-bit signed
    int16_t speaker(uint8_t chipLevel) {
        const double cd = mono(lastSpeaker_) * (gate_ && !gate_().speaker ? 0.0 : 1.0);
        const double sum = (double(chipLevel) - kRest) * 256.0 + cd * kFullScale;
        return int16_t(std::clamp(sum, -kFullScale - 1, kFullScale));
    }

    // sound input: jack level plus disc
    uint8_t input(uint8_t jackLevel) {
        const double cd = mono(lastInput_) * (gate_ && !gate_().input ? 0.0 : 1.0);
        const double sum = (double(jackLevel) - kRest) + cd * kRest;
        return uint8_t(std::clamp(sum, -double(kRest), double(kRest) - 1) + kRest);
    }

    // a codec board (lc 575) mixes only where routed
    void setGate(std::function<CodecCdPath()> gate) { gate_ = std::move(gate); }

private:
    static constexpr double kRest = 128.0;
    std::function<CodecCdPath()> gate_;
    static constexpr double kFullScale = 32767.0;

    const ScsiCdRom& drive_;
    const Scheduler& scheduler_;
    Tick samplePeriod_;
    Tick lastSpeaker_;
    Tick lastInput_;

    // the disc since the last sample, at most one period
    double mono(Tick& last) {
        const Tick now = scheduler_.now();
        Tick from = last;
        if (now > samplePeriod_ && from + samplePeriod_ < now) from = now - samplePeriod_;
        last = now;
        const ScsiCdRom::AudioFrame f = drive_.audioOutput(from, now);
        return (double(f.left) + double(f.right)) / 2.0;
    }
};

}  // namespace happymac
