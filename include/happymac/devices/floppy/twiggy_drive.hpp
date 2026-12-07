// twiggy_drive.hpp - the twiggy 5.25-inch drive of the mac prototype
// references: Lisa Theory of Operations ch. 6, 9; US patent 4,466,033

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/twiggy_disk.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

class TwiggyDrive {
public:
    // --- geometry ---

    // carriage in half-steps; a track is 16 (Kato 9.3.2)
    static constexpr int kHalfStepsPerCycle = 8;
    static constexpr int kHalfStepsPerStep = 2;
    static constexpr int kHalfStepsPerTrack = 16;

    // head positions mirror each other ($401CE0)
    static constexpr int kLastTrack = 45;
    static constexpr int kTrackCentreLow(int track) { return -kHalfStepsPerTrack * track; }
    static constexpr int kTrackCentreHigh(int track) {
        return kHalfStepsPerTrack * (track - kLastTrack);
    }

    // the optical edge, where calibration reads low
    static constexpr int kOpticalEdge = 0;
    // ejector ramp behind the last track; spindle runs anywhere
    static constexpr int kEjectPoint = -2 * 8 * (kLastTrack + 2);
    static constexpr int kForwardStop = 2 * 8 * 2;
    static constexpr int kRearStop = kEjectPoint - 2 * (72 + 8);

    // --- timing ---

    // the stepper sees only a burst's last pattern
    static constexpr unsigned kStepperResponseMicroseconds = 100;
    // head settle (Kato 9.1.2)
    static constexpr unsigned kHeadSettleMicroseconds = 10'000;
    // motor-on 400 ms, settle 150 ms (Kato 9.1.2)
    static constexpr unsigned kSpinUpMilliseconds = 400;

    // --- spindle ---

    // one rpm per tenth; only linearity matters ($40231A)
    static constexpr double kRpmPerLevel = 1.0;
    static constexpr double kMaxRpm = 450.0;
    // tach periods per revolution ($402398)
    static constexpr unsigned kTachPulsesPerRevolution = 66;

    // readable span either side of a track; width assumed
    static constexpr int kReadWindowHalfSteps = 6;

    explicit TwiggyDrive(bool connected = true) : connected_(connected) {}

    // --- medium ---

    void insert(TwiggyDisk disk, bool writeProtected);
    void removeMedium();
    bool hasMedium() const { return disk_ != nullptr; }
    bool writeProtected() const { return writeProtected_; }
    bool mediumDirty() const { return disk_ && disk_->dirty(); }
    std::optional<GcrDisk::FlushResult> flush();
    TwiggyDisk* medium() { return disk_.get(); }
    void setEjectedCallback(std::function<void()> f) { ejected_ = std::move(f); }

    // --- iwm and via lines ---

    void setConnected(bool connected) { connected_ = connected; }
    bool connected() const { return connected_; }
    // the four state lines are phi0-phi3
    void setStateLines(bool ca0, bool ca1, bool ca2, bool lstrb, Tick now);
    // hds is the via's sel line
    void setHeadSelect(unsigned level) { hds_ = level != 0; }
    void setEnabled(bool enabled) { enabled_ = enabled; }
    void setSpeedControl(unsigned tenths) { speedControl_ = tenths; }
    bool senseValue() const;
    void advanceTo(Tick now, Hertz masterRate);
    void setWriting(bool writing);
    bool writing() const { return writing_; }
    void writeCell(bool one);
    bool spinning() const;
    unsigned centiRpm() const { return unsigned(speed_ * 100.0 + 0.5); }
    uint64_t nibbleSerial() const { return serial_; }
    uint8_t completedNibble() const { return completed_; }

    // --- state ---

    int carriage() const { return x_; }
    bool opticalSensed() const { return x_ >= kOpticalEdge; }
    bool phase(unsigned i) const { return phase_[i & 3u]; }
    bool headSelect() const { return hds_; }
    // track under the head, -2 between tracks
    int trackUnderHead(int* offset = nullptr) const;
    bool readable() const;
    unsigned long long phaseChanges() const { return phaseChanges_; }
    unsigned long long stalls() const { return stalls_; }
    unsigned long long unknownSenses() const { return unknownSenses_; }
    unsigned long long ejects() const { return ejects_; }
    // recent status reads as "hds,phi0,phi2=bit"
    std::string recentSenses() const;
    uint32_t headCell() const { return cell_; }
    // recent surfaces as "track.head"
    std::string recentTracks() const;
    unsigned long long surfaceChanges() const { return surfaceChanges_; }

private:
    // electrical angle 0-7, or -1 for no pull
    int angle() const;
    void applyPhases(Tick at);
    void spindleTo(Tick now);
    bool tachLevel() const;
    void ejectNow();

    bool connected_ = true;
    std::unique_ptr<TwiggyDisk> disk_;
    bool writeProtected_ = false;
    std::function<void()> ejected_;

    bool phase_[4] = {};
    bool hds_ = false;
    bool enabled_ = false;
    unsigned speedControl_ = 0;

    int x_ = kRearStop;
    bool phasesPending_ = false;
    Tick phasesAt_ = 0;
    Tick settledAt_ = 0;

    Tick lastTick_ = 0;
    Hertz master_ = 0;
    double speed_ = 0.0;
    double angle_ = 0.0;  // fraction of a revolution past the index

    int ringTrack_ = -3;
    unsigned ringHead_ = 0;
    size_t nibble_ = 0;
    uint64_t serial_ = 0;
    uint8_t completed_ = 0;
    uint32_t cell_ = 0;
    bool writing_ = false;
    uint32_t writeCursor_ = 0;

    unsigned long long phaseChanges_ = 0;
    unsigned long long stalls_ = 0;
    mutable unsigned long long unknownSenses_ = 0;
    unsigned long long ejects_ = 0;

    static constexpr size_t kTrackRing = 40;
    int16_t trackRing_[kTrackRing] = {};
    size_t trackAt_ = 0;
    unsigned long long surfaceChanges_ = 0;
    static constexpr size_t kSenseRing = 48;
    mutable uint8_t senses_[kSenseRing] = {};
    mutable size_t senseAt_ = 0;
    mutable size_t senseCount_ = 0;
};

}  // namespace happymac
