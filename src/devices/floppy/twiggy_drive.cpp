// twiggy_drive.cpp - the twiggy drive's stepper, spindle, status line and head
// references: Lisa Theory of Operations ch. 6, 9; US patent 4,466,033; the prototype's .Disk driver

#include "happymac/devices/floppy/twiggy_drive.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace happymac {

namespace {

int floorDiv(int a, int b) {
    int q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

}  // namespace

// --- medium ---

void TwiggyDrive::insert(TwiggyDisk disk, bool writeProtected) {
    removeMedium();
    disk_ = std::make_unique<TwiggyDisk>(std::move(disk));
    writeProtected_ = writeProtected;
    ringTrack_ = -3;
    serial_ = 0;
}

void TwiggyDrive::removeMedium() {
    if (disk_ && disk_->dirty()) disk_->flush();
    disk_.reset();
    ringTrack_ = -3;
    writing_ = false;
}

std::optional<GcrDisk::FlushResult> TwiggyDrive::flush() {
    if (!disk_) return GcrDisk::FlushResult{};
    const auto result = disk_->flush();
    if (!result) return std::nullopt;
    GcrDisk::FlushResult as;
    as.decoded = result->decoded;
    as.changed = result->changed;
    as.tracks = result->tracks;
    as.expected = result->expected;
    return as;
}

void TwiggyDrive::ejectNow() {
    ++ejects_;
    removeMedium();
    if (ejected_) ejected_();
}

// --- stepper and carriage ---

int TwiggyDrive::angle() const {
    int count = 0;
    for (int i = 0; i < 4; ++i) count += phase_[i] ? 1 : 0;
    if (count == 1) {
        for (int i = 0; i < 4; ++i)
            if (phase_[i]) return 2 * i;
    }
    if (count == 2) {
        // two adjacent phases make the odd angle between
        for (int i = 0; i < 4; ++i)
            if (phase_[i] && phase_[(i + 1) & 3]) return 2 * i + 1;
    }
    return -1;
}

void TwiggyDrive::setStateLines(bool ca0, bool ca1, bool ca2, bool lstrb,
                                Tick now) {
    if (!connected_) return;
    const bool next[4] = {ca0, ca1, ca2, lstrb};
    bool changed = false;
    for (int i = 0; i < 4; ++i) {
        if (phase_[i] != next[i]) {
            phase_[i] = next[i];
            changed = true;
        }
    }
    if (!changed) return;
    phasesPending_ = true;
    phasesAt_ = now;
}

void TwiggyDrive::applyPhases(Tick at) {
    phasesPending_ = false;
    const int e = angle();
    if (e < 0) return;  // no pull: the carriage stays put

    // decreasing angle moves toward the edge ($401C66)
    int pull = (((-e - x_) % kHalfStepsPerCycle) + kHalfStepsPerCycle) %
               kHalfStepsPerCycle;
    if (pull > kHalfStepsPerCycle / 2) pull -= kHalfStepsPerCycle;
    int target = x_ + pull;
    if (target > kForwardStop) { target = kForwardStop; ++stalls_; }
    if (target < kRearStop) { target = kRearStop; ++stalls_; }
    if (target == x_) return;

    const int before = x_;
    x_ = target;
    ++phaseChanges_;
    const Tick settle = Tick(master_) * kHeadSettleMicroseconds / 1'000'000u;
    settledAt_ = at + settle;
    ringTrack_ = -3;

    // the carriage's rear stop trips the ejector (patent)
    if (disk_ && before > kEjectPoint && x_ <= kEjectPoint) ejectNow();
}

int TwiggyDrive::trackUnderHead(int* offset) const {
    int t;
    int centre;
    if (!hds_) {
        t = floorDiv(-x_ + kHalfStepsPerTrack / 2, kHalfStepsPerTrack);
        centre = kTrackCentreLow(t);
    } else {
        t = kLastTrack + floorDiv(x_ + kHalfStepsPerTrack / 2, kHalfStepsPerTrack);
        centre = kTrackCentreHigh(t);
    }
    if (t < -1 || t > kLastTrack) return -2;
    if (offset) *offset = x_ - centre;
    return t;
}

bool TwiggyDrive::readable() const {
    if (!disk_ || !spinning()) return false;
    if (lastTick_ < settledAt_) return false;
    int off = 0;
    const int t = trackUnderHead(&off);
    return t != -2 && std::abs(off) <= kReadWindowHalfSteps;
}

// --- spindle ---

bool TwiggyDrive::spinning() const {
    return connected_ && disk_ != nullptr && enabled_;
}

bool TwiggyDrive::tachLevel() const {
    if (speed_ <= 0.0) return false;
    const double pulses = angle_ * kTachPulsesPerRevolution * 2.0;
    return (static_cast<uint64_t>(pulses) & 1u) != 0;
}

void TwiggyDrive::spindleTo(Tick now) {
    const double seconds = double(now - lastTick_) / double(master_);
    double target = 0.0;
    if (spinning()) {
        target = double(speedControl_) * kRpmPerLevel;
        if (target > kMaxRpm) target = kMaxRpm;
    }
    // linear slew over the motor-on time
    const double slew = kMaxRpm / (kSpinUpMilliseconds / 1000.0);
    const double gap = target - speed_;
    const double reach = std::fabs(gap) / slew;  // seconds to reach it
    double revolutions;
    if (seconds <= reach) {
        const double next = speed_ + (gap < 0 ? -slew : slew) * seconds;
        revolutions = (speed_ + next) / 2.0 * seconds / 60.0;
        speed_ = next;
    } else {
        revolutions = (speed_ + target) / 2.0 * reach / 60.0 +
                      target * (seconds - reach) / 60.0;
        speed_ = target;
    }
    angle_ += revolutions;
    angle_ -= std::floor(angle_);
}

// --- status line ---

bool TwiggyDrive::senseValue() const {
    // an absent drive floats high
    if (!connected_) return true;

    // HDS, phi0 and phi2 select the question ($4022AE)
    bool value = false;
    bool known = true;
    const bool p0 = phase_[0];
    const bool p2 = phase_[2];
    if (p0) {
        if (hds_) value = p2 ? (disk_ && writeProtected_) : (disk_ != nullptr);
        else value = opticalSensed();
    } else if (p2) {
        value = tachLevel();
    } else if (hds_) {
        value = false;  // eject button, never pressed (Kato 9.2)
    } else {
        known = false;
        ++unknownSenses_;
    }
    senses_[senseAt_] = static_cast<uint8_t>((value ? 1u : 0u) | (p0 ? 2u : 0u) |
                                             (p2 ? 4u : 0u) | (hds_ ? 8u : 0u) |
                                             (known ? 0u : 16u));
    senseAt_ = (senseAt_ + 1) % kSenseRing;
    ++senseCount_;
    return value;
}

std::string TwiggyDrive::recentTracks() const {
    std::string out;
    const size_t n = surfaceChanges_ < kTrackRing ? size_t(surfaceChanges_) : kTrackRing;
    for (size_t i = 0; i < n; ++i) {
        const int16_t e = trackRing_[(trackAt_ + kTrackRing - n + i) % kTrackRing];
        char buf[16];
        std::snprintf(buf, sizeof buf, " %d.%d", e >> 1, e & 1);
        out += buf;
    }
    return out;
}

std::string TwiggyDrive::recentSenses() const {
    std::string out;
    const size_t n = senseCount_ < kSenseRing ? senseCount_ : kSenseRing;
    for (size_t i = 0; i < n; ++i) {
        const uint8_t e = senses_[(senseAt_ + kSenseRing - n + i) % kSenseRing];
        char buf[24];
        std::snprintf(buf, sizeof buf, " h%up%u%u%s=%u", (e >> 3) & 1u,
                      (e >> 1) & 1u, (e >> 2) & 1u, (e & 16u) ? "?" : "",
                      e & 1u);
        out += buf;
    }
    return out;
}

// --- head ---

void TwiggyDrive::setWriting(bool writing) {
    if (writing && !writing_) writeCursor_ = cell_;
    writing_ = writing;
}

void TwiggyDrive::writeCell(bool one) {
    if (!spinning() || writeProtected_) return;
    if (lastTick_ < settledAt_) return;
    int off = 0;
    const int t = trackUnderHead(&off);
    if (t == -2 || std::abs(off) > kReadWindowHalfSteps) return;
    const unsigned head = hds_ ? 1u : 0u;
    const GcrTrack& surface = disk_->surface(t, head);
    if (surface.cells == 0) return;
    disk_->writeCell(t, head, writeCursor_, one);
    writeCursor_ = (writeCursor_ + 1u) % surface.cells;
}

void TwiggyDrive::advanceTo(Tick now, Hertz masterRate) {
    master_ = masterRate;
    if (now <= lastTick_) { lastTick_ = now; return; }

    // the stepper takes the settled pattern
    if (phasesPending_) {
        const Tick response = Tick(master_) * kStepperResponseMicroseconds / 1'000'000u;
        if (now - phasesAt_ >= response) applyPhases(phasesAt_ + response);
    }

    spindleTo(now);
    lastTick_ = now;

    if (!spinning() || speed_ <= 0.0 || now < settledAt_) {
        ringTrack_ = -3;
        return;
    }
    int off = 0;
    const int t = trackUnderHead(&off);
    if (t == -2 || std::abs(off) > kReadWindowHalfSteps) {
        ringTrack_ = -3;
        return;
    }
    const unsigned head = hds_ ? 1u : 0u;
    GcrTrack& surface = disk_->surface(t, head);
    if (surface.cells == 0) return;
    // no decode while writing
    if (!writing_ && surface.stale) { surface.decode(); surface.stale = false; }

    cell_ = static_cast<uint32_t>(angle_ * double(surface.cells)) % surface.cells;
    if (surface.nibbles.empty()) return;
    const size_t index = surface.indexAtCell(cell_);

    // a new surface restarts the count
    if (t != ringTrack_ || head != ringHead_) {
        ringTrack_ = t;
        ringHead_ = head;
        trackRing_[trackAt_] = int16_t(t * 2 + int(head));
        trackAt_ = (trackAt_ + 1) % kTrackRing;
        ++surfaceChanges_;
        nibble_ = index;
        completed_ = surface.nibbles[index == 0 ? surface.nibbles.size() - 1
                                                : index - 1].value;
        ++serial_;
        return;
    }
    if (index == nibble_) return;
    serial_ += index >= nibble_ ? index - nibble_
                                : index + surface.nibbles.size() - nibble_;
    nibble_ = index;
    completed_ = surface.nibbles[index == 0 ? surface.nibbles.size() - 1
                                            : index - 1].value;
}

}  // namespace happymac
