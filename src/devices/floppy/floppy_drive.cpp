// floppy_drive.cpp - the 3.5-inch macintosh floppy drive
// references: Inside Macintosh Vol III "The Disk Interface"; 800K drive ERS
// 699-0321 and 699-0452-A; SWIM Chip User's Reference

#include "happymac/devices/floppy/floppy_drive.hpp"

#include <cstdio>

#include "happymac/core/log.hpp"

namespace happymac {

namespace {

// register names by address; gaps are unnamed in IM III
const char* senseName(unsigned reg) {
    switch (reg) {
        case FloppyDrive::kDirtn:   return "DIRTN";
        case FloppyDrive::kCstin:   return "CSTIN";
        case FloppyDrive::kStep:    return "STEP";
        case FloppyDrive::kWrtprt:  return "WRTPRT";
        case FloppyDrive::kMotorOn: return "MOTORON";
        case FloppyDrive::kTk0:     return "TK0";
        case FloppyDrive::kTach:    return "TACH";
        case FloppyDrive::kRdData0: return "RDDATA0";
        case FloppyDrive::kRdData1: return "RDDATA1";
        case FloppyDrive::kSides:   return "SIDES";
        case FloppyDrive::kReady:   return "READY";
        case FloppyDrive::kDrvin:   return "DRVIN";
        case FloppyDrive::kDrvinSelLow: return "DRVIN'";
        default: return "?";
    }
}

}  // namespace

// --- diagnostics ---

std::string FloppyDrive::recentTracks() const {
    if (twiggy_) return twiggy_->recentTracks();
    std::string out;
    const size_t n = trackCount_ < kTrackRing ? trackCount_ : kTrackRing;
    char buf[16];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(buf, sizeof buf, " %u",
                      trackRing_[(trackAt_ + kTrackRing - n + i) % kTrackRing]);
        out += buf;
    }
    return out;
}

std::string FloppyDrive::recentSenses() const {
    if (twiggy_) return twiggy_->recentSenses();
    std::string out;
    const size_t n = senseCount_ < kSenseRing ? senseCount_ : kSenseRing;
    for (size_t i = 0; i < n; ++i) {
        const size_t at = (senseAt_ + kSenseRing - n + i) % kSenseRing;
        const uint8_t e = senses_[at];
        out += ' ';
        // unnamed addresses print by number
        const unsigned reg = e >> 1;
        const char* name = senseName(reg);
        if (name[0] == '?') {
            char buf[8];
            std::snprintf(buf, sizeof buf, "r%u", reg);
            out += buf;
        } else {
            out += name;
        }
        out += '=';
        out += (e & 1) ? '1' : '0';
    }
    return out;
}

// --- sense lines ---

bool FloppyDrive::sense(unsigned registerAddress) const {
    const bool answer = senseValue(registerAddress);
    senses_[senseAt_] = static_cast<uint8_t>((registerAddress << 1) |
                                             (answer ? 1u : 0u));
    senseAt_ = (senseAt_ + 1) % kSenseRing;
    ++senseCount_;
    return answer;
}

bool FloppyDrive::senseValue(unsigned registerAddress) const {
    // an absent drive floats every line high
    if (!connected_) return true;
    // a twiggy has one status line, no register file
    if (twiggy_) return twiggy_->senseValue();

    switch (registerAddress) {
        case kDirtn:
            // 0 steps inward, toward track 79
            return !steppingInward_;

        case kCstin:
            // 0 only when a disk is in
            return !diskInserted_;

        case kStep:
            // 800k drive releases /step once taken (ERS 699-0321 3.4.2.2)
            if (doubleSided_) return true;
            // 400k drive holds it for the whole step (IM III)
            return !stepping_;

        case kReady:
            // settled, at speed, disk in (699-0452-A 3.2.4.12); 400k lacks it
            if (!doubleSided_) break;
            return !(diskInserted_ && motorRunning_ && readyRemaining_ == 0);

        case kWrtprt:
            // 0 when locked; no disk reads unlocked
            return !(diskInserted_ && writeProtected_);

        case kMotorOn:
            // 0 means the motor runs
            return !motorRunning_;

        case kSwitched:
            // medium change, held until acknowledged
            return switched_;

        case kTk0:
            // 0 only at track 0
            return track_ != 0;

        case kTach:
            // 60 pulses per revolution, from head position
            return tachLevel();

        case kRdData0:
        case kRdData1:
            // a superdrive's mfm index: apple's format polls it here
            if (superDrive_ && mfm_) return indexLevel();
            // gcr data reaches the machine through the iwm instead
            return false;

        case kSides:
            // a property of the mechanism, not the disk
            return doubleSided_;

        case kDrvin:
            // superdrive: 1 for double density
            if (superDrive_) return !highDensityMedium();
            return false;

        case kDrvinSelLow:
            // unassigned in IM III, but the rom needs 0
            return false;

        default:
            break;
    }
    // other unassigned addresses float high
    return true;
}

// --- motor speed ---

unsigned FloppyDrive::centiRpm() const {
    if (twiggy_) return twiggy_->centiRpm();
    // a self-regulating drive holds the medium's speed
    if (selfRegulating_) {
        const unsigned nominal = nominalCentiRpm();
        if (nominal) return nominal;
    }
    // a wider pulse turns the motor slower
    unsigned width = speedControl_;
    if (width > kWidestPulse) width = kWidestPulse;
    if (width < kNarrowestPulse) width = kNarrowestPulse;
    return kFastestCentiRpm - (kFastestCentiRpm - kSlowestCentiRpm) *
                                  (width - kNarrowestPulse) /
                                  (kWidestPulse - kNarrowestPulse);
}

unsigned FloppyDrive::nominalCentiRpm() const {
    if (mfm_) {
        // one slot is one microsecond, 2 us cells
        const MfmTrack& surface = mfm_->surface(track_, side_);
        if (surface.slotCount == 0) return 0;
        return static_cast<unsigned>(uint64_t(60) * 100u * 1'000'000u /
                                     surface.slotCount);
    }
    if (!disk_) return 0;
    // only the track length matters, so no decode
    const GcrTrack& surface = disk_->surface(track_, side_);
    if (surface.cells == 0) return 0;
    const uint64_t revolutionFclk = uint64_t(surface.cells) * kCellFclkPeriods;
    return static_cast<unsigned>(uint64_t(kFclk) * 60u * 100u / revolutionFclk);
}

unsigned FloppyDrive::speedControlFor(unsigned centi) const {
    if (centi >= kFastestCentiRpm) return kNarrowestPulse;
    if (centi <= kSlowestCentiRpm) return kWidestPulse;
    return kNarrowestPulse + (kFastestCentiRpm - centi) *
                                 (kWidestPulse - kNarrowestPulse) /
                                 (kFastestCentiRpm - kSlowestCentiRpm);
}

Tick FloppyDrive::ticksPerRevolution(Hertz masterRate) const {
    const unsigned speed = centiRpm();
    if (speed == 0) return 0;
    // 128-bit math in ticks
    return Tick(masterRate) * 60u * 100u / speed;
}

bool FloppyDrive::tachLevel() const {
    if (!spinning()) return false;
    if (mfm_) {
        const MfmTrack& surface = mfm_->surface(track_, side_);
        if (surface.slotCount == 0) return false;
        const uint32_t slot = cell_ % surface.slotCount;
        return ((uint64_t(slot) * kTachPulsesPerRevolution * 2) /
                surface.slotCount) & 1u;
    }
    const GcrTrack& surface = disk_->surface(track_, side_);
    if (surface.cells == 0) return false;
    const uint32_t cell = cell_ % surface.cells;
    return ((uint64_t(cell) * kTachPulsesPerRevolution * 2) / surface.cells) & 1u;
}

// a track starts at the index pulse (SWIM reference p. 8)
bool FloppyDrive::indexLevel() const {
    if (!spinning() || !mfm_) return false;
    const MfmTrack& surface = mfm_->surface(track_, side_);
    const unsigned rpm100 = centiRpm();
    if (surface.slotCount == 0 || rpm100 == 0) return false;
    // the width as a share of one revolution
    const uint64_t revolutionMicroseconds = 6000000000ull / rpm100;
    const uint64_t width = uint64_t(surface.slotCount) * kIndexPulseMicroseconds /
                           revolutionMicroseconds;
    return cell_ % surface.slotCount < width;
}

Tick FloppyDrive::untilSenseMayChange(unsigned registerAddress, Hertz masterRate) const {
    if (!connected_ || twiggy_) return 0;
    const Tick perRevolution = ticksPerRevolution(masterRate);
    const Tick at = perRevolution ? revolutionTick_ % perRevolution : 0;
    // the next boundary of a revolution cut into n equal shares
    const auto nextShare = [&](uint64_t n) -> Tick {
        const uint64_t k = uint64_t(at) * n / perRevolution;
        const Tick next = Tick(((k + 1) * perRevolution + n - 1) / n);
        return next > at ? next - at : 1;
    };
    switch (registerAddress) {
        case kStep:
            return (!doubleSided_ && stepping_) ? stepRemaining_ : 0;
        case kReady:
            return (doubleSided_ && diskInserted_ && motorRunning_) ? readyRemaining_ : 0;
        case kTach:
            if (!spinning() || perRevolution == 0) return 0;
            return nextShare(uint64_t(kTachPulsesPerRevolution) * 2);
        case kRdData0:
        case kRdData1: {
            if (!superDrive_ || !mfm_ || !spinning() || perRevolution == 0) return 0;
            // the index pulse: high from the revolution's start for its width
            const Tick width = Tick(uint64_t(masterRate) / 1000000u * kIndexPulseMicroseconds);
            return at < width ? width - at : perRevolution - at;
        }
        default:
            return 0;
    }
}

// --- strobed registers ---

void FloppyDrive::strobe(unsigned writeRegister, bool value, Tick heldFor,
                         Hertz clock) {
    if (!connected_) return;
    // a twiggy's lstrb is a stepper phase, not a strobe
    if (twiggy_) return;
    const Tick ticksPerMillisecond = clock / 1000;
    const Tick ticksPerMicrosecond = clock / 1'000'000;

    switch (writeRegister) {
        case kWriteDirtn:
            // inverted: 0 steps inward
            steppingInward_ = !value;
            break;

        case kWriteStep: {
            if (value) break;
            // 800k drive counts every pulse; 400k takes one (699-0321 3.4.3.3)
            if (stepping_ && !doubleSided_) break;
            stepping_ = true;
            ++steps_;
            const bool wasInward = lastStepInward_;
            const bool firstStep = trackCount_ == 0;
            // log only the turning points of a seek
            if (trackCount_ == 0 || steppingInward_ != lastStepInward_) {
                trackRing_[trackAt_] = track_;
                trackAt_ = (trackAt_ + 1) % kTrackRing;
                ++trackCount_;
            }
            lastStepInward_ = steppingInward_;
            stepRemaining_ = ticksPerMillisecond * kStepMilliseconds;
            const unsigned zoneBefore = track_ / kTracksPerZone;
            if (steppingInward_) {
                if (track_ + 1 < GcrDisk::kTracks) ++track_;
            } else if (track_ > 0) {
                if (wasInward || firstStep) seekBegan_ = track_;
                --track_;
                // reaching track 0 from afar is a recalibration
                if (track_ == 0 && seekBegan_ >= 3 && recalibrateObserver_)
                    recalibrateObserver_(seekBegan_);
            }
            // settle time, longer across a gcr zone (699-0452-A 3.4.3.3)
            {
                const bool newZone =
                    !mfm_ && track_ / kTracksPerZone != zoneBefore;
                holdReady(ticksPerMillisecond *
                          (newZone ? kSettleAcrossZoneMilliseconds
                                   : superDrive_ ? kSuperDriveSettleMilliseconds
                                                 : kSettleMilliseconds));
            }
            break;
        }

        case kWriteMotorOn:
            // runs only with a disk in
            if (!diskInserted_) break;
            // spin-up delays /ready up to 600 ms (699-0452-A 3.4.4)
            if (!value && !motorRunning_)
                holdReady(ticksPerMillisecond * kMotorReadyMilliseconds);
            motorRunning_ = !value;
            break;

        case kWriteEject:
            // a 1 us strobe ejects, only while enabled
            if (!value || !enabled_) break;
            if (heldFor < ticksPerMicrosecond * kEjectStrobeMicroseconds) break;
            diskInserted_ = false;
            motorRunning_ = false;
            switched_ = true;
            if (ejectObserver_) ejectObserver_();
            if (mediumObserver_) mediumObserver_();
            break;

        case kWriteClearSwitched:
            switched_ = false;
            ++switchedClears_;
            break;

        default:
            ++unknownWrites_;
            break;
    }
}

// --- the medium ---

void FloppyDrive::writeCell(bool one) {
    if (twiggy_) { twiggy_->writeCell(one); return; }
    if (!spinning()) return;
    // the write-protect tab stops the head mechanically
    if (writeProtected_) return;
    if (mfm_) {
        const MfmTrack& surface = mfm_->surface(track_, side_);
        if (surface.slotCount == 0) return;
        mfm_->writeCell(track_, side_, writeCursor_, one);
        writeCursor_ = (writeCursor_ + 1u) % surface.slotCount;
        ++wroteCells_;
        return;
    }
    const GcrTrack& surface = disk_->surface(track_, side_);
    if (surface.cells == 0) return;
    disk_->writeCell(track_, side_, writeCursor_, one);
    writeCursor_ = (writeCursor_ + 1u) % surface.cells;
    ++wroteCells_;
}

void FloppyDrive::advanceTo(Tick now, Hertz masterRate) {
    if (twiggy_) {
        if (now > lastTick_ && twiggy_->spinning()) spinningTicks_ += now - lastTick_;
        lastTick_ = now > lastTick_ ? now : lastTick_;
        const bool had = twiggy_->hasMedium();
        twiggy_->advanceTo(now, masterRate);
        // the twiggy can eject the disk itself
        if (had && !twiggy_->hasMedium() && diskInserted_) {
            diskInserted_ = false;
            motorRunning_ = false;
            switched_ = true;
            if (ejectObserver_) ejectObserver_();
            if (mediumObserver_) mediumObserver_();
        }
        return;
    }
    if (now <= lastTick_) { lastTick_ = now; return; }
    const Tick elapsed = now - lastTick_;
    lastTick_ = now;
    if (spinning()) spinningTicks_ += elapsed;

    // the drive ends the step itself
    if (stepping_) {
        if (elapsed >= stepRemaining_) {
            stepRemaining_ = 0;
            stepping_ = false;
        } else {
            stepRemaining_ -= elapsed;
        }
    }
    readyRemaining_ = elapsed >= readyRemaining_ ? 0 : readyRemaining_ - elapsed;

    if (!spinning()) return;

    if (mfm_) { advanceMfm(elapsed, masterRate); return; }

    // no nibble decode while writing; decode once after
    GcrTrack& surface = disk_->surface(track_, side_);
    if (surface.cells == 0) return;
    // read through the controller's separator
    if (!writing_ && (surface.stale || surface.decodedWith != separator_)) {
        surface.decode(separator_);
        surface.stale = false;
        if (nibble_ >= surface.nibbles.size()) nibbleTrack_ = kNoNibbleTrack;
    }

    // position kept as time, so the speed is exact
    const Tick perRevolution = ticksPerRevolution(masterRate);
    if (perRevolution == 0) return;
    revolutionTick_ = (revolutionTick_ + elapsed) % perRevolution;
    cell_ = static_cast<uint32_t>(revolutionTick_ * surface.cells /
                                 perRevolution);

    if (surface.nibbles.empty()) return;

    const size_t index = surface.indexAtCell(cell_);

    // a new track or side restarts the nibble count
    if (track_ != nibbleTrack_ || side_ != nibbleSide_) {
        nibbleTrack_ = track_;
        nibbleSide_ = side_;
        nibble_ = index;
        completed_ = surface.nibbles[index == 0 ? surface.nibbles.size() - 1
                                                : index - 1].value;
        ++serial_;
        return;
    }

    if (index == nibble_) return;
    // count every nibble passed; a jump is an overrun
    serial_ += index >= nibble_ ? index - nibble_
                                : index + surface.nibbles.size() - nibble_;
    nibble_ = index;
    completed_ = surface.nibbles[index == 0 ? surface.nibbles.size() - 1
                                            : index - 1].value;
}

// mfm: constant rate, bytes with mark flags
void FloppyDrive::advanceMfm(Tick elapsed, Hertz masterRate) {
    MfmTrack& surface = mfm_->surface(track_, side_);
    if (surface.slotCount == 0) return;
    if (!writing_ && surface.stale) { surface.decode(); surface.stale = false; }

    const Tick perRevolution = ticksPerRevolution(masterRate);
    if (perRevolution == 0) return;
    const Tick total = revolutionTick_ + elapsed;
    revolutionTick_ = total % perRevolution;
    const uint32_t before = cell_;
    cell_ = static_cast<uint32_t>(revolutionTick_ * surface.slotCount /
                                 perRevolution);
    slotSerial_ += uint64_t(int64_t(total / perRevolution) * surface.slotCount +
                            int64_t(cell_) - int64_t(before));

    if (surface.bytes.empty()) return;
    const size_t index = surface.indexAtSlot(cell_);

    if (track_ != nibbleTrack_ || side_ != nibbleSide_) {
        nibbleTrack_ = track_;
        nibbleSide_ = side_;
        nibble_ = index;
        completedMfm_ = surface.bytes[index == 0 ? surface.bytes.size() - 1
                                                 : index - 1];
        ++serial_;
        return;
    }

    if (index == nibble_) return;
    serial_ += index >= nibble_ ? index - nibble_
                                : index + surface.bytes.size() - nibble_;
    nibble_ = index;
    completedMfm_ = surface.bytes[index == 0 ? surface.bytes.size() - 1
                                             : index - 1];
}

}  // namespace happymac
