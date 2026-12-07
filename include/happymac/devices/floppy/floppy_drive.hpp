// floppy_drive.hpp - the 3.5-inch macintosh floppy drive
// references: Inside Macintosh Vol III "The Disk Interface"; 800K drive ERS
// 699-0321 and 699-0452-A; NEC uPD72070 spec; Apple memo of 2 May 1988 (cell time)

#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/mfm_disk.hpp"
#include "happymac/devices/floppy/twiggy_drive.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// one-bit registers reached through the iwm's state-control lines
class FloppyDrive {
public:
    // --- registers ---

    // read addresses as CA2 CA1 CA0 SEL (IM III read table)
    enum Register : unsigned {
        kDirtn    = 0b0000,   ///< head step direction
        kCstin    = 0b0001,   ///< disk in place
        kStep     = 0b0010,   ///< disk head stepping
        kWrtprt   = 0b0011,   ///< disk locked
        kMotorOn  = 0b0100,   ///< disk motor running
        kTk0      = 0b0101,   ///< head at track 0
        kSwitched = 0b0110,   ///< disk switched; from the se rom
        kTach     = 0b0111,   ///< tachometer
        kRdData0  = 0b1000,   ///< read data, lower head
        kRdData1  = 0b1001,   ///< read data, upper head
        kSides    = 0b1100,   ///< single- or double-sided drive
        kReady    = 0b1101,   ///< /ready, 800k drives only
        kDrvin    = 0b1111,   ///< drive installed
        kDrvinSelLow = 0b1110,   ///< unassigned, answers as drvin
    };

    // write addresses as CA1 CA0, SEL low; CA2 is the value
    enum WriteRegister : unsigned {
        kWriteDirtn   = 0b00,   ///< set stepping direction
        kWriteStep    = 0b01,   ///< step the head one track
        kWriteMotorOn = 0b10,   ///< turn the motor on or off
        kWriteEject   = 0b11,   ///< eject the disk
        kWriteClearSwitched = 0b100,   ///< SEL high: acknowledge kSwitched
    };

    // --- timing ---

    static constexpr unsigned kTachPulsesPerRevolution = 60;   // IM III
    // index pulse width: no source; the format sees only its edges
    static constexpr unsigned kIndexPulseMicroseconds = 2000;
    static constexpr unsigned kStepMilliseconds = 12;          // IM III, 400k drive

    // settle maxima after a step (699-0452-A 3.4.3.3)
    static constexpr unsigned kSettleMilliseconds = 36;
    static constexpr unsigned kSettleAcrossZoneMilliseconds = 152;
    // superdrive settles in 18 ms (uPD72070 7.1)
    static constexpr unsigned kSuperDriveSettleMilliseconds = 18;
    // motor spin-up to /ready (699-0452-A 3.4.4, T1)
    static constexpr unsigned kMotorReadyMilliseconds = 600;
    // 80 tracks in 5 gcr speed zones
    static constexpr unsigned kTracksPerZone = 16;

    // iwm clock; a cell is 16 periods (2.0425 us)
    static constexpr Hertz kFclk = 7'833'600;
    static constexpr unsigned kCellFclkPeriods = 16;

    // --- motor speed ---

    // speed at which a track of n sectors fills a revolution
    static constexpr unsigned centiRpmForSectors(unsigned sectors) {
        return static_cast<unsigned>(
            static_cast<uint64_t>(kFclk) * 60u * 100u /
            (static_cast<uint64_t>(sectors) * GcrDisk::kSectorSpacingCells *
             kCellFclkPeriods));
    }
    // pulse widths the rom can write, in tenths
    static constexpr unsigned kWidestPulse = 440;
    static constexpr unsigned kNarrowestPulse = 40;

    // outer zone holds 12 sectors, inner zone 8
    static constexpr unsigned kSlowestCentiRpm =
        static_cast<unsigned>(static_cast<uint64_t>(kFclk) * 60u * 100u /
                              (uint64_t(12) * GcrDisk::kSectorSpacingCells *
                               kCellFclkPeriods));
    static constexpr unsigned kFastestCentiRpm =
        static_cast<unsigned>(static_cast<uint64_t>(kFclk) * 60u * 100u /
                              (uint64_t(8) * GcrDisk::kSectorSpacingCells *
                               kCellFclkPeriods));

    // the speed the medium under the head implies
    unsigned nominalCentiRpm() const;
    unsigned speedControlFor(unsigned centiRpm) const;

    // an 800k drive with no pwm regulates itself
    void setSelfRegulating(bool regulating) { selfRegulating_ = regulating; }
    bool selfRegulating() const { return selfRegulating_; }

    // --- construction ---

    // superDrive: the fdhd mechanism, with a density switch
    FloppyDrive(std::string name, bool connected, bool doubleSided,
                bool superDrive = false)
        : name_(std::move(name)), connected_(connected),
          doubleSided_(doubleSided), superDrive_(superDrive) {}

    bool superDrive() const { return superDrive_; }
    // set once as the machine is built
    void setConnected(bool connected) {
        connected_ = connected;
        if (twiggy_) twiggy_->setConnected(connected);
    }
    void setSuperDrive(bool superDrive) { superDrive_ = superDrive; }
    void setDoubleSided(bool doubleSided) { doubleSided_ = doubleSided; }
    bool doubleSided() const { return doubleSided_; }
    // a 1.44 mb mfm disk is in
    bool highDensityMedium() const {
        return mfm_ != nullptr &&
               mfm_->sectorsPerSide() == MfmDisk::kSectorsDoubleDensity;
    }

    const std::string& name() const { return name_; }

    // --- what the machine reads ---

    // sense() records the read; senseValue() only answers
    bool sense(unsigned registerAddress) const;
    bool senseValue(unsigned registerAddress) const;

    void strobe(unsigned writeRegister, bool value, Tick heldFor, Hertz clock);

    // --- media ---

    void insert(bool writeProtected) {
        diskInserted_ = true;
        switched_ = true;
        writeProtected_ = writeProtected;
        if (mediumObserver_) mediumObserver_();
    }
    void insert(GcrDisk disk, bool writeProtected) {
        mfm_.reset();
        // the tab is the disk's: an image may say it is set
        writeProtected_ = writeProtected || disk.writeProtected();
        disk_ = std::make_unique<GcrDisk>(std::move(disk));
        diskInserted_ = true;
        switched_ = true;
        cell_ = 0;
        nibble_ = 0;
        nibbleTrack_ = track_;
        nibbleSide_ = side_;
        serial_ = 0;
        revolutionTick_ = 0;
        if (mediumObserver_) mediumObserver_();
    }
    // a 720k or 1.44 mb disk
    void insert(MfmDisk disk, bool writeProtected) {
        disk_.reset();
        // the tab is the disk's: an image may say it is set
        writeProtected_ = writeProtected || disk.writeProtected();
        mfm_ = std::make_unique<MfmDisk>(std::move(disk));
        diskInserted_ = true;
        switched_ = true;
        cell_ = 0;
        nibble_ = 0;
        nibbleTrack_ = track_;
        nibbleSide_ = side_;
        serial_ = 0;
        revolutionTick_ = 0;
        if (mediumObserver_) mediumObserver_();
    }

    // a twiggy disk turns this into a twiggy drive
    void insert(TwiggyDisk disk, bool writeProtected) {
        fitTwiggy();
        twiggy_->insert(std::move(disk), writeProtected);
        diskInserted_ = true;
        switched_ = true;
        writeProtected_ = writeProtected;
        if (mediumObserver_) mediumObserver_();
    }
    void fitTwiggy() {
        if (twiggy_) return;
        twiggy_ = std::make_unique<TwiggyDrive>(connected_);
        doubleSided_ = true;
    }
    TwiggyDrive* twiggy() { return twiggy_.get(); }
    const TwiggyDrive* twiggy() const { return twiggy_.get(); }
    // the twiggy's stepper phases
    void stateLinesChanged(bool ca0, bool ca1, bool ca2, bool lstrb, Tick now) {
        if (twiggy_) twiggy_->setStateLines(ca0, ca1, ca2, lstrb, now);
    }

    // writes are saved before the disk leaves
    void eject() {
        if (twiggy_) {
            twiggy_->removeMedium();
            diskInserted_ = false;
            switched_ = true;
            if (mediumObserver_) mediumObserver_();
            return;
        }
        if (disk_ && disk_->dirty()) disk_->flush();
        if (mfm_ && mfm_->dirty()) mfm_->flush();
        diskInserted_ = false;
        switched_ = true;
        disk_.reset();
        mfm_.reset();
        if (mediumObserver_) mediumObserver_();
    }

    bool hasMedium() const {
        if (twiggy_) return twiggy_->hasMedium();
        return disk_ != nullptr || mfm_ != nullptr;
    }
    GcrDisk* medium() { return disk_.get(); }
    MfmDisk* mfmMedium() { return mfm_.get(); }

    // --- data under the head ---

    const MfmByte& completedMfmByte() const { return completedMfm_; }
    // the byte that passed `back` bytes ago
    MfmByte mfmByteBefore(size_t back) {
        if (back == 0 || mfm_ == nullptr) return completedMfm_;
        const MfmTrack& surface = mfm_->surface(nibbleTrack_, nibbleSide_);
        const size_t n = surface.bytes.size();
        if (n == 0) return completedMfm_;
        return surface.bytes[(nibble_ + 2 * n - 1 - (back % n)) % n];
    }
    // the nibble that passed `back` nibbles ago
    uint8_t gcrNibbleBefore(size_t back) {
        if (back == 0 || disk_ == nullptr) return completed_;
        const GcrTrack& surface = disk_->surface(nibbleTrack_, nibbleSide_);
        const size_t n = surface.nibbles.size();
        if (n == 0) return completed_;
        return surface.nibbles[(nibble_ + 2 * n - 1 - (back % n)) % n].value;
    }
    uint32_t headSlot() const { return cell_; }
    // mfm slots passed since power-on
    uint64_t mfmSlotSerial() const { return slotSerial_; }
    uint32_t mfmSlotBefore(size_t back) {
        if (mfm_ == nullptr) return 0;
        const MfmTrack& surface = mfm_->surface(nibbleTrack_, nibbleSide_);
        const size_t n = surface.slotOffset.size();
        if (n == 0) return 0;
        return surface.slotOffset[(nibble_ + 2 * n - 1 - (back % n)) % n];
    }
    uint32_t gcrCellBefore(size_t back) {
        if (disk_ == nullptr) return 0;
        const GcrTrack& surface = disk_->surface(nibbleTrack_, nibbleSide_);
        const size_t n = surface.cellOffset.size();
        if (n == 0) return 0;
        return surface.cellOffset[(nibble_ + 2 * n - 1 - (back % n)) % n];
    }
    const MfmTrack* mfmSurface() {
        return mfm_ ? &mfm_->surface(track_, side_) : nullptr;
    }

    // --- diagnostics ---

    // the machine ejected the disk (--watch-eject)
    void setEjectObserver(std::function<void()> f) {
        ejectObserver_ = std::move(f);
    }
    // a disk went in or came out, for a controller that watches the sense line
    void setMediumObserver(std::function<void()> f) { mediumObserver_ = std::move(f); }
    // ticks until the sense line at this address may next change of itself;
    // 0 when only a command or a disk changes it
    Tick untilSenseMayChange(unsigned registerAddress, Hertz masterRate) const;
    // the head was stepped back to track 0
    void setRecalibrateObserver(std::function<void(unsigned from)> f) {
        recalibrateObserver_ = std::move(f);
    }
    // last register reads as "name=bit"
    std::string recentSenses() const;
    unsigned long long unknownWrites() const { return unknownWrites_; }
    bool switchedStanding() const { return switched_; }
    unsigned currentSide() const { return side_; }
    unsigned long long switchedClears() const { return switchedClears_; }
    // a twiggy counts stepper moves instead
    unsigned long long steps() const {
        return twiggy_ ? twiggy_->phaseChanges() : steps_;
    }
    // turning points of recent seeks
    std::string recentTracks() const;

    // --- state ---

    bool connected() const { return connected_; }
    bool diskInserted() const { return diskInserted_; }
    bool motorRunning() const { return motorRunning_; }
    unsigned track() const {
        if (twiggy_) {
            const int t = twiggy_->trackUnderHead();
            return t < 0 ? 0u : unsigned(t);
        }
        return track_;
    }
    bool steppingInward() const { return steppingInward_; }
    bool stepping() const { return stepping_; }

    // the iwm's enable line
    void setEnabled(bool enabled) {
        enabled_ = enabled;
        if (twiggy_) twiggy_->setEnabled(enabled);
    }
    // the asg's pulse width, in tenths
    void setSpeedControl(unsigned tenths) {
        speedControl_ = tenths;
        if (twiggy_) twiggy_->setSpeedControl(tenths);
    }
    unsigned speedControl() const { return speedControl_; }
    unsigned centiRpm() const;

    // SEL is also the head select
    void setSide(unsigned side) {
        if (twiggy_) {
            twiggy_->setHeadSelect(side);
            side_ = side;
            return;
        }
        // a single-sided drive has one head
        if (!doubleSided_) return;
        if (side != side_ && spinning()) ++sideFlipsWhileSpinning_;
        side_ = side;
    }

    Tick spinningTicks() const { return spinningTicks_; }
    unsigned long long sideFlipsWhileSpinning() const {
        return sideFlipsWhileSpinning_;
    }

    bool spinning() const {
        if (twiggy_) return twiggy_->spinning();
        return connected_ && diskInserted_ && motorRunning_ && enabled_ &&
               (disk_ != nullptr || mfm_ != nullptr);
    }

    // catches up whenever the iwm looks
    void advanceTo(Tick now, Hertz masterRate);

    uint64_t nibbleSerial() const {
        return twiggy_ ? twiggy_->nibbleSerial() : serial_;
    }

    // the controller's data separator, from its mode
    void setReadSeparator(const GcrSeparator& separator) {
        if (separator == separator_) return;
        separator_ = separator;
        // the nibbles are recounted from the new view
        nibbleTrack_ = kNoNibbleTrack;
    }
    const GcrSeparator& readSeparator() const { return separator_; }
    uint8_t completedNibble() const {
        return twiggy_ ? twiggy_->completedNibble() : completed_;
    }

    // --- writing ---

    // one cell: a transition is a 1
    void writeCell(bool one);

    // a write lays consecutive cells from where it starts
    void setWriting(bool writing) {
        if (twiggy_) twiggy_->setWriting(writing);
        if (writing && !writing_) {
            writeCursor_ = cell_;
            wroteCells_ = 0;
        }
        writing_ = writing;
    }
    bool writing() const { return writing_; }
    uint32_t wroteCells() const { return wroteCells_; }

    bool writeProtected() const { return writeProtected_; }
    uint32_t headCell() const { return cell_; }
    bool mediumDirty() const {
        if (twiggy_) return twiggy_->mediumDirty();
        return (disk_ && disk_->dirty()) || (mfm_ && mfm_->dirty());
    }

    // decode what was written and save it
    std::optional<GcrDisk::FlushResult> flush() {
        if (twiggy_) return twiggy_->flush();
        if (mfm_) {
            const auto result = mfm_->flush();
            if (!result) return std::nullopt;
            GcrDisk::FlushResult as;
            as.decoded = result->decoded;
            as.changed = result->changed;
            as.tracks = result->tracks;
            as.expected = result->expected;
            return as;
        }
        if (!disk_) return GcrDisk::FlushResult{};
        return disk_->flush();
    }

private:
    bool tachLevel() const;
    // the mfm index: high once a revolution, at the track start
    bool indexLevel() const;
    void advanceMfm(Tick elapsed, Hertz masterRate);
    Tick ticksPerRevolution(Hertz masterRate) const;

    std::string name_;
    bool connected_ = true;
    bool doubleSided_ = true;
    bool superDrive_ = false;
    bool diskInserted_ = false;
    bool writeProtected_ = false;
    bool motorRunning_ = false;
    bool enabled_ = false;
    unsigned side_ = 0;
    unsigned long long sideFlipsWhileSpinning_ = 0;
    Tick spinningTicks_ = 0;
    bool writing_ = false;
    uint32_t writeCursor_ = 0;
    uint32_t wroteCells_ = 0;
    unsigned speedControl_ = 0;   // zero until software sets it
    bool steppingInward_ = true;
    bool stepping_ = false;
    Tick stepRemaining_ = 0;
    Tick readyRemaining_ = 0;     // head settle or motor spin-up
    // a later event never shortens the wait
    void holdReady(Tick ticks) {
        if (ticks > readyRemaining_) readyRemaining_ = ticks;
    }
    unsigned track_ = 0;
    std::unique_ptr<GcrDisk> disk_;
    std::unique_ptr<MfmDisk> mfm_;

    GcrSeparator separator_;
    static constexpr unsigned kNoNibbleTrack = ~0u;

    // head position and the nibble it is in
    uint32_t cell_ = 0;
    size_t nibble_ = 0;
    unsigned nibbleTrack_ = 0;    // the surface nibble_ indexes
    unsigned nibbleSide_ = 0;
    uint64_t serial_ = 0;
    uint64_t slotSerial_ = 0;
    uint8_t completed_ = 0;
    MfmByte completedMfm_;
    Tick lastTick_ = 0;
    Tick revolutionTick_ = 0;

    std::function<void()> ejectObserver_;
    std::function<void()> mediumObserver_;
    std::function<void(unsigned)> recalibrateObserver_;
    std::unique_ptr<TwiggyDrive> twiggy_;
    unsigned seekBegan_ = 0;
    unsigned long long steps_ = 0;
    static constexpr size_t kTrackRing = 60;
    unsigned trackRing_[kTrackRing] = {};
    size_t trackAt_ = 0, trackCount_ = 0;
    bool lastStepInward_ = false;
    unsigned long long unknownWrites_ = 0;
    unsigned long long switchedClears_ = 0;
    bool switched_ = false;
    bool selfRegulating_ = false;

    // recent reads: address << 1 | bit
    static constexpr size_t kSenseRing = 48;
    mutable uint8_t senses_[kSenseRing] = {};
    mutable size_t senseAt_ = 0;
    mutable size_t senseCount_ = 0;

    // lstrb high 1 us ejects (699-0452-A sheet 32)
    static constexpr unsigned kEjectStrobeMicroseconds = 1;
};

}  // namespace happymac
