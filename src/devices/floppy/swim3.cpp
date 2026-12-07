// swim3.cpp - swim iii: registers, head positioning, timer, interrupts and the engine
// references: SWIM3 ERS V1.2 (Apple, 3/24/93); Apple's SonySWIM3.a

#include "happymac/devices/floppy/swim3.hpp"

#include <cstdio>

#include "happymac/media/gcr_codec.hpp"

namespace happymac {

namespace {

// cells the engine shifts out to the head, msb first
struct Cells {
    FloppyDrive& drive;
    uint64_t count = 0;
    bool previous = false;  // mfm: the last data bit, for the next clock

    void bits(uint8_t value) {
        for (unsigned k = 0; k < 8; ++k, ++count) drive.writeCell(((value >> (7u - k)) & 1u) != 0);
    }
    // mfm: a clock between two zeros; a mark leaves out the clock inside its zeros
    void mfm(uint8_t value, bool mark) {
        unsigned dropped = 8;
        if (mark) {
            for (unsigned i = 0; i + 3 < 8; ++i) {
                bool zeros = true;
                for (unsigned j = 0; j < 4; ++j)
                    if ((value >> (7u - (i + j))) & 1u) { zeros = false; break; }
                if (zeros) { dropped = i + 2; break; }
            }
        }
        for (unsigned k = 0; k < 8; ++k) {
            const bool bit = ((value >> (7u - k)) & 1u) != 0;
            drive.writeCell(!bit && !previous && k != dropped);
            drive.writeCell(bit);
            previous = bit;
            count += 2;
        }
    }
};

// an mfm id is c, h, r, n and two crc bytes
constexpr unsigned kMfmIdBytes = 6;
// a gcr id is track, sector, side, format and checksum
constexpr unsigned kGcrIdNibbles = 5;
// where a write starts after the id; apple's stream supplies the rest (derived)
constexpr unsigned kGcrWriteGapNibbles = 2;
constexpr unsigned kMfmWriteGapBytes = MfmDisk::kIntraSectorGapBytes - 10;
// nibbles or bytes taken at once at most: more than a revolution
constexpr uint64_t kRevolutionBound = 16384;
// a stream with no end_data is given up after this many bytes (not the chip's)
constexpr unsigned kLongestStream = 64 * 1024;

}  // namespace

Swim3::Swim3(std::string name, Machine& machine, unsigned registerShift, FloppyDrive& drive1,
             FloppyDrive& drive2, NotBuilt notBuilt)
    : name_(std::move(name)), machine_(machine), shift_(registerShift), drive1_(drive1), drive2_(drive2),
      notBuilt_(std::move(notBuilt)) {
    drive1_.setMediumObserver([this] { watchSense(); });
    drive2_.setMediumObserver([this] { watchSense(); });
}

void Swim3::reset(bool asserted) {
    if (!asserted) return;
    cancelStepping();
    stopEngine();
    if (timerRunning_) machine_.scheduler().cancel(timerEvent_);
    timerRunning_ = false;
    timerLoaded_ = 0;
    // "reset sets all bits to zero" (mode, page 8); setup "all zeros" (page 7)
    mode_ = 0;
    setup_ = 0;
    // the ers gives no reset value for these: lines low, nothing pending or enabled
    phase_ = 0;
    parameter_ = 0;
    flags_ = 0;
    mask_ = 0;
    step_ = 0;
    gap_ = 0;
    format_ = 0;
    // "cleared on a reset" (error, page 6); the others as pages 9-10 give them
    error_ = 0;
    track_ = kTrackReset;
    sector_ = kSectorReset;
    firstSector_ = kFirstSectorReset;
    sectorsToTransfer_ = 0;
    strobeRaisedAt_ = 0;
    drive1_.setEnabled(false);
    drive2_.setEnabled(false);
    updateInterrupt();
    senseKnown_ = false;
    watchSense();
}

// --- the drive lines ---

FloppyDrive& Swim3::currentDrive() {
    // enable2 selects the second drive's lines, as on the swim
    return (mode_ & kModeEnable2) ? drive2_ : drive1_;
}

unsigned Swim3::driveRegisterAddress() const {
    // CA2 CA1 CA0 SEL; SEL is the side select (SonySWIM3.a's drive addresses)
    const unsigned sel = (mode_ & kModeSideSelect) ? 1u : 0u;
    return (unsigned((phase_ >> 2) & 1u) << 3) | (unsigned((phase_ >> 1) & 1u) << 2) |
           (unsigned(phase_ & 1u) << 1) | sel;
}

void Swim3::catchUp() {
    const Tick now = machine_.scheduler().now();
    const Hertz master = machine_.clock().masterRate();
    const unsigned side = (mode_ & kModeSideSelect) ? 1u : 0u;
    drive1_.setSide(side);
    drive2_.setSide(side);
    drive1_.advanceTo(now, master);
    drive2_.advanceTo(now, master);
}

void Swim3::writePhase(uint8_t v) {
    const Tick now = machine_.scheduler().now();
    const bool wasHigh = (phase_ & kPhaseStrobe) != 0;
    phase_ = uint8_t(v & kPhaseLines);  // bits 4-7 are not used (page 7)
    const bool high = (phase_ & kPhaseStrobe) != 0;
    if (high && !wasHigh) strobeRaisedAt_ = now;
    if (!high && wasHigh) {
        // the write address is SEL, CA1 and CA0; CA2 is the value
        const unsigned reg = ((driveRegisterAddress() & 1u) << 2) | (((phase_ >> 1) & 1u) << 1) | (phase_ & 1u);
        currentDrive().strobe(reg, (phase_ & 4u) != 0, now - strobeRaisedAt_, machine_.clock().masterRate());
    }
}

// --- interrupts ---

// "sense line just changed" (page 9), followed from each cause
void Swim3::watchSense() {
    if (senseWatching_) machine_.scheduler().cancel(senseEvent_);
    senseWatching_ = false;
    FloppyDrive& d = currentDrive();
    const Hertz master = machine_.clock().masterRate();
    d.advanceTo(machine_.scheduler().now(), master);
    const unsigned address = driveRegisterAddress();
    const bool level = d.senseValue(address);
    const bool changed = senseKnown_ && level != senseLevel_;
    senseLevel_ = level;
    senseKnown_ = true;
    // once set the flag says all there is until it is read
    if (flags_ & kSenseChange) return;
    if (changed) {
        raise(kSenseChange);
        return;
    }
    const Tick until = d.untilSenseMayChange(address, master);
    if (until == 0) return;
    senseWatching_ = true;
    senseEvent_ = machine_.scheduler().scheduleAfter(until, [this] {
        senseWatching_ = false;
        watchSense();
    }, "SWIM III sense");
}

void Swim3::raise(uint8_t flag) {
    flags_ = uint8_t(flags_ | flag);
    updateInterrupt();
}

void Swim3::updateInterrupt() {
    // the mask enables each flag; mode bit 0 enables them all (pages 8, 10)
    const bool level = (mode_ & kModeEnableInterrupts) && (flags_ & mask_) != 0;
    if (level == interruptLevel_ && interrupt_) return;
    interruptLevel_ = level;
    if (interrupt_) interrupt_->drive(interruptDriver_, level);
}

// --- the timer ---

unsigned Swim3::timerCount() {
    if (!timerRunning_) return 0;
    const Tick us = microsecond();
    const Tick now = machine_.scheduler().now();
    const Tick counted = now / us - timerLoadedAt_ / us;
    return counted >= timerLoaded_ ? 0u : unsigned(timerLoaded_ - counted);
}

void Swim3::loadTimer(uint8_t count) {
    if (timerRunning_) machine_.scheduler().cancel(timerEvent_);
    timerRunning_ = false;
    timerLoaded_ = count;
    timerLoadedAt_ = machine_.scheduler().now();
    // a load of zero is not described; it starts nothing here
    if (count == 0) return;
    // the first count at the next 1 us edge, the rest 1 us apart (page 6)
    const Tick us = microsecond();
    const Tick expires = (timerLoadedAt_ / us + count) * us;
    timerRunning_ = true;
    timerEvent_ = machine_.scheduler().schedule(expires, [this] { timerExpired(); }, "SWIM III timer");
}

void Swim3::timerExpired() {
    timerRunning_ = false;
    raise(kTimerDone);
}

// --- head positioning (page 3, page 9) ---

void Swim3::cancelStepping() {
    if (stepping_) machine_.scheduler().cancel(stepEvent_);
    stepping_ = false;
}

void Swim3::stepEvent() {
    stepping_ = false;
    if (!(mode_ & kModeGoStep)) return;
    catchUp();
    FloppyDrive& drive = currentDrive();
    // the software leaves the step address on the phase lines: its sense is /step
    if (drive.senseValue(driveRegisterAddress())) {
        // a pulse on phase 3; a step takes any width
        const unsigned reg = ((driveRegisterAddress() & 1u) << 2) | (((phase_ >> 1) & 1u) << 1) | (phase_ & 1u);
        drive.strobe(reg, (phase_ & 4u) != 0, 0, machine_.clock().masterRate());
        ++stepPulses_;
        watchSense();
        if (step_ != 0) --step_;
        if (step_ == 0) {
            // "an interrupt is generated when the last step is taken" (page 9)
            raise(kStepDone);
            return;
        }
    }
    // the next step, or the next look at /step, 80 us on
    stepping_ = true;
    stepEvent_ = machine_.scheduler().scheduleAfter(Tick(kStepIntervalMicroseconds) * microsecond(),
                                                    [this] { stepEvent(); }, "SWIM III step");
}

// --- the engine: reading (page 4) ---

Tick Swim3::revolutionTicks() {
    const unsigned centiRpm = currentDrive().centiRpm();
    const Hertz master = machine_.clock().masterRate();
    if (centiRpm == 0) return Tick(master);
    return Tick(uint64_t(master) * 60u * 100u / centiRpm);
}

uint32_t Swim3::ringCells() {
    FloppyDrive& d = currentDrive();
    if (d.medium()) return d.medium()->surface(d.track(), d.currentSide()).cells;
    if (d.mfmMedium()) return d.mfmMedium()->surface(d.track(), d.currentSide()).slotCount;
    return 0;
}

void Swim3::scheduleEngine(Tick delay) {
    if (engineScheduled_) return;
    engineScheduled_ = true;
    const unsigned generation = generation_;
    machine_.scheduler().scheduleAfter(delay, [this, generation] {
        if (generation != generation_) return;
        engineScheduled_ = false;
        engineEvent();
    }, "SWIM III engine");
}

void Swim3::startEngine() {
    ++generation_;
    engineScheduled_ = false;
    field_ = Field::Hunt;
    serialValid_ = false;
    marks_ = 0;
    window_[0] = window_[1] = window_[2] = 0;
    header_.clear();
    following_ = false;
    catchUp();
    // copy protection: every byte under the head, flagged, from go on (derived)
    if (setup_ & kSetupCopyProtect) {
        if ((mode_ & (kModeWrite | kModeFormat)) && notBuilt_)
            notBuilt_("a SWIM III write in copy protection mode");
        field_ = Field::Raw;
        scheduleEngine(Tick(kCatchUpMicroseconds) * microsecond());
        return;
    }
    // format: a track written from the index, the phase lines its own (page 5)
    if (mode_ & kModeFormat) {
        startFormat();
        return;
    }
    scheduleEngine(Tick(kCatchUpMicroseconds) * microsecond());
}

void Swim3::stopEngine() {
    ++generation_;
    following_ = false;
    engineScheduled_ = false;
    field_ = Field::Hunt;
    // last_id_valid "is cleared ... when go is turned off" (page 10)
    sector_ = uint8_t(sector_ & ~kIdValid);
}

// every nibble or byte the head has passed since the last look
void Swim3::engineEvent() {
    if (!(mode_ & kModeGo) || field_ == Field::Writing) return;
    catchUp();
    FloppyDrive& d = currentDrive();
    const uint64_t serial = d.nibbleSerial();
    if (!serialValid_ || serial < lastSerial_) {
        lastSerial_ = serial;
        serialValid_ = true;
    }
    uint64_t passed = serial - lastSerial_;
    lastSerial_ = serial;
    if (passed > kRevolutionBound) passed = kRevolutionBound;
    // only the mode's own encoding frames anything
    const bool decodable = gcr() ? d.medium() != nullptr : d.mfmMedium() != nullptr;
    const unsigned generation = generation_;
    for (uint64_t back = passed; decodable && back-- > 0;) {
        if (gcr()) readGcr(d.gcrNibbleBefore(size_t(back)));
        else readMfm(d.mfmByteBefore(size_t(back)));
        if (generation != generation_ || field_ == Field::Writing) return;
    }
    scheduleEngine(Tick(kCatchUpMicroseconds) * microsecond());
}

bool Swim3::wanted(uint8_t sector) const {
    if (firstSector_ & kAnySector) return true;
    return (firstSector_ & kFirstSectorBits) == (sector & kFirstSectorBits);
}

// an address field read: its position, the id_read flag, and a transfer if asked
void Swim3::idRead(uint8_t track, uint8_t head, uint8_t sector, uint8_t format, bool good) {
    ++idsRead_;
    field_ = Field::Hunt;
    if (good) {
        track_ = uint8_t((track & kIdLowBits) | (head ? kHeadBit : 0));
        sector_ = uint8_t((sector & kIdLowBits) | kIdValid);
        format_ = format;
    } else {
        // "will cause the current sector register not to be updated" (page 5)
        if (error_ == 0) error_ = kErrorAddressCrc;
        sector_ = uint8_t(sector_ & ~kIdValid);
    }
    raise(kIdRead);
    // an error must be cleared before a transfer (page 6)
    if (!good || error_ != 0 || sectorsToTransfer_ == 0 || !(following_ || wanted(sector))) return;
    if (mode_ & kModeWrite) {
        gapLeft_ = gcr() ? kGcrWriteGapNibbles : kMfmWriteGapBytes;
        field_ = Field::WriteGap;
        return;
    }
    field_ = Field::DataHunt;
}

void Swim3::readGcr(uint8_t nibble) {
    using namespace gcr;
    window_[0] = window_[1];
    window_[1] = window_[2];
    window_[2] = nibble;
    if (field_ == Field::Raw) {
        // gcr has no mark bytes: every flag 0
        uint8_t v = nibble;
        if (!(setup_ & kSetupNoConversion)) {
            const uint8_t six = sixAndTwoOf(nibble);
            if (six != kNotData) v = six;
        }
        deliver(0);
        if (field_ == Field::Raw) deliver(v);
        return;
    }
    const bool addressMark = window_[0] == kAddressMark[0] && window_[1] == kAddressMark[1] &&
                             window_[2] == kAddressMark[2];
    switch (field_) {
    case Field::Hunt:
    case Field::DataHunt:
        if (addressMark) {
            field_ = Field::Header;
            header_.clear();
            return;
        }
        if (field_ == Field::DataHunt && window_[0] == kDataMark[0] && window_[1] == kDataMark[1] &&
            window_[2] == kDataMark[2]) {
            // "cleared during the data field header" (page 10)
            sector_ = uint8_t(sector_ & ~kIdValid);
            field_ = Field::Data;
            fieldBytes_ = 0;
        }
        return;
    case Field::Header: {
        header_.push_back(nibble);
        if (header_.size() < kGcrIdNibbles) return;
        uint8_t h[kGcrIdNibbles];
        bool good = true;
        for (unsigned i = 0; i < kGcrIdNibbles; ++i) {
            h[i] = sixAndTwoOf(header_[i]);
            if (h[i] == kNotData) good = false;
        }
        // the checksum is the xor of track, sector, side and format
        if (good && ((h[0] ^ h[1] ^ h[2] ^ h[3]) & 0x3Fu) != h[4]) good = false;
        // side bit 5; the track's bit 6 is the side field's bit 0
        const unsigned track = good ? unsigned(h[0] | ((h[2] & 1u) << 6)) : 0u;
        idRead(uint8_t(track), good ? uint8_t((h[2] >> 5) & 1u) : 0, good ? h[1] : 0, good ? h[3] : 0, good);
        return;
    }
    case Field::Data: {
        // the conversion gives the six-bit value; a nibble outside the table, as read
        uint8_t v = nibble;
        if (!(setup_ & kSetupNoConversion)) {
            const uint8_t six = sixAndTwoOf(nibble);
            if (six != kNotData) v = six;
        }
        deliver(v);
        if (field_ != Field::Data) return;
        if (++fieldBytes_ == kGcrReadBytes) sectorEnded();
        return;
    }
    case Field::WriteGap:
        if (--gapLeft_ == 0) writeSector();
        return;
    case Field::DataCrc:
    case Field::Writing:
    case Field::Raw:
        return;
    }
}

void Swim3::readMfm(const MfmByte& byte) {
    const bool a1 = byte.mark && byte.value == MfmDisk::kMarkA1;
    if (field_ == Field::Raw) {
        deliver(byte.mark ? kRawMarkFlag : 0);
        if (field_ == Field::Raw) deliver(byte.value);
        return;
    }
    switch (field_) {
    case Field::Hunt:
    case Field::DataHunt: {
        if (a1) {
            ++marks_;
            return;
        }
        const bool led = marks_ >= 3;
        marks_ = 0;
        if (!led) return;
        if (byte.value == MfmDisk::kAddressMarkByte) {
            const uint8_t lead[4] = {MfmDisk::kMarkA1, MfmDisk::kMarkA1, MfmDisk::kMarkA1,
                                     MfmDisk::kAddressMarkByte};
            crc_ = MfmDisk::crc(lead, 4);
            field_ = Field::Header;
            header_.clear();
            return;
        }
        if (field_ == Field::DataHunt && byte.value == MfmDisk::kDataMarkByte) {
            const uint8_t lead[4] = {MfmDisk::kMarkA1, MfmDisk::kMarkA1, MfmDisk::kMarkA1,
                                     MfmDisk::kDataMarkByte};
            crc_ = MfmDisk::crc(lead, 4);
            sector_ = uint8_t(sector_ & ~kIdValid);
            field_ = Field::Data;
            fieldBytes_ = 0;
        }
        return;
    }
    case Field::Header:
        header_.push_back(byte.value);
        crc_ = MfmDisk::crc(&byte.value, 1, crc_);
        if (header_.size() < kMfmIdBytes) return;
        idRead(header_[0], uint8_t(header_[1] & 1u), header_[2], header_[3], crc_ == 0);
        return;
    case Field::Data:
        crc_ = MfmDisk::crc(&byte.value, 1, crc_);
        deliver(byte.value);
        if (field_ != Field::Data) return;
        if (++fieldBytes_ == kMfmReadBytes) {
            field_ = Field::DataCrc;
            fieldBytes_ = 0;
        }
        return;
    case Field::DataCrc:
        crc_ = MfmDisk::crc(&byte.value, 1, crc_);
        if (++fieldBytes_ < 2) return;
        // "the CRC derror bit will be set" (page 5)
        if (crc_ != 0) {
            fail(kErrorDataCrc);
            return;
        }
        sectorEnded();
        return;
    case Field::WriteGap:
        if (--gapLeft_ == 0) writeSector();
        return;
    case Field::Writing:
    case Field::Raw:
        return;
    }
}

// a byte for the dma channel; one it cannot take is a fifo underrun (page 6)
void Swim3::deliver(uint8_t byte) {
    if (toMemory_ && toMemory_(byte)) return;
    fail(kErrorUnderrun);
}

// "any error will cause a multiple sector request to be terminated" (page 5)
void Swim3::fail(uint8_t error) {
    if (error_ == 0) error_ = error;
    field_ = Field::Hunt;
    following_ = false;
    raise(kSectorsDone);
}

void Swim3::sectorEnded() {
    field_ = Field::Hunt;
    if (gap_ != 0 && !(mode_ & kModeWrite) && notBuilt_) notBuilt_("the SWIM III's gap bytes after a read");
    if (mode_ & kModeWrite) ++sectorsWritten_;
    else ++sectorsRead_;
    if (sectorsToTransfer_ != 0) --sectorsToTransfer_;
    // later sectors as their ids pass, unmatched (page 4; derived)
    following_ = sectorsToTransfer_ != 0;
    if (following_) return;
    raise(kSectorsDone);
}

// --- the engine: writing and formatting (pages 4-5) ---

void Swim3::writeSector() { writeStream(false); }

void Swim3::startFormat() {
    FloppyDrive& d = currentDrive();
    const uint32_t ring = ringCells();
    // gcr has no index: the track starts where the head is (derived)
    if (gcr() || ring == 0) {
        writeStream(true);
        return;
    }
    // mfm: "begin dma write requests once the index pulse is seen" (page 5)
    field_ = Field::Writing;
    const uint32_t at = d.headCell() % ring;
    const Tick toIndex = Tick(revolutionTicks() * uint64_t(ring - at) / ring);
    const unsigned generation = generation_;
    machine_.scheduler().scheduleAfter(toIndex, [this, generation] {
        if (generation != generation_) return;
        catchUp();
        writeStream(true);
    }, "SWIM III index");
}

// the dma stream to the head until $99 $08, escapes interpreted
void Swim3::writeStream(bool format) {
    FloppyDrive& d = currentDrive();
    d.advanceTo(machine_.scheduler().now(), machine_.clock().masterRate());
    field_ = Field::Writing;
    Cells w{d};
    const bool mfm = !gcr();
    bool lastWasMark = false;
    unsigned unescaped = 0, taken = 0;
    bool ended = false, underrun = false;
    auto take = [&](uint8_t& b) {
        if (++taken > kLongestStream || !fromMemory_ || !fromMemory_(b)) {
            underrun = true;
            return false;
        }
        return true;
    };
    auto data = [&](uint8_t b) {
        if (mfm) {
            w.mfm(b, false);
            crc_ = MfmDisk::crc(&b, 1, crc_);
            lastWasMark = false;
            return;
        }
        // below $40 the table's nibble; with bit 7 the byte as given (page 5)
        if (!(setup_ & kSetupNoConversion) && b < 0x40) b = gcr::kSixAndTwo[b];
        else if (!(setup_ & kSetupNoConversion) && b < 0x80 && notBuilt_)
            notBuilt_("a SWIM III GCR write of a value from $40 to $7F");
        w.bits(b);
    };
    auto mark = [&](uint8_t b) {
        // a mark run starts the crc afresh (derived)
        if (!lastWasMark) crc_ = 0xFFFF;
        w.mfm(b, true);
        crc_ = MfmDisk::crc(&b, 1, crc_);
        lastWasMark = true;
    };
    d.setWriting(true);
    uint8_t b = 0;
    while (!ended && take(b)) {
        if (unescaped != 0) {
            --unescaped;
            data(b);
            continue;
        }
        if (b != kEscape) {
            data(b);
            continue;
        }
        uint8_t command = 0;
        if (!take(command)) break;
        switch (command) {
        case kEscape: data(kEscape); break;
        case kWriteA1:
        case kWriteC2:
            if (mfm) mark(command);
            else data(command);
            break;
        case kWriteCrc: {
            const uint16_t crc = crc_;
            data(uint8_t(crc >> 8));
            data(uint8_t(crc));
            break;
        }
        case kUnescaped: unescaped = kUnescapedBytes; break;
        case kEndData: ended = true; break;
        // any other byte after the escape is written as data (derived)
        default: data(command); break;
        }
    }
    d.setWriting(false);
    // done when the last cell has passed under the head
    const uint32_t ring = ringCells();
    const Tick passes = ring ? Tick(revolutionTicks() * w.count / ring) : 0;
    const unsigned generation = generation_;
    machine_.scheduler().scheduleAfter(passes, [this, generation, format, underrun] {
        if (generation != generation_) return;
        serialValid_ = false;
        if (underrun) {
            fail(kErrorUnderrun);
        } else if (format) {
            ++sectorsWritten_;
            field_ = Field::Hunt;
            raise(kSectorsDone);
        } else {
            sectorEnded();
        }
        scheduleEngine(Tick(kCatchUpMicroseconds) * microsecond());
    }, "SWIM III write");
}

// --- registers ---

void Swim3::writeMode(uint8_t bits, bool ones) {
    const uint8_t before = mode_;
    mode_ = ones ? uint8_t(mode_ | bits) : uint8_t(mode_ & ~bits);
    catchUp();
    drive1_.setEnabled((mode_ & kModeEnable1) != 0);
    drive2_.setEnabled((mode_ & kModeEnable2) != 0);
    if ((mode_ & kModeGo) && !(before & kModeGo)) startEngine();
    if (!(mode_ & kModeGo) && (before & kModeGo)) stopEngine();
    if ((mode_ & kModeGoStep) && !(before & kModeGoStep)) {
        if (step_ == 0) raise(kStepDone);  // nothing to step: done at once
        else stepEvent();
    }
    if (!(mode_ & kModeGoStep)) cancelStepping();
    updateInterrupt();
}

uint8_t Swim3::handshake() {
    uint8_t v = 0;
    // rddata and sense are the one drive line (page 8)
    if (currentDrive().sense(driveRegisterAddress())) v |= kHandshakeRdData | kHandshakeSense;
    if (error_ != 0) v |= kHandshakeError;
    // the fifo is the dma channel's: empty in either direction to the processor
    if (mode_ & kModeWrite) v |= kHandshakeTwoBytes;
    return v;
}

void Swim3::notDescribed(BusCycle& c, unsigned reg, bool write) {
    char what[96];
    std::snprintf(what, sizeof what, "%s register $%X (a %s the ERS does not describe)", name_.c_str(), reg,
                  write ? "write" : "read");
    if (notBuilt_) notBuilt_(what);
    if (write) c.completeWrite();
    else c.completeRead(0);
}

void Swim3::read(BusCycle& c, unsigned reg) {
    switch (reg) {
    case kError: {
        // cleared on read (page 6)
        const uint8_t v = error_;
        error_ = 0;
        c.completeRead(v);
        return;
    }
    // the ers names no read; apple's InitSWIMChip reads the lines back to find the chip
    case kPhase: c.completeRead(phase_); return;
    case kSetup: c.completeRead(setup_); return;
    case kModeZeroes: c.completeRead(mode_); return;  // the read mode register
    case kModeOnes: c.completeRead(handshake()); return;
    case kInterrupt: {
        // cleared by read (page 9)
        const uint8_t v = flags_;
        flags_ = 0;
        updateInterrupt();
        c.completeRead(v);
        return;
    }
    // the count as it decrements (page 6); readable in Grand Central's swim3 map
    case kTimer: c.completeRead(timerCount()); return;
    case kCurrentTrack: c.completeRead(track_); return;
    case kCurrentSector: c.completeRead(sector_); return;
    // "when read back it contains the format byte" (page 10)
    case kGap: c.completeRead(format_); return;
    // both read back as written, as apple's driver needs (derived)
    case kFirstSector: c.completeRead(firstSector_); return;
    case kInterruptMask: c.completeRead(mask_); return;
    // "the number of untransferred sectors will be retained here" (page 10)
    case kSectorsToTransfer: c.completeRead(sectorsToTransfer_); return;
    case kData:
        if (notBuilt_) notBuilt_("the SWIM III's FIFO by the processor");
        c.completeRead(0);
        return;
    default: notDescribed(c, reg, false); return;
    }
}

void Swim3::write(BusCycle& c, unsigned reg, uint8_t v) {
    switch (reg) {
    case kTimer: loadTimer(v); break;
    case kParameter: parameter_ = v; break;
    case kPhase: writePhase(v); break;
    case kSetup: setup_ = v; break;
    case kModeZeroes: writeMode(v, false); break;
    case kModeOnes: writeMode(v, true); break;
    case kStep: step_ = v; break;
    case kGap: gap_ = v; break;
    case kFirstSector: firstSector_ = v; following_ = false; break;
    case kSectorsToTransfer: sectorsToTransfer_ = v; following_ = false; break;
    case kInterruptMask:
        mask_ = v;
        updateInterrupt();
        break;
    case kData:
        if (notBuilt_) notBuilt_("the SWIM III's FIFO by the processor");
        break;
    default: notDescribed(c, reg, true); return;
    }
    c.completeWrite();
}

void Swim3::access(BusCycle& c, Address a) {
    if (c.kind == AccessKind::InterruptAck) return;
    const unsigned reg = unsigned(a >> shift_) & (kRegisters - 1);
    catchUp();
    if (c.kind == AccessKind::Write) write(c, reg, uint8_t(c.data));
    else read(c, reg);
    // the phase lines, the drive enables and a read of the flags all bear on it
    watchSense();
}

}  // namespace happymac
