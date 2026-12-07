// ata_disk.hpp - an ata (ide) hard disk drive
// references: ATA-1, ASC X3T10 791D rev 4c (1994); PowerBook 150 Developer Note

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "happymac/media/disk_image.hpp"

namespace happymac {

// an ata drive: task file, pio protocols, intrq, resets, commands
// media work is instant; write/read long and format track abort
class AtaDisk {
public:
    static constexpr unsigned kSectorBytes = DiskImage::kBlockSize;

    // what identify drive reports (table 11)
    struct Identity {
        std::string model;  // words 27-46, left justified, space padded
        std::string firmware;  // words 23-26, the same
        std::string serial;  // words 10-19, right justified, space padded
        uint16_t configuration = 0; ///< word 0
        uint16_t cylinders = 0;   ///< word 1, the default translation
        uint16_t heads = 0;       ///< word 3
        uint16_t sectorsPerTrack = 0; ///< word 6
        uint16_t bufferType = 0;  ///< word 20
        uint16_t bufferSectors = 0; ///< word 21
        uint8_t multipleMax = 0;  // word 47 bits 7-0; 0 = no multiple
        bool lba = false;         ///< word 49 bit 9
        uint8_t pioMode = 0;      ///< word 51 bits 15-8
    };

    // status bits (7.2.13)
    static constexpr uint8_t kBsy = 0x80, kDrdy = 0x40, kDwf = 0x20, kDsc = 0x10,
                             kDrq = 0x08, kCorr = 0x04, kIdx = 0x02, kErr = 0x01;
    // error bits (7.2.9)
    static constexpr uint8_t kAbrt = 0x04, kIdnf = 0x10;
    // device control bits (7.2.6)
    static constexpr uint8_t kSrst = 0x04, kNien = 0x02;
    // drive/head bits (7.2.8)
    static constexpr uint8_t kLbaBit = 0x40, kDrvBit = 0x10;

    // command block registers by DA (table 6)
    enum Register : unsigned {
        kData = 0, kError = 1, kSectorCount = 2, kSectorNumber = 3,
        kCylinderLow = 4, kCylinderHigh = 5, kDriveHead = 6, kStatus = 7,
    };
    // control block: DA 6 and 7
    enum ControlRegister : unsigned { kAlternateStatus = 6, kDriveAddress = 7 };

    AtaDisk(std::string name, std::vector<uint8_t> blocks, Identity identity)
        : name_(std::move(name)), blocks_(std::move(blocks)), id_(std::move(identity)) {
        hardwareReset();
    }

    const std::string& name() const { return name_; }
    const std::vector<uint8_t>& blocks() const { return blocks_; }
    size_t blockCount() const { return blocks_.size() / kSectorBytes; }
    const Identity& identity() const { return id_; }
    // sectors written since loading
    unsigned long long writes() const { return writes_; }

    // INTRQ: pending, selected and nIEN clear (6.3.10)
    void onInterrupt(std::function<void(bool)> f) { interruptChanged_ = std::move(f); updateInterrupt(); }
    bool interruptAsserted() const {
        return powered_ && pending_ && !(control_ & kNien) && selected();
    }

    // unpowered drives nothing; power on resets (8.1)
    void setPowered(bool on) {
        if (on == powered_) return;
        powered_ = on;
        if (on) hardwareReset();
        updateInterrupt();
    }
    bool powered() const { return powered_; }

    // RESET- held low resets the drive (6.3.14)
    void setResetLine(bool asserted) {
        if (asserted == resetHeld_) return;
        resetHeld_ = asserted;
        if (!asserted && powered_) hardwareReset();
        else updateInterrupt();
    }

    // --- the interface: command and control blocks ---

    // register read on DD7-0; false when undriven
    bool readRegister(bool controlBlock, unsigned da, uint8_t& value) {
        if (!powered_ || resetHeld_) return false;
        if (controlBlock) {
            if (da == kAlternateStatus) { value = status_; return true; }
            if (da == kDriveAddress) { value = driveAddress(); return true; }
            return false;  // table 6: "data bus high imped"
        }
        // with BSY set, any read returns status (7.2.13)
        if (status_ & kBsy) { value = status_; return true; }
        switch (da) {
            case kData: {
                // a byte read still takes a whole word
                uint16_t w;
                if (!readData(w)) return false;
                value = uint8_t(w);
                return true;
            }
            case kError: value = error_; return true;
            case kSectorCount: value = sectorCount_; return true;
            case kSectorNumber: value = sectorNumber_; return true;
            case kCylinderLow: value = cylinderLow_; return true;
            case kCylinderHigh: value = cylinderHigh_; return true;
            case kDriveHead: value = driveHead_; return true;
            default:
                value = status_;
                // reading status acknowledges the interrupt
                pending_ = false;
                updateInterrupt();
                return true;
        }
    }

    void writeRegister(bool controlBlock, unsigned da, uint8_t value) {
        if (!powered_ || resetHeld_) return;
        if (controlBlock) {
            if (da == kAlternateStatus) writeDeviceControl(value);
            return;  // table 6: "not used"
        }
        if (status_ & kBsy) return;  // no command block writes while busy
        switch (da) {
            case kData: writeData(value); return;
            case kError: features_ = value; return;
            case kSectorCount: sectorCount_ = value; return;
            case kSectorNumber: sectorNumber_ = value; return;
            case kCylinderLow: cylinderLow_ = value; return;
            case kCylinderHigh: cylinderHigh_ = value; return;
            case kDriveHead:
                driveHead_ = value;
                updateInterrupt();
                return;
            default: command(value); return;
        }
    }

    // data register: a word, or a byte after features 01h
    bool readData(uint16_t& word) {
        if (!powered_ || resetHeld_ || transfer_ != Transfer::In || !(status_ & kDrq)) return false;
        if (eightBitTransfers_) {
            word = buffer_[bufferIndex_++];
        } else {
            // the low byte is the earlier one; ascii fields swap
            word = uint16_t(buffer_[bufferIndex_] | (buffer_[bufferIndex_ + 1] << 8));
            bufferIndex_ += 2;
        }
        if (bufferIndex_ >= blockBytes_) dataInBlockDone();
        return true;
    }
    void writeData(uint16_t word) {
        if (!powered_ || resetHeld_ || transfer_ != Transfer::Out || !(status_ & kDrq)) return;
        if (eightBitTransfers_) {
            buffer_[bufferIndex_++] = uint8_t(word);
        } else {
            buffer_[bufferIndex_] = uint8_t(word);
            buffer_[bufferIndex_ + 1] = uint8_t(word >> 8);
            bufferIndex_ += 2;
        }
        if (bufferIndex_ >= blockBytes_) dataOutBlockDone();
    }

private:
    enum class Transfer { None, In, Out };
    enum class Command { None, Read, Write, Identify, ReadBuffer, WriteBuffer };

    bool selected() const { return (driveHead_ & kDrvBit) == 0; }  // a single drive is drive 0 (7.1.2)

    void updateInterrupt() {
        const bool now = interruptAsserted();
        if (now == line_) return;
        line_ = now;
        if (interruptChanged_) interruptChanged_(now);
    }
    void raise() { pending_ = true; updateInterrupt(); }

    // drive address: inverted selects; bit 7 undriven, high
    uint8_t driveAddress() const {
        uint8_t v = 0x80;
        v |= uint8_t((~driveHead_ & 0x0F) << 2);
        v |= 0x40;  // nWTG: no write in progress
        v |= selected() ? 0x02 : 0x01;  // nDS0 low while drive 0 is selected
        return v;
    }

    void writeDeviceControl(uint8_t value) {
        const bool wasReset = control_ & kSrst;
        control_ = value;
        if (value & kSrst) {
            // SRST sets BSY and negates INTRQ (8.1)
            status_ = kBsy;
            pending_ = false;
            transfer_ = Transfer::None;
        } else if (wasReset) {
            softwareReset();
        }
        updateInterrupt();
    }

    // reset defaults; no interrupt on completion
    void loadDefaults() {
        error_ = 0x01;  // diagnostic 01h, no error (table 10)
        sectorCount_ = 0x01;
        sectorNumber_ = 0x01;
        cylinderLow_ = cylinderHigh_ = 0;
        driveHead_ = 0;
        status_ = kDrdy | kDsc;
        transfer_ = Transfer::None;
        pending_ = false;
    }
    void hardwareReset() {
        // hardware reset restores translation, multiple and features
        heads_ = id_.heads;
        sectorsPerTrack_ = id_.sectorsPerTrack;
        multiple_ = 0;
        eightBitTransfers_ = false;
        keepFeaturesOnSoftReset_ = false;
        control_ = 0;
        loadDefaults();
        updateInterrupt();
    }
    void softwareReset() {
        // software reset keeps them only after 66h
        if (!keepFeaturesOnSoftReset_) {
            multiple_ = 0;
            eightBitTransfers_ = false;
        }
        loadDefaults();
    }

    // --- addressing (7.1.2) ---
    bool currentAddress(uint32_t& lba) const {
        if (driveHead_ & kLbaBit) {
            lba = uint32_t(sectorNumber_) | (uint32_t(cylinderLow_) << 8) |
                  (uint32_t(cylinderHigh_) << 16) | (uint32_t(driveHead_ & 0x0F) << 24);
        } else {
            const uint32_t cylinder = uint32_t(cylinderLow_) | (uint32_t(cylinderHigh_) << 8);
            const uint32_t head = driveHead_ & 0x0F;
            if (sectorNumber_ == 0 || sectorNumber_ > sectorsPerTrack_ || head >= heads_) return false;
            // chs to lba, 7.1.2
            lba = (cylinder * heads_ + head) * sectorsPerTrack_ + (sectorNumber_ - 1u);
        }
        return lba < blockCount();
    }
    // the block ends on the last sector done
    void setAddress(uint32_t lba) {
        if (driveHead_ & kLbaBit) {
            sectorNumber_ = uint8_t(lba);
            cylinderLow_ = uint8_t(lba >> 8);
            cylinderHigh_ = uint8_t(lba >> 16);
            driveHead_ = uint8_t((driveHead_ & 0xF0) | ((lba >> 24) & 0x0F));
        } else {
            const uint32_t perCylinder = uint32_t(heads_) * sectorsPerTrack_;
            const uint32_t cylinder = lba / perCylinder;
            const uint32_t rest = lba % perCylinder;
            cylinderLow_ = uint8_t(cylinder);
            cylinderHigh_ = uint8_t(cylinder >> 8);
            driveHead_ = uint8_t((driveHead_ & 0xF0) | (rest / sectorsPerTrack_));
            sectorNumber_ = uint8_t(rest % sectorsPerTrack_ + 1u);
        }
    }

    // --- commands (clause 9) ---
    void command(uint8_t code) {
        // writing a command negates INTRQ
        pending_ = false;
        updateInterrupt();
        error_ = 0;
        status_ = uint8_t((status_ & ~(kErr | kDrq)) | kBsy);
        transfer_ = Transfer::None;
        const uint8_t high = code & 0xF0;
        if (high == 0x10) return recalibrate();
        if (high == 0x70) return seek();
        switch (code) {
            case 0x20: case 0x21: return startRead(false);
            case 0x30: case 0x31: return startWrite(false);
            case 0xC4: return startRead(true);
            case 0xC5: return startWrite(true);
            case 0x40: case 0x41: return readVerify();
            case 0x90: return executeDiagnostic();
            case 0x91: return initializeParameters();
            case 0xC6: return setMultiple();
            case 0xEC: return identify();
            case 0xE4: return readBuffer();
            case 0xE8: return writeBuffer();
            case 0xEF: return setFeatures();
            case 0xE0: case 0x94: case 0xE1: case 0x95:   // standby / idle immediate
            case 0xE2: case 0x96: case 0xE3: case 0x97:   // standby / idle
                return finish();
            case 0xE5: case 0x98:
                // idle sets the sector count to FFh (9.4)
                sectorCount_ = 0xFF;
                return finish();
            case 0xE6: case 0x99:
                // sleep: inactive until a reset (9.24)
                return finish();
            default:
                return abort();
        }
    }

    void finish(uint8_t extra = 0) {
        status_ = uint8_t((kDrdy | kDsc | extra) & ~kBsy);
        raise();
    }
    void abort() {
        error_ = kAbrt;
        status_ = kDrdy | kDsc | kErr;
        raise();
    }
    void idNotFound() {
        error_ = kIdnf;
        status_ = kDrdy | kDsc | kErr;
        raise();
    }

    void recalibrate() {
        cylinderLow_ = cylinderHigh_ = 0;
        finish();
    }
    void seek() {
        uint32_t lba;
        if (!currentAddress(lba)) return idNotFound();
        finish();
    }
    void executeDiagnostic() {
        // no drive 1: drive 0's own results (9.7)
        loadDefaults();
        finish();
    }
    void initializeParameters() {
        // initialize parameters, unchecked (9.12)
        sectorsPerTrack_ = sectorCount_;
        heads_ = uint16_t((driveHead_ & 0x0F) + 1u);
        status_ = kDrdy | kDsc;
        raise();
    }
    void setMultiple() {
        // 0 disables; an unsupported size aborts (9.23)
        const unsigned n = sectorCount_;
        if (n == 0) { multiple_ = 0; return finish(); }
        if (id_.multipleMax == 0 || n > id_.multipleMax || (n & (n - 1u)) != 0) {
            multiple_ = 0;
            return abort();
        }
        multiple_ = n;
        finish();
    }
    void setFeatures() {
        switch (features_) {
            case 0x01: eightBitTransfers_ = true; return finish();
            case 0x81: eightBitTransfers_ = false; return finish();
            case 0x66: keepFeaturesOnSoftReset_ = true; return finish();
            case 0xCC: keepFeaturesOnSoftReset_ = false; return finish();
            case 0x55: case 0xAA: return finish();  // look-ahead: nothing to cache
            case 0x03:
                // block transfer and pio modes; no dma here
                if ((sectorCount_ & 0xF8) == 0 || (sectorCount_ & 0xF8) == 0x08) return finish();
                return abort();
            default:
                // anything else aborts
                return abort();
        }
    }

    unsigned sectorsRequested() const { return sectorCount_ ? sectorCount_ : 256u; }

    void startRead(bool multipleCommand) {
        if (multipleCommand && multiple_ == 0) return abort();   // 9.17
        uint32_t lba;
        if (!currentAddress(lba)) return idNotFound();
        command_ = Command::Read;
        lba_ = lba;
        remaining_ = sectorsRequested();
        perBlock_ = multipleCommand ? multiple_ : 1u;
        nextDataInBlock();
    }
    void startWrite(bool multipleCommand) {
        if (multipleCommand && multiple_ == 0) return abort();   // 9.30
        uint32_t lba;
        if (!currentAddress(lba)) return idNotFound();
        command_ = Command::Write;
        lba_ = lba;
        remaining_ = sectorsRequested();
        perBlock_ = multipleCommand ? multiple_ : 1u;
        // first write block: DRQ, no interrupt (10.2)
        beginDataOutBlock(false);
    }
    void readVerify() {
        uint32_t lba;
        if (!currentAddress(lba)) return idNotFound();
        unsigned n = sectorsRequested();
        uint32_t last = lba;
        while (n) {
            if (lba >= blockCount()) {
                sectorCount_ = uint8_t(n);
                return idNotFound();
            }
            last = lba++;
            --n;
        }
        sectorCount_ = 0;
        setAddress(last);
        finish();
    }

    // DRQ, BSY clear, then INTRQ (10.1)
    void nextDataInBlock() {
        const unsigned n = remaining_ < perBlock_ ? remaining_ : perBlock_;
        if (lba_ + n > blockCount()) {
            // sectors past the end are not found
            if (lba_ >= blockCount()) {
                sectorCount_ = uint8_t(remaining_);
                return idNotFound();
            }
        }
        const unsigned fit = unsigned(std::min<uint64_t>(n, blockCount() - lba_));
        blockBytes_ = fit * kSectorBytes;
        if (buffer_.size() < blockBytes_) buffer_.resize(blockBytes_);
        std::memcpy(buffer_.data(), blocks_.data() + size_t(lba_) * kSectorBytes, blockBytes_);
        bufferIndex_ = 0;
        blockSectors_ = fit;
        transfer_ = Transfer::In;
        status_ = kDrdy | kDsc | kDrq;
        raise();
    }
    void dataInBlockDone() {
        if (command_ != Command::Read) {
            transfer_ = Transfer::None;
            status_ = kDrdy | kDsc;
            return;
        }
        lba_ += blockSectors_;
        remaining_ -= blockSectors_;
        sectorCount_ = uint8_t(remaining_);
        setAddress(lba_ - 1u);
        if (remaining_ == 0) {
            transfer_ = Transfer::None;
            status_ = kDrdy | kDsc;
            return;
        }
        status_ = kDrdy | kDsc | kBsy;
        nextDataInBlock();
    }

    void beginDataOutBlock(bool interrupt) {
        const unsigned n = remaining_ < perBlock_ ? remaining_ : perBlock_;
        blockBytes_ = n * kSectorBytes;
        blockSectors_ = n;
        if (buffer_.size() < blockBytes_) buffer_.resize(blockBytes_);
        bufferIndex_ = 0;
        transfer_ = Transfer::Out;
        status_ = kDrdy | kDsc | kDrq;
        if (interrupt) raise();
    }
    void dataOutBlockDone() {
        transfer_ = Transfer::None;
        if (command_ == Command::WriteBuffer) {
            status_ = kDrdy | kDsc;
            raise();
            return;
        }
        // BSY while writing, then INTRQ; DRQ if more (10.2)
        for (unsigned i = 0; i < blockSectors_; ++i) {
            if (lba_ >= blockCount()) {
                sectorCount_ = uint8_t(remaining_);
                return idNotFound();
            }
            std::memcpy(blocks_.data() + size_t(lba_) * kSectorBytes,
                        buffer_.data() + size_t(i) * kSectorBytes, kSectorBytes);
            ++lba_;
            --remaining_;
            ++writes_;
        }
        sectorCount_ = uint8_t(remaining_);
        setAddress(lba_ - 1u);
        if (remaining_ == 0) {
            status_ = kDrdy | kDsc;
            raise();
            return;
        }
        beginDataOutBlock(true);
    }

    void identify() {
        command_ = Command::Identify;
        std::array<uint16_t, 256> w{};
        const uint32_t capacity = uint32_t(blockCount());
        w[0] = id_.configuration;
        w[1] = id_.cylinders;
        w[3] = id_.heads;
        w[6] = id_.sectorsPerTrack;
        putString(w, 10, 10, id_.serial, true);
        w[20] = id_.bufferType;
        w[21] = id_.bufferSectors;
        putString(w, 23, 4, id_.firmware, false);
        putString(w, 27, 20, id_.model, false);
        w[47] = id_.multipleMax;
        w[49] = id_.lba ? uint16_t(1u << 9) : 0u;
        w[51] = uint16_t(id_.pioMode << 8);
        // words 54-58 are valid
        w[53] = 1;
        const uint32_t current = uint32_t(cylindersFor(heads_, sectorsPerTrack_)) * heads_ * sectorsPerTrack_;
        w[54] = uint16_t(cylindersFor(heads_, sectorsPerTrack_));
        w[55] = heads_;
        w[56] = sectorsPerTrack_;
        w[57] = uint16_t(current);
        w[58] = uint16_t(current >> 16);
        w[59] = multiple_ ? uint16_t(0x0100u | multiple_) : 0u;
        if (id_.lba) {
            w[60] = uint16_t(capacity);
            w[61] = uint16_t(capacity >> 16);
        }
        blockBytes_ = kSectorBytes;
        if (buffer_.size() < blockBytes_) buffer_.resize(blockBytes_);
        for (unsigned i = 0; i < 256; ++i) {
            buffer_[2 * i] = uint8_t(w[i]);
            buffer_[2 * i + 1] = uint8_t(w[i] >> 8);
        }
        bufferIndex_ = 0;
        transfer_ = Transfer::In;
        status_ = kDrdy | kDsc | kDrq;
        raise();
    }
    uint32_t cylindersFor(unsigned heads, unsigned sectors) const {
        if (heads == 0 || sectors == 0) return 0;
        const uint64_t c = blockCount() / (uint64_t(heads) * sectors);
        return uint32_t(c > 0xFFFF ? 0xFFFF : c);
    }
    // two characters a word, the first in DD15-8
    static void putString(std::array<uint16_t, 256>& w, unsigned first, unsigned words,
                          const std::string& s, bool rightJustified) {
        std::string field(words * 2, ' ');
        const std::string t = s.substr(0, words * 2);
        if (rightJustified) field.replace(field.size() - t.size(), t.size(), t);
        else field.replace(0, t.size(), t);
        for (unsigned i = 0; i < words; ++i)
            w[first + i] = uint16_t((uint8_t(field[2 * i]) << 8) | uint8_t(field[2 * i + 1]));
    }

    void readBuffer() {
        command_ = Command::ReadBuffer;
        blockBytes_ = kSectorBytes;
        if (buffer_.size() < blockBytes_) buffer_.resize(blockBytes_);
        bufferIndex_ = 0;
        transfer_ = Transfer::In;
        status_ = kDrdy | kDsc | kDrq;
        raise();
    }
    void writeBuffer() {
        command_ = Command::WriteBuffer;
        blockBytes_ = kSectorBytes;
        if (buffer_.size() < blockBytes_) buffer_.resize(blockBytes_);
        bufferIndex_ = 0;
        transfer_ = Transfer::Out;
        status_ = kDrdy | kDsc | kDrq;
    }

    std::string name_;
    std::vector<uint8_t> blocks_;
    Identity id_;
    std::function<void(bool)> interruptChanged_;

    bool powered_ = true;
    bool resetHeld_ = false;
    bool pending_ = false;
    bool line_ = false;

    uint8_t features_ = 0, error_ = 0x01, sectorCount_ = 1, sectorNumber_ = 1;
    uint8_t cylinderLow_ = 0, cylinderHigh_ = 0, driveHead_ = 0;
    uint8_t status_ = 0, control_ = 0;

    uint16_t heads_ = 0, sectorsPerTrack_ = 0;
    unsigned multiple_ = 0;
    bool eightBitTransfers_ = false;
    bool keepFeaturesOnSoftReset_ = false;

    Transfer transfer_ = Transfer::None;
    Command command_ = Command::None;
    std::vector<uint8_t> buffer_ = std::vector<uint8_t>(kSectorBytes, 0);
    size_t bufferIndex_ = 0, blockBytes_ = 0;
    unsigned blockSectors_ = 0, perBlock_ = 1, remaining_ = 0;
    uint32_t lba_ = 0;
    unsigned long long writes_ = 0;
};

}  // namespace happymac
