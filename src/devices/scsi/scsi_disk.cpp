// scsi_disk.cpp - a scsi hard disk
// references: NCR 5380 Design Manual SP-1051; Inside Macintosh: Devices ch. 3; Quantum ProDrive 40S/80S Product Manual

#include "happymac/devices/scsi/scsi_disk.hpp"

#include <algorithm>

#include "happymac/media/disk_image.hpp"
#include "happymac/core/log.hpp"

#include <cstdio>
#include <cstring>

namespace happymac {

namespace {

// command opcodes
enum Opcode : uint8_t {
    kTestUnitReady = 0x00,
    kRequestSense = 0x03,
    kFormatUnit = 0x04,
    kRead6 = 0x08,
    kWrite6 = 0x0A,
    kInquiry = 0x12,
    kModeSelect6 = 0x15,
    kModeSense6 = 0x1A,
    kStartStopUnit = 0x1B,
    kReadCapacity = 0x25,
    kRead10 = 0x28,
    kWrite10 = 0x2A,
    kVerify10 = 0x2F,
    kWriteBuffer = 0x3B,
    kReadBuffer = 0x3C,
};

// buffer modes (5.11.23-24): header and data, or data alone
constexpr uint8_t kBufferCombined = 0x00;
constexpr uint8_t kBufferData = 0x02;

// a defect zone, six tracks (5.11.10.5)
constexpr uint8_t kTracksPerZone = 6;

enum SenseKey : uint8_t {
    kNoSense = 0x00,
    kNotReady = 0x02,
    kIllegalRequest = 0x05,
    kMiscompare = 0x0E,
};

// "25 Invalid LUN" (prodrive table 5-12)
constexpr uint8_t kAscInvalidLun = 0x25;

// apple's vendor mode page
constexpr uint8_t kApplePage = 0x30;
constexpr const char* kApplePageText = "APPLE COMPUTER, INC   ";

// not ready, B1: not up to speed; B2: waiting for a start command
constexpr uint8_t kAscNotUpToSpeed = 0xB1;
constexpr uint8_t kAscWaitingForStart = 0xB2;

// commands run while not ready (5.11.1)
bool runsWhileStopped(uint8_t opcode) {
    return opcode == kRequestSense || opcode == kInquiry ||
           opcode == kStartStopUnit || opcode == kModeSense6 ||
           opcode == kModeSelect6 || opcode == kReadBuffer ||
           opcode == kWriteBuffer;
}

}  // namespace

ScsiDisk::ScsiDisk(std::string name, unsigned id, std::vector<uint8_t> image)
    : name_(std::move(name)), id_(id), image_(std::move(image)) {}

ScsiDisk ScsiDisk::blank(std::string name, unsigned id, size_t blocks) {
    return ScsiDisk(std::move(name), id,
                    std::vector<uint8_t>(blocks * kBlockSize, 0));
}

std::optional<ScsiDisk> ScsiDisk::load(std::string name, unsigned id,
                                       const std::string& path,
                                       std::string* why) {
    // DiskImage turns the file into blocks
    auto image = DiskImage::load(path, why);
    if (!image) return std::nullopt;
    ScsiDisk disk(std::move(name), id, image->take());
    disk.format_ = image->format();
    return disk;
}

bool ScsiDisk::save(const std::string& path, std::string* why) const {
    const DiskImage image = DiskImage::fromBlocks(image_, format_);
    return image.save(path, format_, why);
}

void ScsiDisk::setIdentity(const std::string& vendor,
                           const std::string& product) {
    vendor_ = vendor;
    product_ = product;
    vendor_.resize(8, ' ');
    product_.resize(16, ' ');
}

void ScsiDisk::reset() {
    phase_ = Phase::BusFree;
    selectionSeen_ = false;
    lastAck_ = false;
    command_.clear();
    transfer_.clear();
    transferIndex_ = 0;
    expected_ = 0;
    outgoing_ = Outgoing::Blocks;
    reqAfterAck_ = false;
    freeAfterAck_ = false;
    phaseAfterAck_ = false;
    pendingReq_ = false;
    ++waitGeneration_;
    blockReady_.clear();
    status_ = 0;
    senseKey_ = kNoSense;
    senseCode_ = 0;
    identifiedLun_ = -1;
}

unsigned ScsiDisk::addressedUnit() const {
    if (identifiedLun_ >= 0) return unsigned(identifiedLun_);
    return command_.size() > 1 ? unsigned(command_[1] >> 5) : 0u;
}

void ScsiDisk::powerDown(ScsiBus& bus) {
    if (!powered_) return;
    powered_ = false;
    // power off releases what it drove
    if (phase_ != Phase::BusFree) {
        bus.targetDriveData(0, false);
        bus.targetDrivePhase(false, false, false);
        bus.targetDriveReq(false);
        bus.targetDriveBsy(false);
    }
    reset();
    bus.settle();
}

void ScsiDisk::powerUp(unsigned id, double seconds) {
    if (powered_) return;
    reset();
    id_ = id;
    powered_ = true;
    poweredAt_ = seconds;
    // auto-start: no shorting plug (5.11.14)
    stopped_ = false;
}

bool ScsiDisk::upToSpeed(const ScsiBus& bus) const {
    if (instantReady_ || !mechanical_ || !bus.timed()) return true;
    return bus.seconds() >= poweredAt_ + spinUpSeconds_;
}

bool ScsiDisk::controllerUp(const ScsiBus& bus) const {
    if (instantReady_ || !mechanical_ || !bus.timed()) return true;
    return bus.seconds() >= poweredAt_ + kControllerUpSeconds;
}

// --- bus reactions ---

void ScsiDisk::busChanged(ScsiBus& bus) {
    if (!powered_) return;
    if (bus.rst()) { reset(); return; }

    if (phase_ == Phase::BusFree) {
        // only our own id bit counts
        const bool addressed = (bus.data() & (1u << id_)) != 0;
        // the controller answers nothing until it is up
        const bool early = bus.sel() && addressed && !controllerUp(bus);
        if (early && !earlySelection_) ++earlySelections_;
        earlySelection_ = early;
        if (early) return;
        if (bus.sel() && addressed && !selectionSeen_) {
            selectionSeen_ = true;
            identifiedLun_ = -1;      // a new selection names its own unit
            phase_ = Phase::Selected;
            resume_ = Phase::Command;
            resumeData_ = false;
            bus.targetDriveBsy(true);   // BSY answers the selection
        }
        return;
    }

    if (phase_ == Phase::Selected) {
        // SEL dropped: we own the bus; ATN first to message out
        if (!bus.sel()) enterPhase(bus, bus.atn() ? Phase::MessageOut : Phase::Command);
        return;
    }

    // each byte an interlocked REQ/ACK handshake
    const bool ack = bus.ack();
    const bool rising = ack && !lastAck_;
    const bool falling = !ack && lastAck_;
    lastAck_ = ack;

    if (falling) {
        // ACK false to REQ true: the next byte may go
        if (phaseAfterAck_) {
            phaseAfterAck_ = false;
            enterPhase(bus, nextPhase_);
            return;
        }
        if (freeAfterAck_) {
            freeAfterAck_ = false;
            enterPhase(bus, Phase::BusFree);
            return;
        }
        if (reqAfterAck_) {
            reqAfterAck_ = false;
            scheduleRequest(bus);
        }
        return;
    }
    if (rising && !bus.req()) ++overruns_;
    if (!rising || !bus.req()) return;

    if (phase_ == Phase::Command || phase_ == Phase::DataOut || phase_ == Phase::MessageOut)
        acceptByte(bus, bus.data());
    else
        byteTaken(bus);
}

void ScsiDisk::enterPhase(ScsiBus& bus, Phase phase) {
    // no phase change while ACK is held (10.5.1)
    const auto inTransfer = [](Phase p) {
        return p == Phase::Command || p == Phase::DataIn || p == Phase::DataOut ||
               p == Phase::Status || p == Phase::MessageIn || p == Phase::MessageOut;
    };
    if (bus.ack() && inTransfer(phase_) && inTransfer(phase)) {
        phaseAfterAck_ = true;
        nextPhase_ = phase;
        pendingReq_ = false;
        return;
    }
    if (Log::debugEnabled() && phase != phase_) {
        char detail[64];
        std::snprintf(detail, sizeof detail, "phase %d -> %d", int(phase_),
                      int(phase));
        Log::debug("scsi", detail);
    }
    phase_ = phase;
    transferIndex_ = phase == Phase::DataIn && resumeData_ ? resumeIndex_ : 0;
    if (phase != Phase::MessageOut) resumeData_ = false;
    // a request for the old phase is dropped
    pendingReq_ = false;
    switch (phase) {
        case Phase::Command:
            command_.clear();
            bus.targetDrivePhase(false, true, false);    // C/D
            break;
        case Phase::DataIn:
            bus.targetDrivePhase(false, false, true);    // I/O
            break;
        case Phase::DataOut:
            bus.targetDrivePhase(false, false, false);
            break;
        case Phase::Status:
            bus.targetDrivePhase(false, true, true);     // C/D + I/O
            break;
        case Phase::MessageIn:
            bus.targetDrivePhase(true, true, true);      // MSG + C/D + I/O
            break;
        case Phase::MessageOut:
            messages_.clear();
            bus.targetDrivePhase(true, true, false);     // MSG + C/D
            break;
        case Phase::BusFree:
            // release everything: bus free
            bus.targetDriveReq(false);
            reqAfterAck_ = false;
            bus.targetDriveData(0, false);
            bus.targetDrivePhase(false, false, false);
            bus.targetDriveBsy(false);
            selectionSeen_ = false;
            return;
        case Phase::Selected:
            return;
    }
    present(bus);
}

void ScsiDisk::requestByte(ScsiBus& bus) {
    // REQ waits for ACK to drop
    if (bus.ack()) {
        reqAfterAck_ = true;
        return;
    }
    reqAfterAck_ = false;
    pendingReq_ = false;
    bus.targetDriveReq(true);
}

void ScsiDisk::scheduleRequest(ScsiBus& bus) {
    // the byte goes after the byte time, if still wanted
    pendingReq_ = true;
    ScsiBus* cable = &bus;
    // a block boundary costs the medium
    const bool crossing = transferIndex_ != 0 &&
                          (transferIndex_ % kBlockSize) == 0 &&
                          transferIndex_ < transfer_.size();
    const bool producing = phase_ == Phase::DataIn || phase_ == Phase::Status ||
                           phase_ == Phase::MessageIn;
    // writes never wait: the drive buffers them
    const unsigned wait = !producing ? ScsiBus::kWriteGapInBytes
                        : crossing   ? ScsiBus::kBlockGapInBytes
                                     : ScsiBus::kReadGapInBytes;
    const uint64_t generation = waitGeneration_;
    auto raise = [this, cable, generation] {
        if (!pendingReq_ || generation != waitGeneration_) return;
        if (cable->ack()) { reqAfterAck_ = true; return; }
        pendingReq_ = false;
        cable->targetDriveReq(true);
        cable->settle();
    };
    // a block not yet off the medium: the next REQ waits for it
    if (crossing && phase_ == Phase::DataIn) {
        const size_t block = transferIndex_ / kBlockSize;
        // the block before has left the buffer, which makes room in the ring
        if (mechanical_ && bus.timed() && block < blockReady_.size())
            mechanism_.taken(block - 1, bus.seconds(), blockReady_);
        if (block < blockReady_.size() && bus.timed() &&
            blockReady_[block] > bus.seconds()) {
            bus.at(blockReady_[block], raise);
            return;
        }
    }
    if (!bus.after(wait, raise))
        requestByte(bus);
}

void ScsiDisk::enterPhaseAt(ScsiBus& bus, Phase phase, double when) {
    if (!bus.timed() || when <= bus.seconds()) {
        enterPhase(bus, phase);
        return;
    }
    const uint64_t generation = ++waitGeneration_;
    ScsiBus* cable = &bus;
    bus.at(when, [this, cable, phase, generation] {
        if (generation != waitGeneration_) return;
        enterPhase(*cable, phase);
        cable->settle();
    });
}

void ScsiDisk::present(ScsiBus& bus) {
    switch (phase_) {
        case Phase::Command:
        case Phase::DataOut:
        case Phase::MessageOut:
            bus.targetDriveData(0, false);   // the initiator drives outward
            requestByte(bus);
            return;
        case Phase::DataIn:
            if (transferIndex_ >= transfer_.size()) {
                enterPhase(bus, Phase::Status);
                return;
            }
            bus.targetDriveData(transfer_[transferIndex_], true);
            requestByte(bus);
            return;
        case Phase::Status:
            bus.targetDriveData(status_, true);
            requestByte(bus);
            return;
        case Phase::MessageIn:
            // command complete
            bus.targetDriveData(0x00, true);
            requestByte(bus);
            return;
        default:
            return;
    }
}

void ScsiDisk::acceptByte(ScsiBus& bus, uint8_t value) {
    if (Log::debugEnabled()) {
        char detail[64];
        std::snprintf(detail, sizeof detail, "phase %d took $%02X",
                      int(phase_), value);
        Log::debug("scsi", detail);
    }
    bus.targetDriveReq(false);
    if (phase_ == Phase::MessageOut) {
        // ATN stays while more message follows
        messages_.push_back(value);
        // an extended message (sdtr, wdtr) follows the identify
        if (messages_.size() == 2 && messages_[0] & 0x80u && value == 0x01u) ++extendedMessages_;
        if (value == kMessageAbort) { enterPhase(bus, Phase::BusFree); return; }
        if (value == kMessageBusDeviceReset) {
            enterPhase(bus, Phase::BusFree);
            reset();
            return;
        }
        // IDENTIFY: lun in bits 2-0
        if (value & 0x80u) {
            identifiedLun_ = int(value & 0x07u);
            ++identifies_;
            if (value & 0x40u) ++disconnectsAllowed_;
        }
        if (bus.atn()) present(bus);
        else enterPhase(bus, resume_);
        return;
    }
    if (phase_ == Phase::Command) {
        command_.push_back(value);
        if (command_.size() < commandLength(command_[0])) {
            present(bus);
            return;
        }
        // one log line per cdb
        if (Log::debugEnabled()) {
            std::string detail = "CDB";
            for (uint8_t b : command_) {
                char hex[8];
                std::snprintf(hex, sizeof hex, " %02X", b);
                detail += hex;
            }
            Log::debug("scsi", detail);
        }
        // one logical unit, 0 (prodrive 5.7.1.2)
        if (addressedUnit() != 0 && command_[0] != kRequestSense &&
            command_[0] != kInquiry) {
            status_ = 0x00;
            transfer_.clear();
            outgoing_ = Outgoing::Blocks;
            expected_ = 0;
            lastCommand_ = command_[0];
            ++commandCount_;
            fail(kIllegalRequest, kAscInvalidLun);
            enterPhase(bus, Phase::Status);
            return;
        }
        execute(bus);
        return;
    }
    // data out: collect, then commit
    transfer_.push_back(value);
    if (transfer_.size() < expected_) {
        present(bus);
        return;
    }
    if (outgoing_ == Outgoing::DefectHeader) {
        // defect list length; no defects to map
        const size_t length = (size_t(transfer_[2]) << 8) | transfer_[3];
        outgoing_ = Outgoing::DefectList;
        if (length) {
            expected_ = 4 + length;
            present(bus);
            return;
        }
    }
    if (outgoing_ == Outgoing::DefectList) {
        outgoing_ = Outgoing::Blocks;
        formatMedium();
        enterPhase(bus, Phase::Status);
        return;
    }
    if (outgoing_ == Outgoing::Compare) {
        // verify with bytchk compares
        outgoing_ = Outgoing::Blocks;
        const size_t offset = writeBlock_ * kBlockSize;
        if (offset + transfer_.size() > image_.size())
            fail(kIllegalRequest, 0x21);
        else if (!std::equal(transfer_.begin(), transfer_.end(),
                             image_.begin() + static_cast<long>(offset)))
            fail(kMiscompare, 0x1D);          // miscompare during verify
        enterPhase(bus, Phase::Status);
        return;
    }
    if (outgoing_ == Outgoing::Buffer) {
        // into the drive's buffer, past a combined-mode header
        outgoing_ = Outgoing::Blocks;
        const size_t header = (command_[1] & 0x07u) == kBufferCombined ? 4u : 0u;
        if (transfer_.size() > header)
            std::copy(transfer_.begin() + static_cast<long>(header), transfer_.end(),
                      buffer_.begin());
        enterPhase(bus, Phase::Status);
        return;
    }
    if (outgoing_ == Outgoing::Parameters) {
        // a mode select list
        outgoing_ = Outgoing::Blocks;
        if (!acceptModeParameters(transfer_))
            fail(kIllegalRequest, 0x26);   // invalid field in parameter list
        enterPhase(bus, Phase::Status);
        return;
    }

    const size_t offset = writeBlock_ * kBlockSize;
    if (offset + transfer_.size() <= image_.size()) {
        if (watcher_) watcher_(true, writeBlock_, transfer_);
        std::memcpy(&image_[offset], transfer_.data(), transfer_.size());
        // the image now differs from its file
        written_ = true;
        // write-through: status once the last block is on the medium
        if (mechanical_ && bus.timed()) {
            mechanism_.setBlocks(blockCount());
            enterPhaseAt(bus, Phase::Status,
                         mechanism_.write(bus.seconds(), writeBlock_,
                                          transfer_.size() / kBlockSize));
            return;
        }
    } else
        fail(kIllegalRequest, 0x21);   // logical block address out of range
    enterPhase(bus, Phase::Status);
}

void ScsiDisk::appendModePage(uint8_t page, bool changeable) {
    // the prodrive 80s's pages and defaults (5.11.10.3-6, 5.11.13.4)
    using Mechanism = ProDriveMechanism;
    std::vector<uint8_t> p;
    switch (page) {
    case 0x01:   // error recovery: retry count 8, correction span 11
        p = {0x81, 0x06, 0x00, 8, 11, 0, 0, 0};
        if (changeable) p = {0x81, 0x06, 0x7F, 0xFF, 0x0F, 0, 0, 0};
        break;
    case 0x02:   // disconnect/reconnect: full ratio 0, empty ratio ffh
        p = {0x82, 0x0A, 0x00, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0};
        if (changeable) p = {0x82, 0x0A, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0};
        break;
    case 0x03: { // format: six tracks a zone, one spare sector each
        p.assign(0x18, 0);
        p[0] = 0x83; p[1] = 0x16;
        if (changeable) { p[2] = 0xFF; p[3] = 0xFF; break; }  // tracks per zone only
        p[3] = kTracksPerZone;
        p[5] = Mechanism::kSparesPerCylinder;
        // sectors per track 0: it varies, 28 or 35
        p[12] = uint8_t(kBlockSize >> 8); p[13] = uint8_t(kBlockSize);
        p[15] = 1;                                  // interleave
        p[17] = Mechanism::kTrackSkew;
        p[19] = Mechanism::kCylinderSkew;
        p[20] = 0x80;                               // soft sectored
        break;
    }
    case 0x04: { // geometry, read only: 834 cylinders, six heads
        p.assign(0x14, 0);
        p[0] = 0x04; p[1] = 0x12;
        if (changeable) break;
        p[3] = uint8_t(Mechanism::kCylinders >> 8);
        p[4] = uint8_t(Mechanism::kCylinders);
        p[5] = Mechanism::kHeads;
        break;
    }
    case 0x37:   // discache: cache and prefetch on, 4 segments, 1-16 blocks
        p = {0xB7, 0x0E, 0x03, 4, 1, 16, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        if (changeable) p = {0xB7, 0x0E, 0x3F, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        break;
    default:
        return;
    }
    transfer_.insert(transfer_.end(), p.begin(), p.end());
}

bool ScsiDisk::acceptModeParameters(const std::vector<uint8_t>& list) {
    // only 512-byte blocks accepted
    const size_t descriptors = list.size() > 3 ? list[3] : 0;
    if (descriptors >= 8 && list.size() >= 12) {
        const size_t length = (size_t(list[9]) << 16) |
                              (size_t(list[10]) << 8) | list[11];
        if (length != 0 && length != kBlockSize) return false;
    }
    return true;
}

void ScsiDisk::formatMedium() {
    // format erases; its minutes are not modelled
    std::fill(image_.begin(), image_.end(), uint8_t(0));
    written_ = true;
}

bool ScsiDisk::answerAttention(ScsiBus& bus, Phase then) {
    // ATN is answered after a command too
    if (!bus.atn()) return false;
    resume_ = then;
    resumeData_ = then == Phase::DataIn;
    resumeIndex_ = transferIndex_;
    enterPhase(bus, Phase::MessageOut);
    return true;
}

void ScsiDisk::byteTaken(ScsiBus& bus) {
    bus.targetDriveReq(false);
    switch (phase_) {
        case Phase::DataIn:
            ++transferIndex_;
            if (answerAttention(bus, Phase::DataIn)) return;
            present(bus);
            return;
        case Phase::Status:
            if (answerAttention(bus, Phase::MessageIn)) return;
            enterPhase(bus, Phase::MessageIn);
            return;
        case Phase::MessageIn:
            // an attention now has nothing to follow
            if (answerAttention(bus, Phase::BusFree)) return;
            // bus free only once ACK drops
            if (bus.ack()) { freeAfterAck_ = true; return; }
            enterPhase(bus, Phase::BusFree);
            return;
        default:
            return;
    }
}

// --- the commands ---

unsigned ScsiDisk::commandLength(uint8_t opcode) {
    // cdb length by group: 6, 10 or 12 bytes
    switch (opcode >> 5) {
        case 0: return 6;
        case 1:
        case 2: return 10;
        case 5: return 12;
        default: return 6;
    }
}

void ScsiDisk::fail(uint8_t senseKey, uint8_t asc) {
    senseKey_ = senseKey;
    senseCode_ = asc;
    status_ = 0x02;      // CHECK CONDITION
    refused_ = command_;
    refusedKey_ = senseKey;
    refusedCode_ = asc;
    ++refusals_;
    if (!recentCommands_.empty() && recentCommands_.back().cdb == command_)
        recentCommands_.back().refused = true;
}

void ScsiDisk::execute(ScsiBus& bus) {
    status_ = 0x00;      // GOOD
    transfer_.clear();
    outgoing_ = Outgoing::Blocks;
    expected_ = 0;
    const uint8_t opcode = command_[0];
    lastCommand_ = opcode;
    ++commandCount_;
    recentCommands_.push_back({command_, false});
    if (recentCommands_.size() > kRecentDiskCommands) recentCommands_.pop_front();
    blockReady_.clear();
    mechanism_.setBlocks(blockCount());

    // commands that empty discache (prodrive appendix A)
    switch (opcode) {
        case kFormatUnit: case 0x07 /* reassign blocks */: case kInquiry:
        case kModeSelect6: case 0x1A /* mode sense */: case 0x25 /* read capacity */:
        case 0x2F /* verify */: case 0x37 /* read defect data */:
        case 0x3E /* read long */: case 0x3F /* write long */:
            mechanism_.emptyCache();
            break;
        default:
            break;
    }

    // a read's blocks, for the medium's timing
    size_t readFirst = 0, readCount = 0;
    auto readBlocks = [&](size_t first, size_t count) {
        if ((first + count) * kBlockSize > image_.size()) {
            fail(kIllegalRequest, 0x21);
            return;
        }
        readFirst = first;
        readCount = count;
        transfer_.assign(image_.begin() + static_cast<long>(first * kBlockSize),
                         image_.begin() +
                             static_cast<long>((first + count) * kBlockSize));
        if (watcher_) watcher_(false, first, transfer_);
    };

    if ((stopped_ || !upToSpeed(bus)) && !runsWhileStopped(opcode)) {
        // not ready: check condition (5.11.1)
        fail(kNotReady, stopped_ ? kAscWaitingForStart : kAscNotUpToSpeed);
        enterPhase(bus, Phase::Status);
        return;
    }

    switch (opcode) {
        case kTestUnitReady:
            break;

        case kStartStopUnit:
            // start/stop unit; a start is ready at once (5.11.14)
            stopped_ = (command_[4] & 0x01) == 0;
            break;

        case kFormatUnit: {
            // FmtData: a defect list follows
            if (command_[1] & 0x10) {
                transfer_.clear();
                expected_ = 4;
                outgoing_ = Outgoing::DefectHeader;
                enterPhase(bus, Phase::DataOut);
                return;
            }
            formatMedium();
            break;
        }

        case kRequestSense: {
            // fixed-format sense data
            transfer_.assign(18, 0);
            transfer_[0] = 0x70;              // current error, fixed format
            transfer_[2] = senseKey_;
            transfer_[7] = 10;                // additional sense length
            transfer_[12] = senseCode_;
            senseKey_ = kNoSense;
            senseCode_ = 0;
            const size_t allocated = command_[4] ? command_[4] : 18;
            if (transfer_.size() > allocated) transfer_.resize(allocated);
            break;
        }

        case kInquiry: {
            // inquiry (5.11.9.2); the first 36 bytes
            // invalid lun: device type 7FH
            transfer_.assign(36, 0);
            transfer_[0] = addressedUnit() == 0 ? 0x00 : 0x7F;
            transfer_[1] = 0x00;              // not removable
            transfer_[2] = 0x01;              // ANSI version 1
            transfer_[3] = 0x01;              // response data format 1
            transfer_[4] = 31;                // additional length
            // the identity apple's utilities check
            std::memcpy(&transfer_[8], vendor_.data(), 8);
            std::memcpy(&transfer_[16], product_.data(), 16);
            std::memcpy(&transfer_[32], kDefaultRevision, 4);
            const size_t allocated = command_[4] ? command_[4] : 36;
            if (transfer_.size() > allocated) transfer_.resize(allocated);
            break;
        }

        case kReadCapacity: {
            const uint32_t last = blockCount() ?
                static_cast<uint32_t>(blockCount() - 1) : 0;
            transfer_.assign(8, 0);
            transfer_[0] = static_cast<uint8_t>(last >> 24);
            transfer_[1] = static_cast<uint8_t>(last >> 16);
            transfer_[2] = static_cast<uint8_t>(last >> 8);
            transfer_[3] = static_cast<uint8_t>(last);
            transfer_[6] = static_cast<uint8_t>(kBlockSize >> 8);
            transfer_[7] = static_cast<uint8_t>(kBlockSize);
            break;
        }

        case kModeSense6: {
            // mode sense pages as the prodrive manual lists
            const unsigned page = command_[2] & 0x3Fu;
            // page 30H: apple's, "APPLE COMPUTER, INC"
            const bool known = (page >= 0x01 && page <= 0x04) ||
                               (page >= 0x37 && page <= 0x39) || page == 0x3F ||
                               page == kApplePage;
            constexpr unsigned kHeaderAndDescriptor = 12;
            // reserved bits set: illegal request (5.7.1)
            if ((!known && command_[4] > kHeaderAndDescriptor) ||
                (command_[1] & 0x1Fu) != 0 || command_[3] != 0) {
                fail(kIllegalRequest, 0x24);
                break;
            }
            // header and one block descriptor (table 5-28)
            transfer_.assign(12, 0);
            transfer_[0] = 11;                // sense data length, not itself
            transfer_[3] = 8;                 // block descriptor length
            transfer_[9] = static_cast<uint8_t>(kBlockSize >> 16);
            transfer_[10] = static_cast<uint8_t>(kBlockSize >> 8);
            transfer_[11] = static_cast<uint8_t>(kBlockSize);
            if (page == kApplePage) {
                transfer_.push_back(kApplePage);
                transfer_.push_back(static_cast<uint8_t>(std::strlen(kApplePageText)));
                transfer_.insert(transfer_.end(), kApplePageText,
                                 kApplePageText + std::strlen(kApplePageText));
            }
            // pc 01 reports the changeable bits, others the defaults
            const bool changeable = ((command_[2] >> 6) & 3u) == 1u;
            for (const uint8_t p : {uint8_t(0x01), uint8_t(0x02), uint8_t(0x03),
                                    uint8_t(0x04), uint8_t(0x37)})
                if (page == p || page == 0x3F) appendModePage(p, changeable);
            transfer_[0] = static_cast<uint8_t>(transfer_.size() - 1);
            // truncated to the allocation length
            if (transfer_.size() > command_[4]) transfer_.resize(command_[4]);
            break;
        }

        case kModeSelect6: {
            // mode select: ask for the parameter list
            const size_t length = command_[4];
            if (length == 0) break;           // nothing to send
            transfer_.clear();
            expected_ = length;
            outgoing_ = Outgoing::Parameters;
            enterPhase(bus, Phase::DataOut);
            return;
        }

        case kRead6: {
            const size_t block = (size_t(command_[1] & 0x1F) << 16) |
                                 (size_t(command_[2]) << 8) | command_[3];
            const size_t count = command_[4] ? command_[4] : 256;
            readBlocks(block, count);
            break;
        }

        case kRead10: {
            const size_t block = (size_t(command_[2]) << 24) |
                                 (size_t(command_[3]) << 16) |
                                 (size_t(command_[4]) << 8) | command_[5];
            const size_t count = (size_t(command_[7]) << 8) | command_[8];
            readBlocks(block, count);
            break;
        }

        case kWrite6: {
            writeBlock_ = (size_t(command_[1] & 0x1F) << 16) |
                          (size_t(command_[2]) << 8) | command_[3];
            const size_t count = command_[4] ? command_[4] : 256;
            transfer_.clear();
            expected_ = count * kBlockSize;        // how many bytes to collect
            enterPhase(bus, Phase::DataOut);
            return;
        }

        case kVerify10: {
            // verify; BytChk compares the data sent
            const size_t block = (size_t(command_[2]) << 24) |
                                 (size_t(command_[3]) << 16) |
                                 (size_t(command_[4]) << 8) | command_[5];
            const size_t count = (size_t(command_[7]) << 8) | command_[8];
            if ((block + count) * kBlockSize > image_.size()) {
                fail(kIllegalRequest, 0x21);
                break;
            }
            if (command_[1] & 0x02) {
                writeBlock_ = block;
                transfer_.clear();
                expected_ = count * kBlockSize;
                outgoing_ = Outgoing::Compare;
                enterPhase(bus, Phase::DataOut);
                return;
            }
            // the blocks are read and checked on the medium (5.11.21)
            if (mechanical_ && bus.timed() && count != 0) {
                mechanism_.setBlocks(blockCount());
                enterPhaseAt(bus, Phase::Status,
                             mechanism_.verify(bus.seconds(), block, count));
                return;
            }
            break;
        }

        case kWrite10: {
            writeBlock_ = (size_t(command_[2]) << 24) |
                          (size_t(command_[3]) << 16) |
                          (size_t(command_[4]) << 8) | command_[5];
            const size_t count = (size_t(command_[7]) << 8) | command_[8];
            transfer_.clear();
            expected_ = count * kBlockSize;
            enterPhase(bus, Phase::DataOut);
            return;
        }

        case kReadBuffer: {
            // read buffer (5.11.24): buffer id 0, modes 000 and 010
            const uint8_t mode = command_[1] & 0x07u;
            if (command_[2] != 0 || (mode != kBufferCombined && mode != kBufferData)) {
                fail(kIllegalRequest, 0x24);
                break;
            }
            const size_t allocated = (size_t(command_[6]) << 16) |
                                     (size_t(command_[7]) << 8) | command_[8];
            transfer_.clear();
            if (mode == kBufferCombined) {
                // header: the available length, whatever was written
                transfer_ = {0x00, uint8_t(kBufferBytes >> 16), uint8_t(kBufferBytes >> 8),
                             uint8_t(kBufferBytes)};
            }
            transfer_.insert(transfer_.end(), buffer_.begin(), buffer_.end());
            if (transfer_.size() > allocated) transfer_.resize(allocated);
            break;
        }

        case kWriteBuffer: {
            // write buffer (5.11.23): the medium is not altered
            const uint8_t mode = command_[1] & 0x07u;
            const size_t length = (size_t(command_[6]) << 16) |
                                  (size_t(command_[7]) << 8) | command_[8];
            const size_t header = mode == kBufferCombined ? 4u : 0u;
            if (command_[2] != 0 || (mode != kBufferCombined && mode != kBufferData) ||
                length > kBufferBytes + header) {
                fail(kIllegalRequest, 0x24);
                break;
            }
            if (length == 0) break;
            transfer_.clear();
            expected_ = length;
            outgoing_ = Outgoing::Buffer;
            enterPhase(bus, Phase::DataOut);
            return;
        }

        default:
            // invalid command operation code
            fail(kIllegalRequest, 0x20);
            break;
    }

    // data in once the first block is off the medium
    if (readCount != 0 && mechanical_ && bus.timed() && !transfer_.empty()) {
        blockReady_ = mechanism_.read(bus.seconds(), readFirst, readCount);
        enterPhaseAt(bus, Phase::DataIn, blockReady_.front());
        return;
    }
    enterPhase(bus, transfer_.empty() ? Phase::Status : Phase::DataIn);
}

}  // namespace happymac
