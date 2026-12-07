// scsi_disk.hpp - a scsi hard disk
// references: NCR 5380 Design Manual SP-1051; Inside Macintosh: Devices ch. 3; Quantum ProDrive 40S/80S Product Manual 730-00-9302

#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "happymac/media/disk_image.hpp"
#include "happymac/devices/scsi/prodrive_mechanism.hpp"
#include "happymac/devices/scsi/scsi_bus.hpp"

namespace happymac {

// a scsi direct-access device
// phases from the 5380 manual and IM Devices
// commands from the prodrive manual; no scsi standard held
class ScsiDisk : public ScsiBus::Target {
public:
    static constexpr unsigned kBlockSize = 512;

    // identity: apple's utilities refuse unlisted drives
    // default: the quantum prodrive 80s as apple shipped it
    static constexpr const char* kDefaultVendor = "QUANTUM ";
    static constexpr const char* kDefaultProduct = "P80S 980-80-94xx";
    // "A.2 ", the revision in apple's list
    static constexpr const char* kDefaultRevision = "A.2 ";

    // another drive's identity; fields padded or cut
    void setIdentity(const std::string& vendor, const std::string& product);
    const std::string& vendor() const { return vendor_; }
    const std::string& product() const { return product_; }

    ScsiDisk(std::string name, unsigned id, std::vector<uint8_t> image);

    // a blank disk of `blocks` sectors
    static ScsiDisk blank(std::string name, unsigned id, size_t blocks);

    // attach an image: raw or vhd
    static std::optional<ScsiDisk> load(std::string name, unsigned id,
                                        const std::string& path,
                                        std::string* why = nullptr);
    // write the image back in its container
    bool save(const std::string& path, std::string* why = nullptr) const;

    // the container it came from
    DiskImage::Format format() const { return format_; }

    // written since attached
    bool written() const { return written_; }
    void markSaved() { written_ = false; }

    unsigned deviceId() const override { return id_; }
    void busChanged(ScsiBus& bus) override;
    void reset() override;

    // the drive's own power; id taken at power-up
    void powerDown(ScsiBus& bus);
    void powerUp(unsigned id, double seconds = 0.0);
    bool powered() const { return powered_; }

    // --- power-up: 13 s typical to accept all commands (manual 1.2.2) ---
    static constexpr double kSpinUpSeconds = 13.0;
    // the non-disk commands, after one second at most (5.11.1)
    static constexpr double kControllerUpSeconds = 1.0;
    // power applied at this bus time, in seconds
    void poweredOnAt(double seconds) { poweredAt_ = seconds; }
    // another drive's time from power-on to ready
    void setSpinUpSeconds(double seconds) { spinUpSeconds_ = seconds; }
    double spinUpSeconds() const { return spinUpSeconds_; }
    // ready at once, a fiction the settings offer
    void setInstantReady(bool instant) { instantReady_ = instant; }
    bool instantReady() const { return instantReady_; }
    // the motor up to speed; a bus with no clock never waits
    bool upToSpeed(const ScsiBus& bus) const;
    // the controller answering selection
    bool controllerUp(const ScsiBus& bus) const;
    // selections ignored before the controller was up
    unsigned long long earlySelections() const { return earlySelections_; }

    const std::vector<uint8_t>& image() const { return image_; }
    std::vector<uint8_t>& image() { return image_; }
    size_t blockCount() const { return image_.size() / kBlockSize; }
    const std::string& name() const { return name_; }

    // the target's phase
    enum class Phase { BusFree, Selected, Command, DataIn, DataOut, Status,
                       MessageIn, MessageOut };
    // messages from the last message out
    const std::vector<uint8_t>& lastMessages() const { return messages_; }
    // identify messages, and those that let the target disconnect (bit 6)
    unsigned long long identifies() const { return identifies_; }
    unsigned long long disconnectsAllowed() const { return disconnectsAllowed_; }
    unsigned long long extendedMessages() const { return extendedMessages_; }
    Phase phase() const { return phase_; }
    uint8_t lastCommand() const { return lastCommand_; }
    // the last cdb in full
    const std::vector<uint8_t>& lastCommandBlock() const { return command_; }
    // the last refused command and why
    const std::vector<uint8_t>& refusedCommand() const { return refused_; }
    uint8_t refusedSenseKey() const { return refusedKey_; }
    uint8_t refusedSenseCode() const { return refusedCode_; }
    unsigned refusalCount() const { return refusals_; }
    // cdbs executed
    unsigned commandCount() const { return commandCount_; }
    // recent commands, in order, with refusals
    struct RecentCommand { std::vector<uint8_t> cdb; bool refused = false; };
    const std::deque<RecentCommand>& recentCommands() const { return recentCommands_; }
    static constexpr size_t kRecentDiskCommands = 64;

protected:
    // the container the image came from
    DiskImage::Format format_ = DiskImage::Format::Raw;
    bool written_ = false;
    // what a data-out phase carries
    enum class Outgoing { Blocks, Parameters, DefectHeader, DefectList,
                          Compare, Buffer };
    // the drive's 64k buffer, as read buffer sees it (sec. 4.4)
    static constexpr size_t kBufferBytes = 64u * 1024u;
    std::vector<uint8_t> buffer_ = std::vector<uint8_t>(kBufferBytes, 0);
    // a mode sense page, its defaults or changeable bits
    void appendModePage(uint8_t page, bool changeable);
    Outgoing outgoing_ = Outgoing::Blocks;
    // bytes a data-out phase waits for
    size_t expected_ = 0;
    std::vector<uint8_t> refused_;
    uint8_t refusedKey_ = 0, refusedCode_ = 0;
    unsigned refusals_ = 0;
    std::string vendor_ = kDefaultVendor;
    std::string product_ = kDefaultProduct;

    void enterPhase(ScsiBus& bus, Phase phase);
    void present(ScsiBus& bus);           ///< assert REQ with the next byte
    void requestByte(ScsiBus& bus);       ///< assert REQ, once ACK allows it
    // request the next byte after the byte time
    void scheduleRequest(ScsiBus& bus);
    void acceptByte(ScsiBus& bus, uint8_t value);
    void byteTaken(ScsiBus& bus);
    // run `command_`; virtual for ScsiCdRom
    virtual void execute(ScsiBus& bus);
    // a mode select list arrived; false refuses it
    virtual bool acceptModeParameters(const std::vector<uint8_t>& list);
    // format unit: every block reads zero
    void formatMedium();
    static unsigned commandLength(uint8_t opcode);
    void fail(uint8_t senseKey, uint8_t asc);

    std::string name_;
    unsigned id_;
    std::vector<uint8_t> image_;
    bool powered_ = true;
    double poweredAt_ = 0.0;
    double spinUpSeconds_ = kSpinUpSeconds;
    bool instantReady_ = false;
    unsigned long long earlySelections_ = 0;
    bool earlySelection_ = false;
    // stopped by START/STOP UNIT
    bool stopped_ = false;

    Phase phase_ = Phase::BusFree;
    bool selectionSeen_ = false;
    bool lastAck_ = false;
    // REQ waits for the initiator to drop ACK
    bool reqAfterAck_ = false;
    // bus free once ACK drops
    bool freeAfterAck_ = false;
    // a phase change waits for ACK to drop
    bool phaseAfterAck_ = false;
    Phase nextPhase_ = Phase::BusFree;
    // where message out returns to
    Phase resume_ = Phase::Command;
    // an interrupted data in resumes here
    size_t resumeIndex_ = 0;
    bool resumeData_ = false;
    // answer ATN with message out, then `then`
    bool answerAttention(ScsiBus& bus, Phase then);
    // a request scheduled but not yet made
    // anything that changes the phase cancels it
    bool pendingReq_ = false;

    // --- the mechanism: seeks, rotation, cache ---
    // timed only on a bus with a clock; a cd-rom has its own
    ProDriveMechanism mechanism_;
    bool mechanical_ = true;
    // when each block of the data in is in the buffer
    std::vector<double> blockReady_;
    // a wait a reset or new command abandons
    uint64_t waitGeneration_ = 0;
    // the phase once the medium is ready
    void enterPhaseAt(ScsiBus& bus, Phase phase, double when);

public:
    const ProDriveMechanism& mechanism() const { return mechanism_; }

    // ACK while REQ false: an overrun, counted
    unsigned long long overruns() const { return overruns_; }

    // progress through the current phase's bytes
    size_t transferProgress() const { return transferIndex_; }
    size_t transferSize() const { return transfer_.size(); }

    // each block as it crossed the cable
    using TransferWatcher =
        std::function<void(bool write, size_t block,
                           const std::vector<uint8_t>& bytes)>;
    void watchTransfers(TransferWatcher w) { watcher_ = std::move(w); }

protected:
    unsigned long long overruns_ = 0;
    TransferWatcher watcher_;
    std::vector<uint8_t> command_;
    std::vector<uint8_t> messages_;
    // scsi-1 messages this target acts on
    static constexpr uint8_t kMessageAbort = 0x06;
    static constexpr uint8_t kMessageBusDeviceReset = 0x0C;
    std::vector<uint8_t> transfer_;       ///< data in or data out buffer
    size_t transferIndex_ = 0;
    uint8_t status_ = 0;
    uint8_t senseKey_ = 0;
    uint8_t senseCode_ = 0;
    // IDENTIFY's lun, or -1
    int identifiedLun_ = -1;
    unsigned long long identifies_ = 0, disconnectsAllowed_ = 0, extendedMessages_ = 0;
    // IDENTIFY's lun, else cdb byte 1 bits 7-5 (Rodime PRO-00126 12.1)
    unsigned addressedUnit() const;
    size_t writeBlock_ = 0;
    uint8_t lastCommand_ = 0;
    unsigned commandCount_ = 0;
    std::deque<RecentCommand> recentCommands_;
};

}  // namespace happymac
