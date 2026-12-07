// scsi_cdrom.hpp - a scsi cd-rom drive (applecd sc, 300i)
// references: Macintosh IIvx/IIvi/Performa 600 Developer Note app. A; SFF-8020i (ATAPI 2.5, 2.6); Apple CD-ROM 5.4.2 driver

#pragma once

#include <cstdint>
#include <functional>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "happymac/media/cd_disc.hpp"
#include "happymac/devices/scsi/scsi_disk.hpp"
#include "happymac/core/scheduler.hpp"

namespace happymac {

// a ScsiDisk underneath: phases and handshake shared
// command set: the 300i's table A-2
// reply layouts are scsi-2's; inquiry strings unsourced
// audio play from SFF-8020i; position derived from time
// READ CD-DA and SET CD-ROM SPEED are refused
class ScsiCdRom : public ScsiDisk {
public:
    // mode 1 block: 2048, 1024 or 512 (table A-1)
    static constexpr unsigned kDataBlockSize = 2048;

    // identity: a setting; default the driver's CDU-8003 entry
    static constexpr const char* kDefaultCdVendor = "SONY";
    static constexpr const char* kDefaultCdProduct = "CD-ROM CDU-8003";

    // products the driver recognises, for settings
    static constexpr const char* kDriverProducts[] = {
        "CD-ROM CDU-8001", "CD-ROM CDU-8002", "CD-ROM CDU-8003",
        "CD-ROM CR-8004",  "CD-ROM CDU-8004", "CD-ROM CR-8005",
        "CD-ROM CDU-8005", "DVD-ROM CR-9000",
    };

    // apple's mode page $30, checked by the driver
    static constexpr uint8_t kApplePageCode = 0x30;
    static constexpr const char* kApplePageText = "APPLE COMPUTER, INC   ";

    // audio control page $0E (table 60)
    static constexpr uint8_t kAudioControlPageCode = 0x0E;
    static constexpr uint8_t kAudioControlPageLength = 0x0E;
    static constexpr unsigned kAudioPorts = 4;
    struct AudioControl {
        bool stopOnTrackCrossing = false;                   // SOTC, default 0
        uint16_t blocksPerSecond = 75;                      // default 75
        uint8_t channel[kAudioPorts] = {1, 2, 0, 0};  // output port channels
        uint8_t volume[kAudioPorts] = {0xFF, 0xFF, 0x00, 0x00};
    };
    const AudioControl& audioControl() const { return audio_; }

    // read error recovery page $01 (table 65)
    static constexpr uint8_t kReadErrorRecoveryPageCode = 0x01;
    static constexpr uint8_t kReadErrorRecoveryPageLength = 0x06;
    struct ReadErrorRecovery {
        uint8_t parameter = 0;                              // Table 65, default 0
        uint8_t retryCount = 0;  // never read by the driver
    };
    const ReadErrorRecovery& readErrorRecovery() const { return recovery_; }

    // a drive with no disc
    ScsiCdRom(std::string name, unsigned id);

    // an iso, or a cue sheet and its bins
    static std::optional<CdDisc> readImage(const std::string& path,
                                           std::string* why = nullptr) {
        return CdDisc::open(path, why);
    }

    // insert a disc; the next command gets UNIT ATTENTION
    void insertMedium(CdDisc disc, std::string path = {});
    const CdDisc& disc() const { return disc_; }

    // the scheduler; no clock, no audio play
    // a new clock ends any play
    void attachClock(const Scheduler& scheduler, Tick tickRate) {
        scheduler_ = &scheduler;
        tickRate_ = tickRate;
        playing_ = paused_ = false;
    }

    // the line output: mean over an interval, per port
    // volume is amplitude in proportion; silent when paused
    struct AudioFrame { float left = 0, right = 0; };
    AudioFrame audioOutput(Tick from, Tick to) const;

    // audio status byte (10.8.18)
    enum class AudioStatus : uint8_t {
        Playing = 0x11, Paused = 0x12, Completed = 0x13, Error = 0x14, None = 0x15,
    };
    // the status now, without using up a finish
    AudioStatus audioStatus() const;
    // the optics' place, as a block address
    uint32_t opticsPosition() const;

    // eject button; refused while removal is prevented
    bool ejectByButton();

    bool hasMedium() const { return mediumPresent_; }
    const std::string& mediumPath() const { return mediumPath_; }
    bool removalPrevented() const { return removalPrevented_; }
    unsigned blockSize() const { return blockSize_; }
    size_t blocks() const {
        return mediumPresent_ ? size_t(disc_.leadOut()) * kDataBlockSize / blockSize_ : 0;
    }

    // called when the medium leaves
    void onEjected(std::function<void()> f) { ejected_ = std::move(f); }

    // commands sent and refused, by opcode
    struct Tally { unsigned sent = 0, refused = 0; };
    const std::map<uint8_t, Tally>& tally() const { return tally_; }

    // recent commands, in order, with refusals
    struct Recent { std::vector<uint8_t> cdb; bool refused = false; };
    const std::deque<Recent>& recent() const { return recent_; }
    static constexpr size_t kRecentCommands = 64;

    void reset() override;

protected:
    void execute(ScsiBus& bus) override;
    bool acceptModeParameters(const std::vector<uint8_t>& list) override;

private:
    bool mediumPresent_ = false;
    std::string mediumPath_;
    bool removalPrevented_ = false;
    unsigned blockSize_ = kDataBlockSize;
    AudioControl audio_;
    ReadErrorRecovery recovery_;
    // pending unit attention code: $29 reset, $28 disc in
    uint8_t attention_ = 0;
    std::function<void()> ejected_;
    std::map<uint8_t, Tally> tally_;
    std::deque<Recent> recent_;
    CdDisc disc_;

    // a play: derived from time, never stepped
    const Scheduler* scheduler_ = nullptr;
    Tick tickRate_ = 0;
    bool playing_ = false;
    bool paused_ = false;
    uint32_t playFrom_ = 0;
    uint32_t playEnd_ = 0;
    uint32_t heldAt_ = 0;
    Tick playT0_ = 0;
    // optics when no play is going on
    uint32_t optics_ = 0;
    // a finished play's status, reported once
    AudioStatus finished_ = AudioStatus::None;

    Tick now() const { return scheduler_ ? scheduler_->now() : Tick(0); }
    // sectors played by `t`, up to the end
    uint32_t playedAt(Tick t) const;
    // bring the play up to now
    void settlePlay();
    void stopPlay();
    // begin playing [from, end); false if refused
    bool startPlay(uint32_t from, uint32_t end);
    // data-track user data; false if not all data
    bool readUserData(size_t offset, size_t count, std::vector<uint8_t>& out) const;
    void removeMedium();
};

}  // namespace happymac
