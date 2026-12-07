// scsi_cdrom.cpp - a scsi cd-rom drive (applecd sc, 300i)
// references: Macintosh IIvx/IIvi/Performa 600 Developer Note app. A; SFF-8020i (ATAPI 2.5, 2.6)

#include "happymac/devices/scsi/scsi_cdrom.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>

#include "happymac/core/file_io.hpp"
#include "happymac/core/log.hpp"

namespace happymac {

namespace {

// table A-2's opcodes; layouts from scsi-2
enum Opcode : uint8_t {
    kTestUnitReady = 0x00,
    kRezeroUnit = 0x01,
    kRequestSense = 0x03,
    kRead6 = 0x08,
    kSeek6 = 0x0B,
    kInquiry = 0x12,
    kModeSelect6 = 0x15,
    kReserve = 0x16,
    kRelease = 0x17,
    kModeSense6 = 0x1A,
    kStartStopUnit = 0x1B,
    kReceiveDiagnostic = 0x1C,
    kSendDiagnostic = 0x1D,
    kPreventAllowRemoval = 0x1E,
    kReadCapacity = 0x25,
    kRead10 = 0x28,
    kSeek10 = 0x2B,
    kReadSubChannel = 0x42,
    kReadToc = 0x43,
    kReadHeader = 0x44,
    kPlayAudio10 = 0x45,
    kPlayAudioMsf = 0x47,
    kPlayAudioTrackIndex = 0x48,
    kPauseResume = 0x4B,
};

enum SenseKey : uint8_t {
    kNoSense = 0x00,
    kNotReady = 0x02,
    kIllegalRequest = 0x05,
    kUnitAttention = 0x06,
};

// additional sense codes (scsi-2)
constexpr uint8_t kAscPowerOnOrReset = 0x29;
constexpr uint8_t kAscMediumMayHaveChanged = 0x28;
constexpr uint8_t kAscMediumNotPresent = 0x3A;
constexpr uint8_t kAscInvalidOpcode = 0x20;
constexpr uint8_t kAscAddressOutOfRange = 0x21;
constexpr uint8_t kAscInvalidFieldInCdb = 0x24;
constexpr uint8_t kAscMediumRemovalPrevented = 0x53;
// play audio errors 05/63, 05/64 (SFF-8020i)
constexpr uint8_t kAscEndOfUserArea = 0x63;
constexpr uint8_t kAscIllegalModeForTrack = 0x64;
// pause/resume with no play: command sequence error
constexpr uint8_t kAscCommandSequenceError = 0x2C;

// the first block at 00:02:00
constexpr uint32_t kMsfOffsetFrames = 150;
constexpr unsigned kFramesPerSecond = 75;
// lead-out is track $AA
constexpr uint8_t kLeadOutTrack = 0xAA;
// adr 1; control 4 data, 0 audio
constexpr uint8_t kAdrControlDataTrack = 0x14;
constexpr uint8_t kAdrControlAudioTrack = 0x10;
uint8_t adrControl(const CdTrack& t) {
    return t.audio ? kAdrControlAudioTrack : kAdrControlDataTrack;
}

// sub-channel format 01h only
constexpr uint8_t kSubChannelCurrentPosition = 0x01;
constexpr size_t kCurrentPositionBytes = 12;

// read toc byte 9 format (10.8.19)
constexpr uint8_t kTocFormatTracks = 0;
constexpr uint8_t kTocFormatSession = 1;
constexpr uint8_t kTocFormatFull = 2;
// one full-toc entry (table 128)
constexpr size_t kFullTocEntryBytes = 11;
// POINT values A0, A1, A2 (table 131)
constexpr uint8_t kPointFirstTrack = 0xA0;
constexpr uint8_t kPointLastTrack = 0xA1;
constexpr uint8_t kPointLeadOut = 0xA2;

uint32_t be32(const std::vector<uint8_t>& b, size_t at) {
    return (uint32_t(b[at]) << 24) | (uint32_t(b[at + 1]) << 16) |
           (uint32_t(b[at + 2]) << 8) | b[at + 3];
}

void putMsf(std::vector<uint8_t>& out, size_t at, uint32_t lba) {
    const uint32_t frames = lba + kMsfOffsetFrames;
    out[at] = 0;
    out[at + 1] = uint8_t(frames / (kFramesPerSecond * 60));
    out[at + 2] = uint8_t((frames / kFramesPerSecond) % 60);
    out[at + 3] = uint8_t(frames % kFramesPerSecond);
}

// two bcd digits
uint8_t bcd(unsigned value) {
    value %= 100;
    return uint8_t(((value / 10) << 4) | (value % 10));
}

// lead-in msf as bcd, as the driver decodes it
void putMsfBcd(std::vector<uint8_t>& out, size_t at, uint32_t lba) {
    const uint32_t frames = lba + kMsfOffsetFrames;
    out[at] = bcd(frames / (kFramesPerSecond * 60));
    out[at + 1] = bcd((frames / kFramesPerSecond) % 60);
    out[at + 2] = bcd(frames % kFramesPerSecond);
}

void putLba(std::vector<uint8_t>& out, size_t at, uint32_t lba) {
    out[at] = uint8_t(lba >> 24);
    out[at + 1] = uint8_t(lba >> 16);
    out[at + 2] = uint8_t(lba >> 8);
    out[at + 3] = uint8_t(lba);
}

// track-relative msf; pregap counts back
void putRelativeMsf(std::vector<uint8_t>& out, size_t at, uint32_t frames) {
    out[at] = 0;
    out[at + 1] = uint8_t(frames / (kFramesPerSecond * 60));
    out[at + 2] = uint8_t((frames / kFramesPerSecond) % 60);
    out[at + 3] = uint8_t(frames % kFramesPerSecond);
}

// msf to block; false before 00:02:00
bool msfToLba(uint8_t m, uint8_t s, uint8_t f, uint32_t& lba) {
    const uint32_t frames = (uint32_t(m) * 60 + s) * kFramesPerSecond + f;
    if (frames < kMsfOffsetFrames) return false;
    lba = frames - kMsfOffsetFrames;
    return true;
}

}  // namespace

ScsiCdRom::ScsiCdRom(std::string name, unsigned id)
    : ScsiDisk(std::move(name), id, {}) {
    mechanical_ = false;
    setIdentity(kDefaultCdVendor, kDefaultCdProduct);
    attention_ = kAscPowerOnOrReset;
}

void ScsiCdRom::insertMedium(CdDisc disc, std::string path) {
    disc_ = std::move(disc);
    mediumPath_ = std::move(path);
    mediumPresent_ = true;
    attention_ = kAscMediumMayHaveChanged;
    playing_ = paused_ = false;
    finished_ = AudioStatus::None;
    optics_ = 0;
}

void ScsiCdRom::removeMedium() {
    disc_ = CdDisc{};
    mediumPath_.clear();
    mediumPresent_ = false;
    removalPrevented_ = false;
    playing_ = paused_ = false;
    finished_ = AudioStatus::None;
    optics_ = 0;
    if (ejected_) ejected_();
}

// --- audio play ---

uint32_t ScsiCdRom::playedAt(Tick t) const {
    if (t <= playT0_ || tickRate_ == 0) return playFrom_;
    const Tick at = Tick(playFrom_) + (t - playT0_) * CdDisc::kSectorsPerSecond / tickRate_;
    return at >= Tick(playEnd_) ? playEnd_ : uint32_t(at);
}

void ScsiCdRom::settlePlay() {
    if (!playing_ || paused_) return;
    if (playedAt(now()) < playEnd_) return;
    playing_ = false;
    optics_ = playEnd_ ? playEnd_ - 1 : 0;
    finished_ = AudioStatus::Completed;
}

void ScsiCdRom::stopPlay() {
    settlePlay();
    if (!playing_) return;
    optics_ = paused_ ? heldAt_ : playedAt(now());
    playing_ = paused_ = false;
}

uint32_t ScsiCdRom::opticsPosition() const {
    if (!playing_) return optics_;
    if (paused_) return heldAt_;
    const uint32_t at = playedAt(now());
    return at >= playEnd_ && playEnd_ ? playEnd_ - 1 : at;
}

ScsiCdRom::AudioStatus ScsiCdRom::audioStatus() const {
    if (!playing_) return finished_;
    if (paused_) return AudioStatus::Paused;
    return playedAt(now()) >= playEnd_ ? AudioStatus::Completed : AudioStatus::Playing;
}

bool ScsiCdRom::startPlay(uint32_t from, uint32_t end) {
    // not audio, or crosses a track type (10.8.8)
    if (from >= disc_.leadOut() || end > disc_.leadOut()) {
        fail(kIllegalRequest, kAscAddressOutOfRange);
        return false;
    }
    const CdTrack* first = disc_.trackAt(from);
    if (!first || !first->audio) {
        fail(kIllegalRequest, kAscIllegalModeForTrack);
        return false;
    }
    for (const CdTrack& t : disc_.tracks())
        if (t.pregap < end && t.end > from && !t.audio) {
            fail(kIllegalRequest, kAscEndOfUserArea);
            return false;
        }
    // SOTC: stop at the next track
    if (audio_.stopOnTrackCrossing) end = std::min(end, first->end);
    playing_ = true;
    paused_ = false;
    playFrom_ = from;
    playEnd_ = end;
    playT0_ = now();
    finished_ = AudioStatus::None;
    return true;
}

ScsiCdRom::AudioFrame ScsiCdRom::audioOutput(Tick from, Tick to) const {
    if (!playing_ || paused_ || tickRate_ == 0 || to <= playT0_) return {};
    if (from < playT0_) from = playT0_;
    const uint64_t firstSample = uint64_t(playFrom_) * CdDisc::kSamplesPerSector;
    const uint64_t endSample = uint64_t(playEnd_) * CdDisc::kSamplesPerSector;
    uint64_t s0 = firstSample + uint64_t((from - playT0_) * CdDisc::kSampleRate / tickRate_);
    uint64_t s1 = firstSample + uint64_t((to - playT0_) * CdDisc::kSampleRate / tickRate_);
    if (s0 >= endSample) return {};
    if (s1 > endSample) s1 = endSample;
    if (s1 <= s0) s1 = s0 + 1;     // narrower than a sample: the one playing
    // 16-bit stereo, low byte first (red book)
    double left = 0, right = 0;
    uint32_t sectorOf = UINT32_MAX;
    const uint8_t* sector = nullptr;
    for (uint64_t s = s0; s < s1; ++s) {
        const uint32_t lba = uint32_t(s / CdDisc::kSamplesPerSector);
        if (lba != sectorOf) {
            sectorOf = lba;
            sector = disc_.audioSector(lba);
        }
        if (!sector) continue;
        const uint8_t* p = sector + (s % CdDisc::kSamplesPerSector) * 4;
        left += int16_t(uint16_t(p[0] | (p[1] << 8)));
        right += int16_t(uint16_t(p[2] | (p[3] << 8)));
    }
    const double n = double(s1 - s0) * 32768.0;
    const double channel[2] = {left / n, right / n};
    auto port = [&](unsigned p) {
        // both channels to a port: their mean
        double v = 0;
        unsigned sources = 0;
        for (unsigned c = 0; c < 2; ++c)
            if (audio_.channel[p] & (1u << c)) { v += channel[c]; ++sources; }
        if (sources) v /= sources;
        return float(v * audio_.volume[p] / 255.0);
    };
    return {port(0), port(1)};
}

bool ScsiCdRom::readUserData(size_t offset, size_t count, std::vector<uint8_t>& out) const {
    out.resize(count);
    size_t done = 0;
    while (done < count) {
        const size_t at = offset + done;
        const uint8_t* sector = disc_.userData(uint32_t(at / kDataBlockSize));
        if (!sector) return false;
        const size_t within = at % kDataBlockSize;
        const size_t n = std::min(kDataBlockSize - within, count - done);
        std::memcpy(&out[done], sector + within, n);
        done += n;
    }
    return true;
}

bool ScsiCdRom::ejectByButton() {
    if (!mediumPresent_) return true;
    if (removalPrevented_) return false;
    removeMedium();
    return true;
}

void ScsiCdRom::reset() {
    ScsiDisk::reset();
    // reset restores mode parameters; the disc stays
    blockSize_ = kDataBlockSize;
    stopPlay();
    finished_ = AudioStatus::None;
    audio_ = AudioControl{};
    recovery_ = ReadErrorRecovery{};
    removalPrevented_ = false;
    attention_ = kAscPowerOnOrReset;
}

// allowed error recovery parameters (table 66)
static bool isErrorRecoveryParameter(uint8_t value) {
    static constexpr uint8_t kAllowed[] = {
        0x00, 0x01, 0x04, 0x05, 0x06, 0x07, 0x10, 0x11, 0x14, 0x15,
        0x20, 0x21, 0x24, 0x25, 0x26, 0x27, 0x30, 0x31, 0x34, 0x35,
    };
    for (uint8_t allowed : kAllowed)
        if (allowed == value) return true;
    return false;
}

bool ScsiCdRom::acceptModeParameters(const std::vector<uint8_t>& list) {
    // header, then an optional block descriptor
    const size_t descriptors = list.size() > 3 ? list[3] : 0;
    if (descriptors >= 8 && list.size() >= 12) {
        const unsigned length = (unsigned(list[9]) << 16) |
                                (unsigned(list[10]) << 8) | list[11];
        if (length != 0) {
            if (length != 512 && length != 1024 && length != 2048) return false;
            blockSize_ = length;
        }
    }
    // pages: audio control and error recovery taken
    size_t at = 4 + descriptors;
    while (at + 2 <= list.size()) {
        const uint8_t code = list[at] & 0x3F;
        const size_t length = list[at + 1];
        if (at + 2 + length > list.size()) return false;
        if (code == kAudioControlPageCode) {
            if (length != kAudioControlPageLength) return false;
            const uint8_t* page = &list[at + 2];
            audio_.stopOnTrackCrossing = page[0] & 0x02;
            audio_.blocksPerSecond = uint16_t((page[4] << 8) | page[5]);
            for (unsigned port = 0; port < kAudioPorts; ++port) {
                audio_.channel[port] = page[6 + 2 * port] & 0x0F;
                audio_.volume[port] = page[7 + 2 * port];
            }
        }
        if (code == kReadErrorRecoveryPageCode) {
            if (length != kReadErrorRecoveryPageLength) return false;
            const uint8_t* page = &list[at + 2];
            if (!isErrorRecoveryParameter(page[0])) return false;
            recovery_.parameter = page[0];
            recovery_.retryCount = page[1];
        }
        at += 2 + length;
    }
    return true;
}

void ScsiCdRom::execute(ScsiBus& bus) {
    status_ = 0x00;      // GOOD
    transfer_.clear();
    outgoing_ = Outgoing::Blocks;
    expected_ = 0;
    const uint8_t opcode = command_[0];
    lastCommand_ = opcode;
    ++commandCount_;
    ++tally_[opcode].sent;
    const unsigned refusalsBefore = refusals_;
    recent_.push_back({command_, false});
    if (recent_.size() > kRecentCommands) recent_.pop_front();

    auto finish = [&]() {
        if (refusals_ != refusalsBefore) {
            ++tally_[opcode].refused;
            recent_.back().refused = true;
        }
        enterPhase(bus, transfer_.empty() ? Phase::Status : Phase::DataIn);
    };
    auto clip = [&](size_t allocated) {
        if (transfer_.size() > allocated) transfer_.resize(allocated);
    };

    // pending unit attention, once, not to inquiry or sense
    if (attention_ && opcode != kInquiry && opcode != kRequestSense) {
        fail(kUnitAttention, attention_);
        attention_ = 0;
        finish();
        return;
    }
    auto needMedium = [&]() {
        if (mediumPresent_) return true;
        fail(kNotReady, kAscMediumNotPresent);
        return false;
    };

    switch (opcode) {
        case kTestUnitReady:
            needMedium();
            break;

        case kRezeroUnit:
        case kSeek6:
        case kReserve:
        case kRelease:
        case kSendDiagnostic:
            // no head to move; ends a play
            if ((opcode == kRezeroUnit || opcode == kSeek6) && needMedium()) stopPlay();
            break;

        case kReceiveDiagnostic:
            break;               // no results to report

        case kRequestSense: {
            transfer_.assign(18, 0);
            transfer_[0] = 0x70;              // current error, fixed format
            if (attention_) {
                transfer_[2] = kUnitAttention;
                transfer_[12] = attention_;
                attention_ = 0;
            } else {
                transfer_[2] = senseKey_;
                transfer_[12] = senseCode_;
            }
            transfer_[7] = 10;                // additional sense length
            senseKey_ = kNoSense;
            senseCode_ = 0;
            clip(command_[4] ? command_[4] : 18);
            break;
        }

        case kInquiry: {
            transfer_.assign(36, 0);
            transfer_[0] = 0x05;              // CD-ROM device
            transfer_[1] = 0x80;              // removable medium
            transfer_[2] = 0x02;              // SCSI-2 (the drive is
            transfer_[3] = 0x02;              //   synchronous, Table A-1)
            transfer_[4] = 31;                // additional length
            std::memcpy(&transfer_[8], vendor_.data(), 8);
            std::memcpy(&transfer_[16], product_.data(), 16);
            std::memcpy(&transfer_[32], "1.0 ", 4);
            clip(command_[4] ? command_[4] : 36);
            break;
        }

        case kReadCapacity:
            if (!needMedium()) break;
            {
                const uint32_t last = blocks() ? uint32_t(blocks() - 1) : 0;
                transfer_.assign(8, 0);
                putLba(transfer_, 0, last);
                transfer_[4] = uint8_t(blockSize_ >> 24);
                transfer_[5] = uint8_t(blockSize_ >> 16);
                transfer_[6] = uint8_t(blockSize_ >> 8);
                transfer_[7] = uint8_t(blockSize_);
            }
            break;

        case kModeSense6: {
            // header, descriptor, then the page asked for
            // $30 apple, $0E audio, $01 error recovery; others refused
            const uint8_t page = command_[2] & 0x3F;
            if ((page != 0 && page != kApplePageCode && page != kAudioControlPageCode &&
                 page != kReadErrorRecoveryPageCode) ||
                (command_[2] >> 6) != 0) {
                fail(kIllegalRequest, kAscInvalidFieldInCdb);
                break;
            }
            const bool descriptor = !(command_[1] & 0x08);   // DBD clear
            transfer_.assign(descriptor ? 12 : 4, 0);
            transfer_[1] = mediumPresent_ ? 0x01 : 0x00;     // medium type
            transfer_[2] = 0x80;                             // write protected
            transfer_[3] = descriptor ? 8 : 0;
            if (descriptor) {
                const uint32_t n = uint32_t(blocks());
                transfer_[5] = uint8_t(n >> 16);
                transfer_[6] = uint8_t(n >> 8);
                transfer_[7] = uint8_t(n);
                transfer_[9] = uint8_t(blockSize_ >> 16);
                transfer_[10] = uint8_t(blockSize_ >> 8);
                transfer_[11] = uint8_t(blockSize_);
            }
            if (page == kApplePageCode) {
                const size_t text = std::strlen(kApplePageText);
                transfer_.push_back(kApplePageCode);
                transfer_.push_back(uint8_t(text));          // page length
                transfer_.insert(transfer_.end(), kApplePageText,
                                 kApplePageText + text);
            }
            if (page == kReadErrorRecoveryPageCode) {
                // table 65; bytes 4-7 reserved
                transfer_.push_back(kReadErrorRecoveryPageCode);
                transfer_.push_back(kReadErrorRecoveryPageLength);
                transfer_.push_back(recovery_.parameter);
                transfer_.push_back(recovery_.retryCount);
                transfer_.insert(transfer_.end(), 4, 0);
            }
            if (page == kAudioControlPageCode) {
                // table 60: Immed always 1
                transfer_.push_back(kAudioControlPageCode);
                transfer_.push_back(kAudioControlPageLength);
                transfer_.push_back(uint8_t(0x04 | (audio_.stopOnTrackCrossing ? 0x02 : 0)));
                transfer_.insert(transfer_.end(), 3, 0);
                transfer_.push_back(uint8_t(audio_.blocksPerSecond >> 8));
                transfer_.push_back(uint8_t(audio_.blocksPerSecond));
                for (unsigned port = 0; port < kAudioPorts; ++port) {
                    transfer_.push_back(audio_.channel[port]);
                    transfer_.push_back(audio_.volume[port]);
                }
            }
            transfer_[0] = uint8_t(transfer_.size() - 1);    // mode data length
            clip(command_[4] ? command_[4] : transfer_.size());
            break;
        }

        case kModeSelect6: {
            // ask for the parameter list
            const size_t length = command_[4];
            if (length == 0) break;
            transfer_.clear();
            expected_ = length;
            outgoing_ = Outgoing::Parameters;
            enterPhase(bus, Phase::DataOut);
            return;
        }

        case kStartStopUnit: {
            const bool start = command_[4] & 0x01;
            const bool eject = command_[4] & 0x02;       // LoEj
            stopPlay();                                  // in the stop table
            if (!eject) {
                if (start) needMedium();
                break;
            }
            if (start) break;                            // load: the tray is the host's
            if (mediumPresent_ && removalPrevented_) {
                fail(kIllegalRequest, kAscMediumRemovalPrevented);
                break;
            }
            if (mediumPresent_) removeMedium();
            break;
        }

        case kPreventAllowRemoval:
            removalPrevented_ = command_[4] & 0x01;
            break;

        case kRead6:
        case kRead10: {
            if (!needMedium()) break;
            size_t block, count;
            if (opcode == kRead6) {
                block = (size_t(command_[1] & 0x1F) << 16) |
                        (size_t(command_[2]) << 8) | command_[3];
                count = command_[4] ? command_[4] : 256;
            } else {
                block = be32(command_, 2);
                count = (size_t(command_[7]) << 8) | command_[8];
            }
            if (block + count > blocks()) {
                fail(kIllegalRequest, kAscAddressOutOfRange);
                break;
            }
            stopPlay();
            // only data sectors read this way
            if (!readUserData(block * blockSize_, count * blockSize_, transfer_)) {
                transfer_.clear();
                fail(kIllegalRequest, kAscIllegalModeForTrack);
                break;
            }
            if (watcher_) watcher_(false, block, transfer_);
            break;
        }

        case kSeek10:
            if (!needMedium()) break;
            if (be32(command_, 2) >= blocks())
                fail(kIllegalRequest, kAscAddressOutOfRange);
            else
                stopPlay();
            break;

        case kReadToc: {
            if (!needMedium()) break;
            // one session: tracks, then the lead-out
            const auto& tracks = disc_.tracks();
            const CdTrack& firstTrack = tracks.front();
            const CdTrack& lastTrack = tracks.back();
            const bool msf = command_[1] & 0x02;
            const uint8_t start = command_[6];
            const size_t allocated = (size_t(command_[7]) << 8) | command_[8];
            // only the byte 9 formats are answered
            const uint8_t format = command_[9] >> 6;
            if ((command_[2] & 0x0F) != 0 || format > kTocFormatFull) {
                fail(kIllegalRequest, kAscInvalidFieldInCdb);
                break;
            }
            const uint32_t leadOut = disc_.leadOut();
            std::vector<uint8_t> out(4);
            auto finishHeader = [&]() {
                const size_t length = out.size() - 2;    // not counting itself
                out[0] = uint8_t(length >> 8);
                out[1] = uint8_t(length);
            };
            if (format == kTocFormatSession) {
                // table 127: sessions, then the last session's first track
                out[2] = 1;
                out[3] = 1;
                out.resize(12, 0);
                out[5] = adrControl(firstTrack);
                out[6] = firstTrack.number;
                if (msf) putMsf(out, 8, firstTrack.start);
                else putLba(out, 8, firstTrack.start);
                finishHeader();
            } else if (format == kTocFormatFull) {
                // table 128: lead-in entries from the session asked for
                if (start > 1) {
                    fail(kIllegalRequest, kAscInvalidFieldInCdb);
                    break;
                }
                out[2] = 1;
                out[3] = 1;
                auto entry = [&](uint8_t control, uint8_t point, uint8_t p0,
                                 uint8_t p1, uint8_t p2) {
                    const size_t at = out.size();
                    out.resize(at + kFullTocEntryBytes, 0);
                    out[at] = 1;                         // session
                    out[at + 1] = control;
                    out[at + 3] = point;
                    out[at + 8] = p0;
                    out[at + 9] = p1;
                    out[at + 10] = p2;
                };
                // A0: first track, disc type
                entry(adrControl(firstTrack), kPointFirstTrack, bcd(firstTrack.number), 0, 0);
                // A1: last track
                entry(adrControl(lastTrack), kPointLastTrack, bcd(lastTrack.number), 0, 0);
                // A2: lead-out start
                std::vector<uint8_t> msfBytes(3);
                putMsfBcd(msfBytes, 0, leadOut);
                entry(adrControl(lastTrack), kPointLeadOut, msfBytes[0], msfBytes[1], msfBytes[2]);
                // each track's index 1
                for (const CdTrack& t : tracks) {
                    putMsfBcd(msfBytes, 0, t.start);
                    entry(adrControl(t), bcd(t.number), msfBytes[0], msfBytes[1], msfBytes[2]);
                }
                finishHeader();
            } else {
                if (start > lastTrack.number && start != kLeadOutTrack) {
                    fail(kIllegalRequest, kAscInvalidFieldInCdb);
                    break;
                }
                auto descriptor = [&](uint8_t control, uint8_t track, uint32_t lba) {
                    const size_t at = out.size();
                    out.resize(at + 8, 0);
                    out[at + 1] = control;
                    out[at + 2] = track;
                    if (msf) putMsf(out, at + 4, lba);
                    else putLba(out, at + 4, lba);
                };
                // tracks from the one asked for
                for (const CdTrack& t : tracks)
                    if (start != kLeadOutTrack && t.number >= start)
                        descriptor(adrControl(t), t.number, t.start);
                descriptor(adrControl(lastTrack), kLeadOutTrack, leadOut);
                out[2] = firstTrack.number;
                out[3] = lastTrack.number;
                finishHeader();
            }
            transfer_ = std::move(out);
            clip(allocated);
            break;
        }

        case kReadHeader: {
            if (!needMedium()) break;
            const bool msf = command_[1] & 0x02;
            const uint32_t lba = be32(command_, 2);
            const size_t allocated = (size_t(command_[7]) << 8) | command_[8];
            if (lba >= disc_.leadOut()) {
                fail(kIllegalRequest, kAscAddressOutOfRange);
                break;
            }
            if (!disc_.userData(lba)) {
                fail(kIllegalRequest, kAscIllegalModeForTrack);
                break;
            }
            stopPlay();                                  // in the stop table
            transfer_.assign(8, 0);
            transfer_[0] = 0x01;                         // CD-ROM data mode 1
            if (msf) putMsf(transfer_, 4, lba);
            else putLba(transfer_, 4, lba);
            clip(allocated);
            break;
        }

        case kPlayAudio10:
        case kPlayAudioMsf:
        case kPlayAudioTrackIndex: {
            // no clock, no play
            if (!scheduler_) {
                fail(kIllegalRequest, kAscInvalidOpcode);
                break;
            }
            if (!needMedium()) break;
            // FFFFFFFFh: play from the optics (10.8.8, 10.8.9)
            settlePlay();
            const uint32_t here = opticsPosition();
            uint32_t from = 0, end = 0;
            if (opcode == kPlayAudio10) {
                // start block and length; zero plays nothing
                const uint32_t lba = be32(command_, 2);
                const uint32_t length = (uint32_t(command_[7]) << 8) | command_[8];
                from = lba == 0xFFFFFFFFu ? here : lba;
                end = from + length;
            } else if (opcode == kPlayAudioMsf) {
                // start and end msf; equal plays nothing
                const bool current = command_[3] == 0xFF && command_[4] == 0xFF &&
                                     command_[5] == 0xFF;
                if (current) from = here;
                else if (!msfToLba(command_[3], command_[4], command_[5], from)) {
                    fail(kIllegalRequest, kAscAddressOutOfRange);
                    break;
                }
                if (!msfToLba(command_[6], command_[7], command_[8], end) || end < from) {
                    fail(kIllegalRequest, kAscInvalidFieldInCdb);
                    break;
                }
            } else {
                // play audio track/index (scsi-2)
                const CdTrack* first = disc_.track(command_[4]);
                const unsigned lastNumber = disc_.tracks().back().number;
                const CdTrack* last = disc_.track(std::min<unsigned>(command_[7], lastNumber));
                if (!first || !last || last->number < first->number) {
                    fail(kIllegalRequest, kAscInvalidFieldInCdb);
                    break;
                }
                from = command_[5] == 0 ? first->pregap : first->start;
                end = last->end;
            }
            if (end == from) {
                stopPlay();
                break;
            }
            // a refused play leaves the current one
            startPlay(from, end);
            break;
        }

        case kPauseResume: {
            // resume bit; no play is check condition (10.8.7)
            if (!needMedium()) break;
            settlePlay();
            const bool resume = command_[8] & 0x01;
            if (!playing_) {
                fail(kIllegalRequest, kAscCommandSequenceError);
                break;
            }
            if (resume && paused_) {
                // resume after the last block played
                paused_ = false;
                playFrom_ = heldAt_;
                playT0_ = now();
                if (playFrom_ >= playEnd_) settlePlay();
            } else if (!resume && !paused_) {
                // hold after the current block
                heldAt_ = std::min(playedAt(now()) + 1, playEnd_);
                paused_ = true;
            }
            break;
        }

        case kReadSubChannel: {
            // read sub-channel fields (10.8.18)
            if (!needMedium()) break;
            const bool msf = command_[1] & 0x02;
            const bool subQ = command_[2] & 0x40;
            const uint8_t format = command_[3];
            const size_t allocated = (size_t(command_[7]) << 8) | command_[8];
            if ((subQ && format != kSubChannelCurrentPosition) || command_[6] != 0) {
                fail(kIllegalRequest, kAscInvalidFieldInCdb);
                break;
            }
            settlePlay();
            const AudioStatus status = audioStatus();
            // completion statuses reported once
            if (!playing_) finished_ = AudioStatus::None;
            transfer_.assign(4, 0);
            transfer_[1] = uint8_t(status);
            if (subQ) {
                transfer_[3] = uint8_t(kCurrentPositionBytes);
                transfer_.resize(4 + kCurrentPositionBytes, 0);
                const uint32_t at = opticsPosition();
                const CdTrack* t = disc_.trackAt(at);
                if (!t) t = &disc_.tracks().back();
                transfer_[4] = kSubChannelCurrentPosition;
                transfer_[5] = adrControl(*t);
                transfer_[6] = t->number;
                transfer_[7] = at < t->start ? 0 : 1;            // index
                const bool pregap = at < t->start;
                const uint32_t relative = pregap ? t->start - at : at - t->start;
                if (msf) {
                    putMsf(transfer_, 8, at);
                    putRelativeMsf(transfer_, 12, relative);
                } else {
                    putLba(transfer_, 8, at);
                    // before index 1, negative
                    putLba(transfer_, 12, pregap ? uint32_t(-int64_t(relative)) : relative);
                }
            }
            clip(allocated);
            break;
        }

        default:
            // cd-da, speed, and anything unlisted
            fail(kIllegalRequest, kAscInvalidOpcode);
            break;
    }

    finish();
}

}  // namespace happymac
