// cd_disc.hpp - a compact disc as the drive's optics see it
// references: Centris/Quadra 800 Developer Note appendix A (AppleCD 300i); Red Book, Yellow Book

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac {

// sectors from lba 0 to the lead-out, in data or audio tracks
// 2352 bytes a sector; mode 1 holds 2048; audio at 75 a second
// read from an iso image or a cue sheet with bin files
struct CdTrack {
    uint8_t number = 1;
    bool audio = false;
    // the track's first sector: index 0, then index 1
    uint32_t pregap = 0;
    uint32_t start = 0;
    // one past the last sector
    uint32_t end = 0;
    // the first sector stored in a file; pregaps are silence
    uint32_t stored = 0;
    size_t offset = 0;
    unsigned sectorBytes = 2048;
};

class CdDisc {
public:
    static constexpr unsigned kUserDataBytes = 2048;
    static constexpr unsigned kRawSectorBytes = 2352;
    // mode 1 header: 12 sync, 3 address, 1 mode
    static constexpr unsigned kRawDataOffset = 16;
    static constexpr unsigned kSamplesPerSector = kRawSectorBytes / 4;
    static constexpr unsigned kSectorsPerSecond = 75;
    static constexpr unsigned kSampleRate = kSamplesPerSector * kSectorsPerSecond;

    CdDisc() = default;
    // one mode 1 data track, as an iso; padded to a sector
    CdDisc(std::vector<uint8_t> iso);  // NOLINT: an ISO is a disc

    // an iso or a .cue and its files; why says why not
    static std::optional<CdDisc> open(const std::string& path, std::string* why = nullptr);

    const std::vector<CdTrack>& tracks() const { return tracks_; }
    uint32_t leadOut() const { return leadOut_; }
    bool hasAudio() const;
    // the track lba is in, pregap included; null past the end
    const CdTrack* trackAt(uint32_t lba) const;
    // track number, or null
    const CdTrack* track(unsigned number) const;

    // a data sector's 2048 bytes; null if not data
    const uint8_t* userData(uint32_t lba) const;
    // an audio sector, little-endian 16-bit stereo; null if not audio
    const uint8_t* audioSector(uint32_t lba) const;

private:
    std::vector<uint8_t> bytes_;
    std::vector<CdTrack> tracks_;
    uint32_t leadOut_ = 0;
    static const uint8_t kSilence[kRawSectorBytes];
    const uint8_t* stored(const CdTrack& t, uint32_t lba) const;
};

}  // namespace happymac
