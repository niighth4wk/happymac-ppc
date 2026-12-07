// mfm_disk.hpp - a macintosh mfm floppy disk: 720K or 1.44M
// references: SWIM Chip User's Reference rev 1.5 pp. 7-9, 23, 32-33; Macintosh Technical Note #272

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac {

// one byte as the ism delivers it, and whether a mark
// a mark is a missing clock pulse, not a value (page 7)
struct MfmByte {
    uint8_t value = 0;
    bool mark = false;
};

// a track of half-cell slots: clock, then data (page 7)
struct MfmTrack {
    // slots in one revolution; two per bit cell
    uint32_t slotCount = 0;

    std::vector<MfmByte> bytes;  // derived: what the ISM delivers
    std::vector<uint32_t> slotOffset;  // derived: first slot of each byte
    // stale view; see GcrTrack
    bool stale = false;

    bool empty() const { return bytes.empty(); }

    // whether slot i carries a transition; wraps
    bool cell(uint32_t i) const {
        if (slotCount == 0) return false;
        i %= slotCount;
        return (bits_[i >> 3] >> (i & 7u)) & 1u;
    }
    void setCell(uint32_t i, bool one) {
        if (slotCount == 0) return;
        i %= slotCount;
        const uint8_t mask = static_cast<uint8_t>(1u << (i & 7u));
        if (one) bits_[i >> 3] |= mask;
        else bits_[i >> 3] &= static_cast<uint8_t>(~mask);
    }

    void resizeSlots(uint32_t count) {
        slotCount = count;
        bits_.assign((count + 7u) / 8u, 0u);
    }

    // the byte under the head, slot slots past the index
    size_t indexAtSlot(uint32_t slot) const;

    // rebuild bytes from the surface, anchored on marks (page 23)
    // every place a sync and mark could lock a hunting chip
    void decode();

    // the byte at slot on that grid; mark if a clock is missing
    MfmByte byteAt(uint32_t slot, bool previousBit) const;

private:
    std::vector<uint8_t> bits_;
};

// an mfm floppy (SWIM reference; MTN #272 figure 6)
// no rotation rate is given; the end gap absorbs it
class MfmDisk {
public:
    static constexpr unsigned kSectorSize = 512;
    static constexpr unsigned kTracks = 80;
    static constexpr unsigned kSides = 2;

    // two slots to a bit cell
    static constexpr unsigned kSlotsPerCell = 2;
    static constexpr unsigned kSlotsPerByte = 8 * kSlotsPerCell;

    // MTN #272 figure 6's two mfm rows
    static constexpr unsigned kSectorsDoubleDensity = 18;  // 1440K, HD media
    static constexpr unsigned kSectorsSingleDensity = 9;    ///< 720K

    // $02 for both sizes
    static constexpr uint8_t kBlockSizeCode = 0x02;

    // page 8's track figure, in bytes
    static constexpr unsigned kGapToIndexBytes = 80;      ///< $4E
    static constexpr unsigned kSyncBytes = 12;            ///< $00
    static constexpr unsigned kGapToFirstSectorBytes = 50;///< $4E
    static constexpr unsigned kIntraSectorGapBytes = 22;  ///< $4E
    // 84 bytes single density, 101 double
    static constexpr unsigned kInterSectorGapSingle = 84;
    static constexpr unsigned kInterSectorGapDouble = 101;
    static constexpr uint8_t kGapByte = 0x4E;

    // marks: $A1 x3 then $FE or $FB; index $C2 x3 then $FC
    static constexpr uint8_t kMarkA1 = 0xA1;
    static constexpr uint8_t kMarkC2 = 0xC2;
    static constexpr uint8_t kAddressMarkByte = 0xFE;
    static constexpr uint8_t kDataMarkByte = 0xFB;
    static constexpr uint8_t kIndexMarkByte = 0xFC;

    // the end gap: zero, the one value that claims nothing
    static constexpr unsigned kTailGapBytes = 0;

    // mfm sectors count from 1 (MTN #272 page 7)
    static constexpr unsigned kFirstSectorNumber = 1;

    // bytes in one track, gaps and marks included
    static unsigned bytesPerTrack(unsigned sectors, bool doubleDensity);
    // slots in one revolution
    static uint32_t slotsPerTrack(unsigned sectors, bool doubleDensity) {
        return bytesPerTrack(sectors, doubleDensity) * kSlotsPerByte;
    }

    // page 9's crc: ccitt-16 from all ones, msb first
    static uint16_t crc(const uint8_t* bytes, size_t length,
                        uint16_t seed = 0xFFFF);

    MfmDisk() = default;
    MfmDisk(std::string name, std::vector<uint8_t> image, unsigned sectors);

    // a raw image or disk copy 4.2, 737280 or 1474560 bytes; no tags
    // or a 1.44m moof: each track's flux as read, blank ones too
    static std::optional<MfmDisk> load(std::string name, const std::string& path);

    // a moof says whether the disk's tab is set
    bool writeProtected() const { return writeProtected_; }
    bool moof() const { return !moofFile_.empty(); }
    // a track nothing was ever written to
    bool trackBlank(unsigned track, unsigned side) const {
        return track < kTracks && side < kSides && blank_[track][side];
    }

    const std::string& name() const { return name_; }
    const std::string& path() const { return path_; }
    bool valid() const { return sectors_ != 0; }
    unsigned sectorsPerSide() const { return sectors_; }
    // 1440K needs hd media (MTN #272)
    bool doubleDensity() const { return sectors_ == kSectorsDoubleDensity; }

    // one side's track, decoded again after writes
    const MfmTrack& track(unsigned track, unsigned side);
    // the surface, undecoded, for a write in progress
    MfmTrack& surface(unsigned track, unsigned side);

    // lay one slot; the view goes stale
    void writeCell(unsigned track, unsigned side, uint32_t slot, bool one);

    bool dirty() const { return dirty_; }
    // written since loaded
    bool trackWritten(unsigned track, unsigned side) const {
        return track < kTracks && side < kSides && written_[track][side];
    }

    struct FlushResult {
        unsigned decoded = 0;
        unsigned changed = 0;
        unsigned tracks = 0;
        unsigned expected = 0;
    };

    struct DecodedSector {
        unsigned track = 0;
        unsigned side = 0;
        unsigned sector = 0;
        uint8_t data[kSectorSize] = {};
    };

    // every whole sector, with both crcs checking
    std::vector<DecodedSector> decodeTrack(unsigned track, unsigned side);

    std::optional<FlushResult> flush();

    const std::vector<uint8_t>& image() const { return image_; }

private:
    void encodeTrack(unsigned track, unsigned side);
    static std::optional<MfmDisk> loadMoof(std::string name, const std::string& path,
                                           std::vector<uint8_t> file);
    std::vector<uint8_t> buildMoof() const;

    std::string name_;
    std::string path_;
    std::vector<uint8_t> image_;
    // disk copy 4.2 header fields, written back unchanged
    bool diskCopy_ = false;
    std::string containerName_;
    uint8_t diskCopyEncoding_ = 0;
    uint8_t diskCopyFormat_ = 0;
    unsigned sectors_ = 0;
    bool dirty_ = false;
    MfmTrack encoded_[kTracks][kSides];
    bool written_[kTracks][kSides] = {};
    // --- moof ---
    std::vector<uint8_t> moofFile_;
    bool blank_[kTracks][kSides] = {};
    bool writeProtected_ = false;
};

}  // namespace happymac
