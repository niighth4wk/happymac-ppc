// gcr_disk.hpp - a macintosh gcr floppy disk as bit cells
// references: Inside Macintosh Vol II, The Disk Driver; SWIM Chip User's Reference rev 1.5 p. 6; Apple memo, Macintosh versus IIgs Sector Sizes (2 May 1988)

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac {

// one nibble: its byte, and the bit cells it takes
// self-sync bytes are ten cells, ordinary ones eight
struct GcrNibble {
    uint8_t value = 0;
    uint8_t cells = 8;
};

// the iwm's read data separator (IWM Design Spec sheet 6)
// windows in clock periods between transitions: 8M 8-23, 24-39, 40-55;
// 7M 7-20, 21-34, 35-48; each window without a transition shifts a zero
struct GcrSeparator {
    uint8_t clksPerCell = 16;  ///< the controller's clocks in one medium cell
    bool eightMhz = true;      ///< mode bit 4: 8M windows, else 7M

    // the last clock of window k (from 1)
    uint32_t windowEnd(uint32_t k) const {
        return eightMhz ? 16u * k + 7u : 14u * k + 6u;
    }
    // the window a transition n clocks after the last one falls in
    // n is never below window 1: a cell is at least 8 clocks
    uint32_t windowOf(uint32_t n) const {
        const uint32_t k = eightMhz ? (n + 8u) / 16u : (n + 7u) / 14u;
        return k == 0 ? 1u : k;
    }
    bool operator==(const GcrSeparator& o) const {
        return clksPerCell == o.clksPerCell && eightMhz == o.eightMhz;
    }
    bool operator!=(const GcrSeparator& o) const { return !(*this == o); }
};

// a track is a ring of bit cells; nibbles are derived
struct GcrTrack {
    uint32_t cells = 0;  // bit cells in one revolution

    std::vector<GcrNibble> nibbles;     ///< derived: what the shifter latches
    std::vector<uint32_t> cellOffset;   ///< derived: start cell of each nibble
    // the derived view is stale; rebuilt lazily
    bool stale = false;

    bool empty() const { return nibbles.empty(); }

    // whether cell i carries a transition; wraps
    bool cell(uint32_t i) const {
        if (cells == 0) return false;
        i %= cells;
        return (bits_[i >> 3] >> (i & 7u)) & 1u;
    }
    void setCell(uint32_t i, bool one) {
        if (cells == 0) return;
        i %= cells;
        const uint8_t mask = static_cast<uint8_t>(1u << (i & 7u));
        if (one) bits_[i >> 3] |= mask;
        else bits_[i >> 3] &= static_cast<uint8_t>(~mask);
    }

    // count cells, no transitions
    void resizeCells(uint32_t count) {
        cells = count;
        bits_.assign((count + 7u) / 8u, 0u);
    }

    // the nibble under the head, cell cells past the index
    size_t indexAtCell(uint32_t cell) const;

    // rebuild the view by the iwm's separator and shift-register rule
    void decode(const GcrSeparator& separator = GcrSeparator{});
    // the separator the view was built with
    GcrSeparator decodedWith;

private:
    std::vector<uint8_t> bits_;
};

// a gcr floppy: sector image to surface and back
// zones of 12 to 8 sectors (IM II); 762 nyble sectors, 2:1 (1988 memo)
// sector layout from the SWIM reference; the gap is 28 nybles
// format byte: interleave, $20 double-sided
class GcrDisk {
public:
    static constexpr unsigned kSectorSize = 512;
    // twelve tag bytes a sector
    static constexpr unsigned kTagSize = 12;
    static constexpr unsigned kTracks = 80;

    // cells in an ordinary and a self-sync nibble
    static constexpr unsigned kNibbleCells = 8;
    static constexpr unsigned kSyncCells = 10;

    // an 800K sector: 762 nyble times, data 716 (1988 memo)
    static constexpr unsigned kSectorNibbleTimes = 762;
    static constexpr unsigned kDataFieldNibbleTimes = 716;

    // 6221 cells a sector, gap included, from the rom's speed table
    static constexpr unsigned kSectorSpacingCells = 6221;
    // six self-sync bytes before each field (page 6)
    static constexpr unsigned kSyncBytes = 6;
    // 2:1 interleave (1988 memo)
    static constexpr unsigned kInterleave = 2;

    // five zones of sixteen tracks (IM II)
    static unsigned sectorsPerTrack(unsigned track) {
        if (track < 16) return 12;
        if (track < 32) return 11;
        if (track < 48) return 10;
        if (track < 64) return 9;
        return 8;
    }

    // a track's first logical sector, one side
    static unsigned firstSectorOfTrack(unsigned track) {
        unsigned total = 0;
        for (unsigned t = 0; t < track; ++t) total += sectorsPerTrack(t);
        return total;
    }

    // sectors on one side: 800
    static unsigned sectorsPerSide() { return firstSectorOfTrack(kTracks); }

    // logical sector in each physical slot
    static std::vector<unsigned> interleaveOrder(unsigned sectors,
                                                 unsigned interleave);

    GcrDisk() = default;
    GcrDisk(std::string name, std::vector<uint8_t> image, unsigned sides);

    // load a raw image (400K, 800K), disk copy 4.2 with tags,
    // or a moof bit stream of each track
    static std::optional<GcrDisk> load(std::string name, const std::string& path);

    // written back in the container it came in
    enum class Container { Raw, DiskCopy42, Moof };
    Container container() const { return container_; }

    // the image says the disk's tab is set (moof's info chunk)
    bool writeProtected() const { return writeProtected_; }

    // disk copy 4.2's checksum
    static uint32_t diskCopyChecksum(const uint8_t* bytes, size_t length);

    const std::string& name() const { return name_; }
    unsigned sides() const { return sides_; }
    bool valid() const { return sides_ != 0; }
    // the file a write goes back to
    const std::string& path() const { return path_; }

    // one side's track, decoded again after writes
    const GcrTrack& track(unsigned track, unsigned side);

    // the surface, undecoded, for a write in progress
    GcrTrack& surface(unsigned track, unsigned side);

    // --- what the head does to it ---

    // lay one bit cell; nothing reaches the file until flush
    void writeCell(unsigned track, unsigned side, uint32_t cell, bool one);

    // written since the last flush
    bool dirty() const { return dirty_; }

    // sectors decoded whole, and how many changed
    struct FlushResult {
        unsigned decoded = 0;
        unsigned changed = 0;
        unsigned tracks = 0;
        unsigned expected = 0;
    };

    // decode written tracks into the image, write the file
    // an unreadable track leaves the image alone
    std::optional<FlushResult> flush();

    // one track's whole sectors, for tests
    struct DecodedSector {
        unsigned track = 0;
        unsigned side = 0;
        unsigned sector = 0;
        uint8_t tag[kTagSize] = {};
        uint8_t data[kSectorSize] = {};
    };
    std::vector<DecodedSector> decodeTrack(unsigned track, unsigned side);

    // the sector image as it stands
    const std::vector<uint8_t>& image() const { return image_; }

private:
    void encodeTrack(unsigned track, unsigned side);
    // a decoded sector into the image and tags; true if it changed them
    bool storeSector(const DecodedSector& sector);
    static std::optional<GcrDisk> loadMoof(std::string name,
                                           const std::string& path,
                                           std::vector<uint8_t> file);
    // the moof file again, with every track's cells as they are now
    std::vector<uint8_t> buildMoof() const;

    std::string name_;
    std::string path_;
    std::vector<uint8_t> image_;
    // twelve tag bytes a sector; empty for raw
    std::vector<uint8_t> tags_;
    Container container_ = Container::Raw;
    // the container's disk name
    std::string containerName_;
    // disk copy's format byte, kept for write-back
    uint8_t diskCopyFormat_ = 0;
    uint8_t diskCopyEncoding_ = 0;
    unsigned sides_ = 0;
    bool dirty_ = false;
    // encoded lazily and kept
    GcrTrack encoded_[kTracks][2];
    bool written_[kTracks][2] = {};

    // --- moof ---
    bool writeProtected_ = false;
    // the file as read: its info and other chunks are kept
    std::vector<uint8_t> moofFile_;
    // a track the image left blank and nothing has written
    bool blank_[kTracks][2] = {};
};

}  // namespace happymac
