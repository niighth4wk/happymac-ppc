// twiggy_disk.hpp - the 5.25-inch twiggy disk of the macintosh prototype
// references: Lisa Theory of Operations (June 1983) ch. 6.3, 9; the prototype's own ROM

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "happymac/media/gcr_disk.hpp"

namespace happymac {

// 46 tracks, two sides; zoned sectors (the rom's table)
// the sector is the macintosh's gcr sector
// the address field: track, sector, side, volume
class TwiggyDisk {
public:
    static constexpr unsigned kSectorSize = 512;
    static constexpr unsigned kTagSize = 12;

    // tracks 0-45 hold data; -1 is the speed track
    static constexpr unsigned kDataTracks = 46;
    static constexpr unsigned kSurfaceTracks = kDataTracks + 1;

    // the rom's zone table: 851 sectors a side
    struct Zone {
        unsigned tracks;
        unsigned sectors;
    };
    static constexpr Zone kZones[] = {
        {4, 22}, {7, 21}, {6, 20}, {6, 19}, {6, 18}, {6, 17}, {7, 16}, {4, 15},
    };
    static constexpr unsigned kZoneCount = 8;

    // 6220 cells a sector, from the rom's speed servo
    static constexpr unsigned kSectorSpacingCells = 6220;
    // 32 sync bytes before the header, 5 before the data
    static constexpr unsigned kHeaderSyncBytes = 32;
    static constexpr unsigned kDataSyncBytes = 5;
    // ten $A9 speed bytes before sector 0
    static constexpr unsigned kSpeedSyncBytes = 10;
    // the volume field: 2 = mac
    static constexpr uint8_t kVolumeMac = 2;

    // sectors in a track, and its first sector on the side
    static unsigned sectorsPerTrack(unsigned track);
    static unsigned firstSectorOfTrack(unsigned track);
    static constexpr unsigned kSectorsPerSide = 851;
    static constexpr unsigned kSectorsPerDisk = 2 * kSectorsPerSide;
    static constexpr size_t kImageBytes = size_t(kSectorsPerDisk) * kSectorSize;

    // the driver splits blocks at 851; head 0 has side field 1
    static constexpr unsigned sideFieldOfHead(unsigned head) {
        return head == 0 ? 1u : 0u;
    }

    TwiggyDisk() = default;
    TwiggyDisk(std::string name, std::vector<uint8_t> image);

    // a raw image of 1,702 sectors, no tags
    static std::optional<TwiggyDisk> load(std::string name, const std::string& path);

    const std::string& name() const { return name_; }
    const std::string& path() const { return path_; }
    bool valid() const { return !image_.empty(); }

    // head's surface at track -1 to 45, decoded after writes
    const GcrTrack& track(int track, unsigned head);
    GcrTrack& surface(int track, unsigned head);

    // lay one bit cell; the view is rebuilt lazily
    void writeCell(int track, unsigned head, uint32_t cell, bool one);

    bool dirty() const { return dirty_; }

    struct DecodedSector {
        int track = 0;
        unsigned side = 0;
        unsigned sector = 0;
        uint8_t tag[kTagSize] = {};
        uint8_t data[kSectorSize] = {};
    };
    std::vector<DecodedSector> decodeTrack(int track, unsigned head);

    struct FlushResult {
        unsigned decoded = 0;
        unsigned changed = 0;
        unsigned tracks = 0;
        unsigned expected = 0;
    };
    // decode written tracks, write the file
    std::optional<FlushResult> flush();

    const std::vector<uint8_t>& image() const { return image_; }

private:
    static unsigned indexOf(int track) { return unsigned(track + 1); }
    void encodeTrack(int track, unsigned head);
    // a sector's image offset, or -1
    long sectorOffset(int track, unsigned sideField, unsigned sector) const;

    std::string name_;
    std::string path_;
    std::vector<uint8_t> image_;
    // tags, kept for the session only
    std::vector<uint8_t> tags_;
    bool dirty_ = false;
    GcrTrack encoded_[kSurfaceTracks][2];
    bool written_[kSurfaceTracks][2] = {};
};

}  // namespace happymac
