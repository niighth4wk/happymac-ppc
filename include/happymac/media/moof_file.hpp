// moof_file.hpp - the moof container: each track's bit stream as read
// references: MOOF Disk Image Reference 1.0 (Applesauce, 2022)

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace happymac::moof {

// --- the file's layout (moof reference) ---

inline constexpr uint8_t kSignature[8] = {'M', 'O', 'O', 'F', 0xFF, 0x0A, 0x0D, 0x0A};
inline constexpr size_t kHeaderBytes = 12;      // signature, crc
inline constexpr size_t kChunkHeaderBytes = 8;  // id, size
inline constexpr size_t kBlockBytes = 512;
inline constexpr size_t kInfoBytes = 60;
inline constexpr size_t kMapEntries = 160;      // track 0 side 0, side 1, ...
inline constexpr size_t kTrkBytes = 8;          // start block, blocks, bits
inline constexpr size_t kTrkEntries = 160;
inline constexpr size_t kFirstBitsBlock = 3;
inline constexpr uint8_t kBlankTrack = 0xFF;
inline constexpr unsigned kTracks = 80;

// info chunk fields, from the chunk's data
inline constexpr size_t kInfoVersion = 0, kInfoDiskType = 1, kInfoWriteProtected = 2,
                        kInfoSynchronized = 3, kInfoBitTiming = 4, kInfoCreator = 5,
                        kInfoLargestTrack = 38, kInfoFluxBlock = 40,
                        kInfoLargestFlux = 42;
inline constexpr size_t kCreatorBytes = 32;

// disk types: 400k, 800k, 1.44m, twiggy
inline constexpr uint8_t kDiskSsdd = 1, kDiskDsdd = 2, kDiskDshd = 3;
// 125 ns units: gcr is 16, mfm 8
inline constexpr uint8_t kGcrBitTiming = 16, kMfmBitTiming = 8;

constexpr uint32_t chunkId(const char (&s)[5]) {
    return uint32_t(uint8_t(s[0])) | uint32_t(uint8_t(s[1])) << 8 |
           uint32_t(uint8_t(s[2])) << 16 | uint32_t(uint8_t(s[3])) << 24;
}
inline constexpr uint32_t kInfo = chunkId("INFO"), kTmap = chunkId("TMAP"),
                          kTrks = chunkId("TRKS"), kFlux = chunkId("FLUX");

// all little-endian
inline uint16_t le16(const std::vector<uint8_t>& f, size_t at) {
    return uint16_t(f[at] | f[at + 1] << 8);
}
inline uint32_t le32(const std::vector<uint8_t>& f, size_t at) {
    return uint32_t(f[at]) | uint32_t(f[at + 1]) << 8 |
           uint32_t(f[at + 2]) << 16 | uint32_t(f[at + 3]) << 24;
}
inline void put16(std::vector<uint8_t>& f, size_t at, uint16_t v) {
    f[at] = uint8_t(v);
    f[at + 1] = uint8_t(v >> 8);
}
inline void put32(std::vector<uint8_t>& f, size_t at, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) f[at + i] = uint8_t(v >> (8 * i));
}

// whether the file starts with the signature
bool isMoof(const std::vector<uint8_t>& file);

// the reference's crc: crc-32, reflected (appendix a)
uint32_t crc32(const uint8_t* p, size_t n);

struct Chunk {
    size_t at = 0;    // its data
    size_t size = 0;
};

// the chunk with this id, if the walk reaches it whole
bool findChunk(const std::vector<uint8_t>& f, uint32_t id, Chunk& out);

// a checked file: crc, the three chunks, no flux tracks
struct Layout {
    Chunk info, tmap, trks;
    uint8_t type = 0;
    uint8_t bitTiming = 0;
    bool writeProtected = false;
};
std::optional<Layout> read(const std::vector<uint8_t>& file);

// one track's bits; blank when the map says none were written
struct TrackBits {
    bool blank = true;
    size_t start = 0;   // byte offset of its first bit
    uint32_t bits = 0;
};
// nullopt when the entry points outside the file
std::optional<TrackBits> trackBits(const std::vector<uint8_t>& file,
                                   const Layout& layout, unsigned track,
                                   unsigned side);
// bit i of a track, high bit first (the reference, trks chunk)
inline bool bit(const std::vector<uint8_t>& file, const TrackBits& t, uint32_t i) {
    return ((file[t.start + i / 8u] >> (7u - i % 8u)) & 1u) != 0;
}

// the file again: old's info and other chunks, these tracks
// cells(t, s) == 0 writes a blank track
std::vector<uint8_t> build(const std::vector<uint8_t>& old, unsigned sides,
                           const std::function<uint32_t(unsigned, unsigned)>& cells,
                           const std::function<bool(unsigned, unsigned, uint32_t)>& cell);

// a disk no track of which was ever written
std::vector<uint8_t> blank(uint8_t diskType, uint8_t bitTiming);

}  // namespace happymac::moof
