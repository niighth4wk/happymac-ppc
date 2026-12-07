// moof_file.cpp - reading and writing the moof container
// references: MOOF Disk Image Reference 1.0 (Applesauce, 2022)

#include "happymac/media/moof_file.hpp"

#include <algorithm>
#include <cstring>

namespace happymac::moof {

bool isMoof(const std::vector<uint8_t>& file) {
    return file.size() >= sizeof kSignature &&
           std::equal(std::begin(kSignature), std::end(kSignature), file.begin());
}

uint32_t crc32(const uint8_t* p, size_t n) {
    uint32_t crc = ~0u;
    while (n--) {
        crc ^= *p++;
        for (unsigned k = 0; k < 8; ++k)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

bool findChunk(const std::vector<uint8_t>& f, uint32_t id, Chunk& out) {
    size_t at = kHeaderBytes;
    while (at + kChunkHeaderBytes <= f.size()) {
        const uint32_t found = le32(f, at);
        const size_t size = le32(f, at + 4);
        const size_t data = at + kChunkHeaderBytes;
        if (size > f.size() - data) return false;
        if (found == id) { out = {data, size}; return true; }
        at = data + size;
    }
    return false;
}

std::optional<Layout> read(const std::vector<uint8_t>& file) {
    if (!isMoof(file) || file.size() < kFirstBitsBlock * kBlockBytes)
        return std::nullopt;
    // a stored crc must agree; zero means none was made
    const uint32_t crc = le32(file, 8);
    if (crc != 0u &&
        crc32(file.data() + kHeaderBytes, file.size() - kHeaderBytes) != crc)
        return std::nullopt;

    Layout l;
    if (!findChunk(file, kInfo, l.info) || l.info.size < kInfoBytes ||
        !findChunk(file, kTmap, l.tmap) || l.tmap.size < kMapEntries ||
        !findChunk(file, kTrks, l.trks) || l.trks.size < kTrkEntries * kTrkBytes)
        return std::nullopt;
    if (file[l.info.at + kInfoVersion] < 1u) return std::nullopt;
    l.type = file[l.info.at + kInfoDiskType];
    l.bitTiming = file[l.info.at + kInfoBitTiming];
    l.writeProtected = file[l.info.at + kInfoWriteProtected] == 1u;

    // flux timings are not a ring of cells
    Chunk flux;
    if (le16(file, l.info.at + kInfoFluxBlock) != 0u &&
        le16(file, l.info.at + kInfoLargestFlux) != 0u &&
        findChunk(file, kFlux, flux)) {
        for (size_t i = 0; i < std::min(flux.size, kMapEntries); ++i)
            if (file[flux.at + i] != kBlankTrack) return std::nullopt;
    }
    return l;
}

std::optional<TrackBits> trackBits(const std::vector<uint8_t>& file,
                                   const Layout& layout, unsigned track,
                                   unsigned side) {
    TrackBits t;
    const uint8_t index = file[layout.tmap.at + track * 2u + side];
    if (index == kBlankTrack || index >= kTrkEntries) return t;
    const size_t trk = layout.trks.at + size_t(index) * kTrkBytes;
    t.start = size_t(le16(file, trk)) * kBlockBytes;
    const size_t blocks = le16(file, trk + 2);
    t.bits = le32(file, trk + 4);
    if (t.bits == 0u || t.start < kFirstBitsBlock * kBlockBytes ||
        (t.bits + 7u) / 8u > blocks * kBlockBytes ||
        t.start + (t.bits + 7u) / 8u > file.size())
        return std::nullopt;
    t.blank = false;
    return t;
}

std::vector<uint8_t> build(const std::vector<uint8_t>& old, unsigned sides,
                           const std::function<uint32_t(unsigned, unsigned)>& cells,
                           const std::function<bool(unsigned, unsigned, uint32_t)>& cell) {
    Chunk info;
    findChunk(old, kInfo, info);

    // header, info, tmap, then the trks entries and their blocks
    std::vector<uint8_t> out(kFirstBitsBlock * kBlockBytes, 0u);
    std::memcpy(out.data(), kSignature, sizeof kSignature);
    size_t at = kHeaderBytes;
    put32(out, at, kInfo);
    put32(out, at + 4, uint32_t(kInfoBytes));
    std::memcpy(&out[at + kChunkHeaderBytes], &old[info.at], kInfoBytes);
    at += kChunkHeaderBytes + kInfoBytes;
    put32(out, at, kTmap);
    put32(out, at + 4, uint32_t(kMapEntries));
    const size_t mapAt = at + kChunkHeaderBytes;
    std::memset(&out[mapAt], kBlankTrack, kMapEntries);
    at = mapAt + kMapEntries;
    const size_t trksHeader = at;
    put32(out, trksHeader, kTrks);
    const size_t entries = trksHeader + kChunkHeaderBytes;

    unsigned used = 0;
    size_t largest = 0;
    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned s = 0; s < sides; ++s) {
            const uint32_t count = cells(t, s);
            if (count == 0u) continue;
            const size_t bytes = (count + 7u) / 8u;
            const size_t blocks = (bytes + kBlockBytes - 1u) / kBlockBytes;
            const size_t start = out.size() / kBlockBytes;
            out.resize(out.size() + blocks * kBlockBytes, 0u);
            for (uint32_t i = 0; i < count; ++i)
                if (cell(t, s, i))
                    out[start * kBlockBytes + i / 8u] |= uint8_t(0x80u >> (i % 8u));
            const size_t trk = entries + size_t(used) * kTrkBytes;
            put16(out, trk, uint16_t(start));
            put16(out, trk + 2, uint16_t(blocks));
            put32(out, trk + 4, count);
            out[mapAt + t * 2u + s] = uint8_t(used);
            largest = std::max(largest, blocks);
            ++used;
        }
    }
    put32(out, trksHeader + 4, uint32_t(out.size() - entries));
    const size_t infoAt = kHeaderBytes + kChunkHeaderBytes;
    put16(out, infoAt + kInfoLargestTrack, uint16_t(largest));
    // no flux tracks are written
    put16(out, infoAt + kInfoFluxBlock, 0u);
    put16(out, infoAt + kInfoLargestFlux, 0u);

    // every other chunk (meta and any unknown) follows unchanged
    size_t walk = kHeaderBytes;
    while (walk + kChunkHeaderBytes <= old.size()) {
        const uint32_t id = le32(old, walk);
        const size_t size = le32(old, walk + 4);
        const size_t end = walk + kChunkHeaderBytes + size;
        if (end > old.size()) break;
        if (id != kInfo && id != kTmap && id != kTrks && id != kFlux)
            out.insert(out.end(), old.begin() + long(walk), old.begin() + long(end));
        walk = end;
    }

    put32(out, 8, crc32(out.data() + kHeaderBytes, out.size() - kHeaderBytes));
    return out;
}

std::vector<uint8_t> blank(uint8_t diskType, uint8_t bitTiming) {
    // an info chunk alone is enough for build to start from
    std::vector<uint8_t> seed(kHeaderBytes + kChunkHeaderBytes + kInfoBytes, 0u);
    std::memcpy(seed.data(), kSignature, sizeof kSignature);
    put32(seed, kHeaderBytes, kInfo);
    put32(seed, kHeaderBytes + 4, uint32_t(kInfoBytes));
    const size_t info = kHeaderBytes + kChunkHeaderBytes;
    seed[info + kInfoVersion] = 1;
    seed[info + kInfoDiskType] = diskType;
    seed[info + kInfoBitTiming] = bitTiming;
    // the creator, space padded (info chunk)
    static constexpr char kCreator[] = "HappyMac";
    std::memset(&seed[info + kInfoCreator], ' ', kCreatorBytes);
    std::memcpy(&seed[info + kInfoCreator], kCreator, sizeof kCreator - 1);
    return build(seed, diskType == kDiskSsdd ? 1u : 2u,
                 [](unsigned, unsigned) { return 0u; },
                 [](unsigned, unsigned, uint32_t) { return false; });
}

}  // namespace happymac::moof
