// disk_copy.hpp - the disk copy 4.2 image container
// references: none; checked against Apple's own image files

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac::diskcopy {

// add each big-endian word, rotate right one; odd byte left out
inline uint32_t checksum(const uint8_t* bytes, size_t length) {
    uint32_t sum = 0;
    for (size_t i = 0; i + 1 < length; i += 2) {
        sum += (uint32_t(bytes[i]) << 8) | bytes[i + 1];
        sum = (sum >> 1) | (sum << 31);  // rotate right one
    }
    return sum;
}

// the 84-byte header: name, sizes, checksums, encoding, format, $0100
struct Header {
    static constexpr size_t kSize = 84;
    static constexpr uint16_t kMagic = 0x0100;

    uint32_t dataSize = 0, tagSize = 0, dataSum = 0, tagSum = 0;
    uint8_t encoding = 0, format = 0;
    std::string name;
};

inline uint32_t beLong(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
           (uint32_t(p[2]) << 8) | p[3];
}

// the header, if the file is this format
inline std::optional<Header> readHeader(const std::vector<uint8_t>& f) {
    if (f.size() <= Header::kSize) return std::nullopt;
    if (((uint16_t(f[0x52]) << 8) | f[0x53]) != Header::kMagic)
        return std::nullopt;

    Header h;
    h.dataSize = beLong(&f[0x40]);
    h.tagSize = beLong(&f[0x44]);
    h.dataSum = beLong(&f[0x48]);
    h.tagSum = beLong(&f[0x4C]);
    h.encoding = f[0x50];
    h.format = f[0x51];
    // the sizes must add up to the file
    if (Header::kSize + size_t(h.dataSize) + size_t(h.tagSize) != f.size())
        return std::nullopt;
    const unsigned nameLength = f[0] < 64 ? f[0] : 63;
    h.name.assign(reinterpret_cast<const char*>(&f[1]), nameLength);
    return h;
}

// the 84 header bytes for a disk written back
inline std::vector<uint8_t> buildHeader(const std::string& name,
                                        const std::vector<uint8_t>& data,
                                        const std::vector<uint8_t>& tags,
                                        size_t tagBytesPerSector,
                                        uint8_t encoding, uint8_t format) {
    std::vector<uint8_t> out(Header::kSize, 0);
    const unsigned nameLength = name.size() < 63 ? unsigned(name.size()) : 63u;
    out[0] = static_cast<uint8_t>(nameLength);
    for (unsigned i = 0; i < nameLength; ++i)
        out[1 + i] = static_cast<uint8_t>(name[i]);
    auto putLong = [&out](size_t at, uint32_t v) {
        out[at] = uint8_t(v >> 24);
        out[at + 1] = uint8_t(v >> 16);
        out[at + 2] = uint8_t(v >> 8);
        out[at + 3] = uint8_t(v);
    };
    putLong(0x40, uint32_t(data.size()));
    putLong(0x44, uint32_t(tags.size()));
    putLong(0x48, checksum(data.data(), data.size()));
    // the tag checksum skips the first twelve bytes
    putLong(0x4C, tags.size() > tagBytesPerSector
                      ? checksum(tags.data() + tagBytesPerSector,
                                 tags.size() - tagBytesPerSector)
                      : 0u);
    out[0x50] = encoding;
    out[0x51] = format;
    out[0x52] = 0x01;
    out[0x53] = 0x00;
    return out;
}

}  // namespace happymac::diskcopy
