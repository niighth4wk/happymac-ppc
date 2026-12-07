// gcr_codec.hpp - the parts of a macintosh gcr track common to every drive
// references: SWIM Chip User's Reference rev 1.5 pp. 5-6; IWM Design Spec; uPD72070 Specification

#pragma once

#include <cstdint>
#include <vector>

#include "happymac/media/gcr_disk.hpp"

namespace happymac::gcr {

// a self-sync nibble: $FF, ten bit cells
inline constexpr uint8_t kSync = 0xFF;

inline void appendSync(std::vector<GcrNibble>& out, unsigned count) {
    for (unsigned i = 0; i < count; ++i)
        out.push_back(GcrNibble{kSync, GcrDisk::kSyncCells});
}

inline void appendByte(std::vector<GcrNibble>& out, uint8_t value) {
    out.push_back(GcrNibble{value, GcrDisk::kNibbleCells});
}

// the six-and-two table (SWIM reference page 5)
inline constexpr uint8_t kSixAndTwo[64] = {
    0x96, 0x97, 0x9A, 0x9B, 0x9D, 0x9E, 0x9F, 0xA6,
    0xA7, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0xB2, 0xB3,
    0xB4, 0xB5, 0xB6, 0xB7, 0xB9, 0xBA, 0xBB, 0xBC,
    0xBD, 0xBE, 0xBF, 0xCB, 0xCD, 0xCE, 0xCF, 0xD3,
    0xD6, 0xD7, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE,
    0xDF, 0xE5, 0xE6, 0xE7, 0xE9, 0xEA, 0xEB, 0xEC,
    0xED, 0xEE, 0xEF, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6,
    0xF7, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF,
};

// the table reversed; kNotData for a mark, gap or damage
inline constexpr uint8_t kNotData = 0xFF;
inline uint8_t sixAndTwoOf(uint8_t encoded) {
    static uint8_t inverse[256];
    static const bool built = [] {
        for (unsigned i = 0; i < 256; ++i) inverse[i] = kNotData;
        for (unsigned i = 0; i < 64; ++i) inverse[kSixAndTwo[i]] = uint8_t(i);
        return true;
    }();
    (void)built;
    return inverse[encoded];
}

// marks and bit-slip bytes (page 6)
inline constexpr uint8_t kAddressMark[3] = {0xD5, 0xAA, 0x96};
inline constexpr uint8_t kDataMark[3] = {0xD5, 0xAA, 0xAD};
inline constexpr uint8_t kFieldEnd[2] = {0xDE, 0xAA};

// one data field: twelve tag bytes and the sector
inline constexpr unsigned kFieldBytes = GcrDisk::kTagSize + GcrDisk::kSectorSize;

// the data field checksum (page 6); one routine both ways
struct DataChecksum {
    unsigned a = 0, b = 0, c = 0;

    // one group through the checksum; fills plain or masked
    void group(uint8_t* plain, uint8_t* masked, unsigned count, bool encoding) {
        unsigned carry = (c >> 7) & 1u;
        c = ((c << 1) | carry) & 0xFFu;  // rotate left, not through the carry

        unsigned* accumulator[3] = {&a, &b, &c};
        for (unsigned i = 0; i < count; ++i) {
            // C, A, B mask the bytes, each as the last step left it
            const unsigned m = (i == 0) ? c : (i == 1 ? a : b);
            if (encoding) masked[i] = static_cast<uint8_t>(plain[i] ^ m);
            else plain[i] = static_cast<uint8_t>(masked[i] ^ m);
            const unsigned sum = *accumulator[i] + plain[i] + carry;
            *accumulator[i] = sum & 0xFFu;
            carry = sum >> 8;
        }
    }
};

// the address field; side in bit 11, track in 0-10 (uPD72070 1.3.1.1)
inline void appendAddressField(std::vector<GcrNibble>& out, unsigned track,
                               unsigned sector, unsigned side, uint8_t format) {
    const uint8_t trackLow = static_cast<uint8_t>(track & 0x3F);
    const uint8_t sectorByte = static_cast<uint8_t>(sector & 0x3F);
    const uint8_t sideByte =
        static_cast<uint8_t>(((side & 1u) << 5) | ((track >> 6) & 0x1F));
    // checksum: the four bytes before, exclusive-ORed
    const uint8_t checksum =
        static_cast<uint8_t>((trackLow ^ sectorByte ^ sideByte ^ format) & 0x3F);

    for (uint8_t b : kAddressMark) appendByte(out, b);
    appendByte(out, kSixAndTwo[trackLow]);
    appendByte(out, kSixAndTwo[sectorByte]);
    appendByte(out, kSixAndTwo[sideByte]);
    appendByte(out, kSixAndTwo[format & 0x3F]);
    appendByte(out, kSixAndTwo[checksum]);
    for (uint8_t b : kFieldEnd) appendByte(out, b);
}

// the data field: marks, sector, 699 nibbles, checksum, slips
inline void appendDataField(std::vector<GcrNibble>& out, unsigned sector,
                     const uint8_t* tag, const uint8_t* data) {
    for (uint8_t b : kDataMark) appendByte(out, b);
    appendByte(out, kSixAndTwo[sector & 0x3F]);

    uint8_t bytes[kFieldBytes];
    for (unsigned i = 0; i < GcrDisk::kTagSize; ++i) bytes[i] = tag[i];
    for (unsigned i = 0; i < GcrDisk::kSectorSize; ++i)
        bytes[GcrDisk::kTagSize + i] = data[i];

    DataChecksum sum;
    std::vector<uint8_t> nibbles;
    nibbles.reserve(700);

    for (unsigned index = 0; index < kFieldBytes; index += 3) {
        const unsigned count = (kFieldBytes - index) < 3 ? (kFieldBytes - index) : 3;
        uint8_t plain[3] = {}, masked[3] = {};
        for (unsigned i = 0; i < count; ++i) plain[i] = bytes[index + i];
        sum.group(plain, masked, count, true);

        const uint8_t top = static_cast<uint8_t>((((masked[0] >> 6) & 3) << 4) |
                                                 (((masked[1] >> 6) & 3) << 2) |
                                                 ((masked[2] >> 6) & 3));
        nibbles.push_back(top);
        for (unsigned i = 0; i < count; ++i)
            nibbles.push_back(static_cast<uint8_t>(masked[i] & 0x3F));
    }

    for (uint8_t n : nibbles) appendByte(out, kSixAndTwo[n & 0x3F]);

    // four checksum nibbles, as 762 nyble times require
    const uint8_t top = static_cast<uint8_t>((((sum.a >> 6) & 3) << 4) |
                                             (((sum.b >> 6) & 3) << 2) |
                                             ((sum.c >> 6) & 3));
    appendByte(out, kSixAndTwo[top & 0x3F]);
    appendByte(out, kSixAndTwo[sum.a & 0x3F]);
    appendByte(out, kSixAndTwo[sum.b & 0x3F]);
    appendByte(out, kSixAndTwo[sum.c & 0x3F]);
    for (uint8_t b2 : kFieldEnd) appendByte(out, b2);
}

// nibbles onto the ring, msb first (IWM)
inline void layDown(GcrTrack& out, const std::vector<GcrNibble>& nibbles,
             uint32_t cells) {
    out.resizeCells(cells);
    uint32_t at = 0;
    for (const GcrNibble& n : nibbles) {
        for (unsigned b = 0; b < 8; ++b)
            out.setCell(at + b, ((n.value >> (7u - b)) & 1u) != 0);
        // a self-sync's two extra cells carry no transition
        at += n.cells;
    }
}

}  // namespace happymac::gcr
