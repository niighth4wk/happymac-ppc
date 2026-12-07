// twiggy_disk.cpp - the twiggy disk
// references: Lisa Theory of Operations ch. 6.3; the prototype's .Disk driver (Twiggy.ROM)

#include "happymac/media/twiggy_disk.hpp"

#include <algorithm>
#include <cstdio>

#include "happymac/core/file_io.hpp"

#include "happymac/media/gcr_codec.hpp"

namespace happymac {

using namespace gcr;

namespace {

constexpr unsigned kNibbleCells = GcrDisk::kNibbleCells;

// speed sync byte, $A9 (Kato 6.3.4)
constexpr uint8_t kSpeedSyncByte = 0xA9;

// pad byte after a field
constexpr uint8_t kPadByte = 0xFF;

// address field: four fields, their xor, checked by the rom
void appendTwiggyAddressField(std::vector<GcrNibble>& out, unsigned track,
                        unsigned sector, unsigned sideField, uint8_t volume) {
    const uint8_t n0 = static_cast<uint8_t>(track & 0x3F);
    const uint8_t n1 = static_cast<uint8_t>(sector & 0x3F);
    const uint8_t n2 = static_cast<uint8_t>(sideField & 0x3F);
    const uint8_t n3 = static_cast<uint8_t>(volume & 0x3F);
    const uint8_t checksum = static_cast<uint8_t>(n0 ^ n1 ^ n2 ^ n3);
    for (uint8_t b : kAddressMark) appendByte(out, b);
    for (uint8_t n : {n0, n1, n2, n3, checksum})
        appendByte(out, kSixAndTwo[n]);
    for (uint8_t b : kFieldEnd) appendByte(out, b);
}

}  // namespace

unsigned TwiggyDisk::sectorsPerTrack(unsigned track) {
    unsigned first = 0;
    for (const Zone& z : kZones) {
        if (track < first + z.tracks) return z.sectors;
        first += z.tracks;
    }
    return 0;
}

unsigned TwiggyDisk::firstSectorOfTrack(unsigned track) {
    unsigned total = 0;
    for (unsigned t = 0; t < track && t < kDataTracks; ++t)
        total += sectorsPerTrack(t);
    return total;
}

TwiggyDisk::TwiggyDisk(std::string name, std::vector<uint8_t> image)
    : name_(std::move(name)), image_(std::move(image)) {
    tags_.assign(size_t(kSectorsPerDisk) * kTagSize, 0u);
}

std::optional<TwiggyDisk> TwiggyDisk::load(std::string name,
                                           const std::string& path) {
    FILE* f = openFile(path, "rb");
    if (!f) return std::nullopt;
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (size != long(kImageBytes)) { std::fclose(f); return std::nullopt; }
    std::vector<uint8_t> image(static_cast<size_t>(size));
    const size_t read = std::fread(image.data(), 1, image.size(), f);
    std::fclose(f);
    if (read != image.size()) return std::nullopt;
    TwiggyDisk disk(std::move(name), std::move(image));
    disk.path_ = path;
    return disk;
}

long TwiggyDisk::sectorOffset(int track, unsigned sideField,
                              unsigned sector) const {
    if (track < 0 || track >= int(kDataTracks)) return -1;
    if (sideField > 1 || sector >= sectorsPerTrack(unsigned(track))) return -1;
    // side field 1 holds the first 851 blocks
    const unsigned base = sideField == 1 ? 0u : kSectorsPerSide;
    return long(base + firstSectorOfTrack(unsigned(track)) + sector);
}

const GcrTrack& TwiggyDisk::track(int track, unsigned head) {
    GcrTrack& s = surface(track, head);
    if (s.stale) { s.decode(); s.stale = false; }
    return s;
}

GcrTrack& TwiggyDisk::surface(int track, unsigned head) {
    if (track < -1) track = -1;
    if (track >= int(kDataTracks)) track = int(kDataTracks) - 1;
    head &= 1u;
    GcrTrack& s = encoded_[indexOf(track)][head];
    if (s.cells == 0) encodeTrack(track, head);
    return s;
}

void TwiggyDisk::writeCell(int track, unsigned head, uint32_t cell, bool one) {
    if (track < -1 || track >= int(kDataTracks)) return;
    head &= 1u;
    GcrTrack& s = encoded_[indexOf(track)][head];
    if (s.cells == 0) encodeTrack(track, head);
    if (s.cells == 0) return;
    if (s.cell(cell) == one) return;
    s.setCell(cell, one);
    written_[indexOf(track)][head] = true;
    dirty_ = true;
    s.stale = true;
}

void TwiggyDisk::encodeTrack(int track, unsigned head) {
    GcrTrack& out = encoded_[indexOf(track)][head];
    std::vector<GcrNibble> nibbles;

    if (track < 0) {
        // the speed track: a revolution of $A9
        const unsigned cells = sectorsPerTrack(0) * kSectorSpacingCells;
        for (unsigned i = 0; i + kNibbleCells <= cells; i += kNibbleCells)
            appendByte(nibbles, kSpeedSyncByte);
        layDown(out, nibbles, uint32_t(nibbles.size()) * kNibbleCells);
        out.decode();
        out.stale = false;
        return;
    }

    const unsigned sectors = sectorsPerTrack(unsigned(track));
    const unsigned sideField = sideFieldOfHead(head);
    static const uint8_t kNoTag[kTagSize] = {};
    static const uint8_t kBlank[kSectorSize] = {};

    // sectors in order; the driver needs no interleave
    for (unsigned sector = 0; sector < sectors; ++sector) {
        const size_t slotStart = nibbles.size();

        // ten $A9 before sector 0; pad elsewhere
        for (unsigned i = 0; i < kSpeedSyncBytes; ++i)
            appendByte(nibbles, sector == 0 ? kSpeedSyncByte : kPadByte);
        appendSync(nibbles, kHeaderSyncBytes);
        appendTwiggyAddressField(nibbles, unsigned(track), sector, sideField,
                           kVolumeMac);
        appendByte(nibbles, kPadByte);
        appendSync(nibbles, kDataSyncBytes);

        const long block = sectorOffset(track, sideField, sector);
        const size_t offset = block < 0 ? 0 : size_t(block) * kSectorSize;
        const uint8_t* data =
            (block >= 0 && offset + kSectorSize <= image_.size())
                ? &image_[offset] : kBlank;
        const size_t tagAt = block < 0 ? tags_.size() : size_t(block) * kTagSize;
        const uint8_t* tag =
            (tagAt + kTagSize <= tags_.size()) ? &tags_[tagAt] : kNoTag;
        appendDataField(nibbles, sector, tag, data);
        appendByte(nibbles, kPadByte);

        // the rest of the slot is pad
        uint32_t used = 0;
        for (size_t i = slotStart; i < nibbles.size(); ++i)
            used += nibbles[i].cells;
        while (used + kNibbleCells <= kSectorSpacingCells) {
            appendByte(nibbles, kPadByte);
            used += kNibbleCells;
        }
    }

    uint32_t cells = 0;
    for (const GcrNibble& n : nibbles) cells += n.cells;
    layDown(out, nibbles, cells);
    out.decode();
    out.stale = false;
}

std::vector<TwiggyDisk::DecodedSector> TwiggyDisk::decodeTrack(int track,
                                                              unsigned head) {
    std::vector<DecodedSector> found;
    if (track < 0 || track >= int(kDataTracks)) return found;
    GcrTrack& surfaceRef = surface(track, head);
    if (surfaceRef.stale) { surfaceRef.decode(); surfaceRef.stale = false; }
    const std::vector<GcrNibble>& n = surfaceRef.nibbles;
    const size_t count = n.size();
    if (count < 32) return found;
    auto at = [&](size_t i) { return n[i % count].value; };

    for (size_t i = 0; i < count; ++i) {
        if (at(i) != kAddressMark[0] || at(i + 1) != kAddressMark[1] ||
            at(i + 2) != kAddressMark[2])
            continue;
        uint8_t field[5];
        bool good = true;
        for (unsigned h = 0; h < 5; ++h) {
            field[h] = sixAndTwoOf(at(i + 3 + h));
            if (field[h] == kNotData) good = false;
        }
        if (!good) continue;
        if (uint8_t((field[0] ^ field[1] ^ field[2] ^ field[3]) & 0x3F) != field[4])
            continue;

        DecodedSector sector;
        sector.track = field[0];
        sector.sector = field[1];
        sector.side = field[2];
        if (sector.track != track || sector.side > 1 ||
            sector.sector >= sectorsPerTrack(unsigned(track)))
            continue;

        size_t d = i + 8;
        const size_t limit = i + 8 + 64;
        for (; d < limit; ++d)
            if (at(d) == kDataMark[0] && at(d + 1) == kDataMark[1] &&
                at(d + 2) == kDataMark[2])
                break;
        if (d >= limit) continue;
        if (sixAndTwoOf(at(d + 3)) != sector.sector) continue;

        size_t p = d + 4;
        DataChecksum sum;
        uint8_t bytes[kFieldBytes];
        good = true;
        for (unsigned index = 0; index < kFieldBytes && good; index += 3) {
            const unsigned c = (kFieldBytes - index) < 3 ? (kFieldBytes - index) : 3;
            const uint8_t top = sixAndTwoOf(at(p++));
            if (top == kNotData) { good = false; break; }
            uint8_t plain[3] = {}, masked[3] = {};
            for (unsigned k = 0; k < c; ++k) {
                const uint8_t low = sixAndTwoOf(at(p++));
                if (low == kNotData) { good = false; break; }
                const unsigned high = (top >> (4u - 2u * k)) & 3u;
                masked[k] = static_cast<uint8_t>(low | (high << 6));
            }
            if (!good) break;
            sum.group(plain, masked, c, false);
            for (unsigned k = 0; k < c; ++k) bytes[index + k] = plain[k];
        }
        if (!good) continue;
        const uint8_t top = sixAndTwoOf(at(p));
        const uint8_t ca = sixAndTwoOf(at(p + 1));
        const uint8_t cb = sixAndTwoOf(at(p + 2));
        const uint8_t cc = sixAndTwoOf(at(p + 3));
        if (top == kNotData || ca == kNotData || cb == kNotData || cc == kNotData)
            continue;
        if (sum.a != unsigned(ca | (((top >> 4) & 3u) << 6)) ||
            sum.b != unsigned(cb | (((top >> 2) & 3u) << 6)) ||
            sum.c != unsigned(cc | ((top & 3u) << 6)))
            continue;

        for (unsigned k = 0; k < kTagSize; ++k) sector.tag[k] = bytes[k];
        for (unsigned k = 0; k < kSectorSize; ++k)
            sector.data[k] = bytes[kTagSize + k];
        found.push_back(sector);
        i = d;
    }
    return found;
}

std::optional<TwiggyDisk::FlushResult> TwiggyDisk::flush() {
    FlushResult result;
    if (!dirty_) return result;

    for (int t = 0; t < int(kDataTracks); ++t) {
        for (unsigned head = 0; head < 2; ++head) {
            if (!written_[indexOf(t)][head]) continue;
            ++result.tracks;
            result.expected += sectorsPerTrack(unsigned(t));
            for (const DecodedSector& s : decodeTrack(t, head)) {
                ++result.decoded;
                const long block = sectorOffset(s.track, s.side, s.sector);
                if (block < 0) continue;
                const size_t offset = size_t(block) * kSectorSize;
                bool changed = false;
                for (unsigned k = 0; k < kSectorSize; ++k) {
                    if (image_[offset + k] == s.data[k]) continue;
                    image_[offset + k] = s.data[k];
                    changed = true;
                }
                const size_t tagAt = size_t(block) * kTagSize;
                for (unsigned k = 0; k < kTagSize; ++k) {
                    if (tags_[tagAt + k] == s.tag[k]) continue;
                    tags_[tagAt + k] = s.tag[k];
                    changed = true;
                }
                if (changed) ++result.changed;
            }
            written_[indexOf(t)][head] = false;
        }
    }
    dirty_ = false;

    if (path_.empty()) return result;
    FILE* f = openFile(path_, "r+b");
    if (!f) return std::nullopt;
    const size_t wrote = std::fwrite(image_.data(), 1, image_.size(), f);
    std::fclose(f);
    if (wrote != image_.size()) return std::nullopt;
    return result;
}

}  // namespace happymac
