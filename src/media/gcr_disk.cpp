// gcr_disk.cpp - a macintosh gcr floppy disk
// references: Inside Macintosh Vol II; SWIM Chip User's Reference pp. 5-6; IWM Design Spec; Apple memo of 2 May 1988

#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/moof_file.hpp"
#include "happymac/media/disk_copy.hpp"
#include "happymac/media/raw_floppy.hpp"
#include "happymac/core/file_io.hpp"
#include "happymac/media/gcr_codec.hpp"

#include <algorithm>
#include <cstdio>
#include <iterator>

namespace happymac {

size_t GcrTrack::indexAtCell(uint32_t cell) const {
    if (nibbles.empty()) return 0;
    if (cells != 0) cell %= cells;
    // the nibble the head is inside; wraps round the index
    const auto it = std::upper_bound(cellOffset.begin(), cellOffset.end(), cell);
    if (it == cellOffset.begin()) return nibbles.size() - 1;
    return static_cast<size_t>(it - cellOffset.begin()) - 1;
}

void GcrTrack::decode(const GcrSeparator& separator) {
    nibbles.clear();
    cellOffset.clear();
    decodedWith = separator;
    if (cells == 0) return;

    // a nibble is in when a one reaches the msb (sheet 4)
    // a window's zero is shifted in the cell its end falls in
    const uint32_t clks = separator.clksPerCell;
    uint8_t reg = 0;
    uint32_t since = 0;      // clocks since the last transition
    uint32_t zeros = 0;      // windows already shifted as zeros
    uint32_t start = 0;      // cell the nibble in progress began in
    bool recording = false;
    bool sawLatch = false;

    auto shift = [&](bool one, uint32_t at) {
        reg = static_cast<uint8_t>((reg << 1) | (one ? 1u : 0u));
        if (!(reg & 0x80u)) return;
        sawLatch = true;
        if (recording) {
            // a self-sync latches on its eighth bit; its zeros start the next
            const uint32_t first = start <= at ? start : at;
            const uint32_t length = at + 1u - first;
            nibbles.push_back(GcrNibble{
                reg, static_cast<uint8_t>(length > 255u ? 255u : length)});
            cellOffset.push_back(first % cells);
        }
        reg = 0;
        start = at + 1u;
    };

    // round once so the alignment converges, then record a revolution
    for (uint32_t i = 0; i < 2u * cells; ++i) {
        if (i == cells) {
            if (!sawLatch) break;  // no latch at all: an unformatted disk
            recording = true;
        }
        since += clks;
        if (cell(i % cells)) {
            const uint32_t window = separator.windowOf(since);
            for (; zeros + 1u < window; ++zeros) shift(false, i);
            shift(true, i);
            since = 0;
            zeros = 0;
        } else {
            for (; separator.windowEnd(zeros + 1u) < since + clks / 2u; ++zeros)
                shift(false, i);
        }
    }
    if (nibbles.empty()) return;

    // rotate the offsets to ascend from the index
    const auto pivot = std::min_element(cellOffset.begin(), cellOffset.end());
    const size_t at = static_cast<size_t>(pivot - cellOffset.begin());
    if (at != 0) {
        std::rotate(cellOffset.begin(), cellOffset.begin() + at,
                    cellOffset.end());
        std::rotate(nibbles.begin(), nibbles.begin() + at, nibbles.end());
    }
}

std::vector<unsigned> GcrDisk::interleaveOrder(unsigned sectors,
                                               unsigned interleave) {
    // logical sectors dealt interleave slots apart
    std::vector<unsigned> order(sectors, sectors);  // sectors means empty
    if (sectors == 0) return order;
    unsigned slot = 0;
    for (unsigned logical = 0; logical < sectors; ++logical) {
        while (order[slot] != sectors) slot = (slot + 1) % sectors;
        order[slot] = logical;
        slot = (slot + (interleave ? interleave : 1)) % sectors;
    }
    return order;
}

using namespace gcr;

namespace {

// format byte: $20 double-sided, low bits the interleave
constexpr uint8_t kFormatDoubleSided = 0x20;

// field sizes counted, to size the gap from the budget
unsigned fieldNibbleCount(bool address) {
    std::vector<GcrNibble> probe;
    static const uint8_t kZero[kFieldBytes] = {};
    if (address)
        appendAddressField(probe, 0, 0, 0, 0);
    else
        appendDataField(probe, 0, kZero, kZero);
    return static_cast<unsigned>(probe.size());
}

}  // namespace

GcrDisk::GcrDisk(std::string name, std::vector<uint8_t> image, unsigned sides)
    : name_(std::move(name)), image_(std::move(image)), sides_(sides) {}

uint32_t GcrDisk::diskCopyChecksum(const uint8_t* bytes, size_t length) {
    return diskcopy::checksum(bytes, length);
}

namespace {

// the disk copy 4.2 header is shared (disk_copy.hpp)
using diskcopy::Header;
using DiskCopyHeader = Header;
using diskcopy::readHeader;
inline std::optional<Header> readDiskCopyHeader(const std::vector<uint8_t>& f) {
    return readHeader(f);
}

}  // namespace

std::optional<GcrDisk> GcrDisk::load(std::string name, const std::string& path) {
    FILE* f = openFile(path, "rb");
    if (!f) return std::nullopt;
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (size <= 0) { std::fclose(f); return std::nullopt; }

    std::vector<uint8_t> file(static_cast<size_t>(size));
    const size_t read = std::fread(file.data(), 1, file.size(), f);
    std::fclose(f);
    if (read != file.size()) return std::nullopt;

    // a moof starts with its signature
    if (moof::isMoof(file)) return loadMoof(std::move(name), path, std::move(file));

    // 800 sectors a side: 409600 or 819200 bytes
    const size_t oneSide = size_t(sectorsPerSide()) * kSectorSize;

    std::vector<uint8_t> image;
    std::vector<uint8_t> tags;
    Container container = Container::Raw;
    std::string containerName;
    uint8_t format = 0, encoding = 0;

    if (auto header = readDiskCopyHeader(file)) {
        // disk copy 4.2 keeps the tags after the data
        if (header->dataSize != oneSide && header->dataSize != oneSide * 2)
            return std::nullopt;
        const size_t sectors = header->dataSize / kSectorSize;
        // the tag block may be absent; if present, the right size
        if (header->tagSize != 0 && header->tagSize != sectors * kTagSize)
            return std::nullopt;

        const uint8_t* data = &file[DiskCopyHeader::kSize];
        if (diskCopyChecksum(data, header->dataSize) != header->dataSum)
            return std::nullopt;
        if (header->tagSize > kTagSize) {
            // the tag checksum skips the first twelve bytes
            const uint8_t* tagBytes = data + header->dataSize;
            if (diskCopyChecksum(tagBytes + kTagSize,
                                 header->tagSize - kTagSize) != header->tagSum)
                return std::nullopt;
        }

        image.assign(data, data + header->dataSize);
        if (header->tagSize)
            tags.assign(data + header->dataSize,
                        data + header->dataSize + header->tagSize);
        container = Container::DiskCopy42;
        containerName = header->name;
        format = header->format;
        encoding = header->encoding;
    } else if (file.size() == oneSide || file.size() == oneSide * 2) {
        image = std::move(file);
    } else if (const size_t whole = rawfloppy::trimmedDiskSize(file); whole == oneSide || whole == oneSide * 2) {
        // a raw image cut short: the rest of the disk unrecorded
        file.resize(whole, 0);
        image = std::move(file);
    } else {
        return std::nullopt;
    }

    const unsigned sides = image.size() == oneSide ? 1u : 2u;
    GcrDisk disk(std::move(name), std::move(image), sides);
    disk.path_ = path;
    disk.tags_ = std::move(tags);
    disk.container_ = container;
    disk.containerName_ = std::move(containerName);
    disk.diskCopyFormat_ = format;
    disk.diskCopyEncoding_ = encoding;
    return disk;
}

const GcrTrack& GcrDisk::track(unsigned track, unsigned side) {
    if (track >= kTracks) track = kTracks - 1;
    if (side >= sides_) side = 0;
    GcrTrack& surface = encoded_[track][side];
    if (surface.cells == 0) encodeTrack(track, side);
    // a changed surface is decoded again before reading
    // the host reads the medium as written: the nominal separator
    if (surface.stale || surface.decodedWith != GcrSeparator{}) {
        surface.decode();
        surface.stale = false;
    }
    return surface;
}

GcrTrack& GcrDisk::surface(unsigned track, unsigned side) {
    if (track >= kTracks) track = kTracks - 1;
    if (side >= sides_) side = 0;
    if (encoded_[track][side].cells == 0) encodeTrack(track, side);
    return encoded_[track][side];
}

void GcrDisk::writeCell(unsigned track, unsigned side, uint32_t cell, bool one) {
    if (track >= kTracks) return;
    if (side >= sides_) side = 0;
    GcrTrack& surface = encoded_[track][side];
    if (surface.cells == 0) encodeTrack(track, side);
    if (surface.cells == 0) return;
    // a cell rewritten to its value changes nothing
    if (surface.cell(cell) == one) return;
    surface.setCell(cell, one);
    // the view goes stale; rebuilt lazily
    written_[track][side] = true;
    blank_[track][side] = false;
    dirty_ = true;
    surface.stale = true;
}

void GcrDisk::encodeTrack(unsigned track, unsigned side) {
    GcrTrack& out = encoded_[track][side];
    const unsigned sectors = sectorsPerTrack(track);
    const uint8_t format =
        static_cast<uint8_t>((sides_ == 2 ? kFormatDoubleSided : 0u) | kInterleave);

    // two gaps: inside the sector (28 nybles, the 1988 memo)
    // and between sectors (15 nybles, the rom's speeds)
    const unsigned addressField = fieldNibbleCount(true);
    const unsigned dataField = fieldNibbleCount(false);
    const unsigned sectorCells = kSectorNibbleTimes * kNibbleCells;
    const unsigned placed = kSyncBytes * kSyncCells * 2 +
                            (addressField + dataField) * kNibbleCells;
    const unsigned gap = sectorCells > placed
                             ? (sectorCells - placed) / kNibbleCells
                             : 0;
    const unsigned slack = kSectorSpacingCells > sectorCells
                               ? (kSectorSpacingCells - sectorCells) / kNibbleCells
                               : 0;

    // sides interleaved by track in the image
    const unsigned trackBase = firstSectorOfTrack(track) * sides_ +
                               (side * sectors);
    const std::vector<unsigned> order = interleaveOrder(sectors, kInterleave);

    std::vector<GcrNibble> nibbles;
    nibbles.reserve(sectors * (kSectorNibbleTimes + 8));
    for (unsigned slot = 0; slot < sectors; ++slot) {
        const unsigned sector = order[slot];
        appendSync(nibbles, kSyncBytes);
        appendAddressField(nibbles, track, sector, side, format);
        for (unsigned i = 0; i < gap; ++i) appendByte(nibbles, 0xFF);
        appendSync(nibbles, kSyncBytes);
        const size_t index = size_t(trackBase + sector);
        const size_t offset = index * kSectorSize;
        // a raw image has no tags: zeros go down
        static const uint8_t kNoTag[kTagSize] = {};
        static const uint8_t kBlank[kSectorSize] = {};
        const uint8_t* data = (offset + kSectorSize <= image_.size())
                                  ? &image_[offset]
                                  : kBlank;
        const size_t tagAt = index * kTagSize;
        const uint8_t* tag = (tagAt + kTagSize <= tags_.size())
                                 ? &tags_[tagAt]
                                 : kNoTag;
        appendDataField(nibbles, sector, tag, data);
        for (unsigned i = 0; i < slack; ++i) appendByte(nibbles, 0xFF);
    }

    // sectors spaced evenly; the remainder is gap at the index
    uint32_t cells = 0;
    for (const GcrNibble& n : nibbles) cells += n.cells;
    const uint32_t revolution = uint32_t(sectors) * kSectorSpacingCells;
    while (cells + kNibbleCells <= revolution) {
        appendByte(nibbles, 0xFF);
        cells += kNibbleCells;
    }

    layDown(out, nibbles, cells);
    out.decode();
    out.stale = false;
}

std::vector<GcrDisk::DecodedSector> GcrDisk::decodeTrack(unsigned track,
                                                        unsigned side) {
    std::vector<DecodedSector> found;
    if (track >= kTracks) return found;
    if (side >= sides_) side = 0;
    GcrTrack& surface = encoded_[track][side];
    if (surface.cells == 0) encodeTrack(track, side);
    // the host reads the medium as written: the nominal separator
    if (surface.stale || surface.decodedWith != GcrSeparator{}) {
        surface.decode();
        surface.stale = false;
    }
    const std::vector<GcrNibble>& n = surface.nibbles;
    const size_t count = n.size();
    if (count < 32) return found;

    auto at = [&](size_t i) { return n[i % count].value; };

    for (size_t i = 0; i < count; ++i) {
        if (at(i) != kAddressMark[0] || at(i + 1) != kAddressMark[1] ||
            at(i + 2) != kAddressMark[2])
            continue;

        uint8_t header[5];
        bool good = true;
        for (unsigned h = 0; h < 5; ++h) {
            header[h] = sixAndTwoOf(at(i + 3 + h));
            if (header[h] == kNotData) good = false;
        }
        if (!good) continue;
        const uint8_t checksum =
            static_cast<uint8_t>((header[0] ^ header[1] ^ header[2] ^ header[3]) & 0x3F);
        if (checksum != header[4]) continue;  // the XOR, and it must agree

        DecodedSector sector;
        // side in bit 11, track in bits 0-10 (page 6)
        sector.track = header[0] | ((header[2] & 0x1Fu) << 6);
        sector.side = (header[2] >> 5) & 1u;
        sector.sector = header[1];
        if (sector.track >= kTracks || sector.sector >= sectorsPerTrack(sector.track))
            continue;

        // the data field is looked for within the sector's budget
        size_t d = i + 8;
        const size_t limit = i + kSectorNibbleTimes;
        for (; d < limit; ++d) {
            if (at(d) == kDataMark[0] && at(d + 1) == kDataMark[1] &&
                at(d + 2) == kDataMark[2])
                break;
        }
        if (d >= limit) continue;
        if (sixAndTwoOf(at(d + 3)) != sector.sector) continue;

        // 699 data and four checksum nibbles, in groups of four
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
        const unsigned wantA = ca | (((top >> 4) & 3u) << 6);
        const unsigned wantB = cb | (((top >> 2) & 3u) << 6);
        const unsigned wantC = cc | ((top & 3u) << 6);
        // a bad checksum is dropped, not recovered
        if (sum.a != wantA || sum.b != wantB || sum.c != wantC) continue;

        for (unsigned k = 0; k < kTagSize; ++k) sector.tag[k] = bytes[k];
        for (unsigned k = 0; k < kSectorSize; ++k)
            sector.data[k] = bytes[kTagSize + k];
        found.push_back(sector);
        i = d;
    }
    return found;
}

std::optional<GcrDisk::FlushResult> GcrDisk::flush() {
    FlushResult result;
    if (!dirty_) return result;

    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned s = 0; s < sides_; ++s) {
            if (!written_[t][s]) continue;
            ++result.tracks;
            result.expected += sectorsPerTrack(t);
            for (const DecodedSector& sector : decodeTrack(t, s)) {
                ++result.decoded;
                if (storeSector(sector)) ++result.changed;
            }
            written_[t][s] = false;
        }
    }
    dirty_ = false;

    if (path_.empty()) return result;

    // written back in the container it came from
    std::vector<uint8_t> out;
    if (container_ == Container::DiskCopy42) {
        out = diskcopy::buildHeader(containerName_, image_, tags_, kTagSize,
                                    diskCopyEncoding_, diskCopyFormat_);
        out.insert(out.end(), image_.begin(), image_.end());
        out.insert(out.end(), tags_.begin(), tags_.end());
    } else if (container_ == Container::Moof) {
        // the surface itself goes back, as written
        out = buildMoof();
    } else {
        out = image_;
    }

    // a moof's length follows its tracks
    FILE* f = openFile(path_, container_ == Container::Moof ? "wb" : "r+b");
    if (!f) return std::nullopt;
    const size_t wrote = std::fwrite(out.data(), 1, out.size(), f);
    std::fclose(f);
    if (wrote != out.size()) return std::nullopt;
    return result;
}

}  // namespace happymac
