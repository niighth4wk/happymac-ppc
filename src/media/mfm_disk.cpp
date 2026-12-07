// mfm_disk.cpp - a macintosh mfm floppy disk
// references: SWIM Chip User's Reference rev 1.5 pp. 7-9; Macintosh Technical Note #272 figure 6; MOOF Disk Image Reference 1.0

#include "happymac/media/mfm_disk.hpp"
#include "happymac/media/disk_copy.hpp"
#include "happymac/media/moof_file.hpp"
#include "happymac/media/raw_floppy.hpp"
#include "happymac/core/file_io.hpp"

#include <algorithm>
#include <cstdio>

namespace happymac {

namespace {

// clock and data slots of bit k (page 7)
constexpr uint32_t clockSlot(unsigned k) { return k * MfmDisk::kSlotsPerCell; }
constexpr uint32_t dataSlot(unsigned k) { return k * MfmDisk::kSlotsPerCell + 1; }

// a mark drops the middle clock of four zeros (page 7)
unsigned droppedClockBit(uint8_t value) {
    for (unsigned i = 0; i + 3 < 8; ++i) {
        bool allZero = true;
        for (unsigned j = 0; j < 4; ++j)
            if ((value >> (7u - (i + j))) & 1u) { allZero = false; break; }
        if (allZero) return i + 2;
    }
    return 8;
}

// lay one byte; return its last data bit
bool layByte(MfmTrack& out, uint32_t at, uint8_t value, bool mark,
             bool previousBit) {
    const unsigned dropped = mark ? droppedClockBit(value) : 8u;
    bool previous = previousBit;
    for (unsigned k = 0; k < 8; ++k) {
        const bool bit = ((value >> (7u - k)) & 1u) != 0;
        // a clock only between two zeros, unless dropped
        const bool clock = !bit && !previous && k != dropped;
        out.setCell(at + clockSlot(k), clock);
        out.setCell(at + dataSlot(k), bit);
        previous = bit;
    }
    return previous;
}

// the byte at slot, and whether a clock is missing
MfmByte readByte(const MfmTrack& track, uint32_t at, bool previousBit) {
    MfmByte out;
    bool previous = previousBit;
    for (unsigned k = 0; k < 8; ++k) {
        const bool bit = track.cell(at + dataSlot(k));
        const bool clock = track.cell(at + clockSlot(k));
        const bool expected = !bit && !previous;
        if (expected != clock) out.mark = true;
        if (bit) out.value = static_cast<uint8_t>(out.value | (1u << (7u - k)));
        previous = bit;
    }
    return out;
}

}  // namespace

MfmByte MfmTrack::byteAt(uint32_t slot, bool previousBit) const {
    return readByte(*this, slot, previousBit);
}

size_t MfmTrack::indexAtSlot(uint32_t slot) const {
    if (bytes.empty()) return 0;
    if (slotCount != 0) slot %= slotCount;
    const auto it = std::upper_bound(slotOffset.begin(), slotOffset.end(), slot);
    if (it == slotOffset.begin()) return bytes.size() - 1;
    return static_cast<size_t>(it - slotOffset.begin()) - 1;
}

void MfmTrack::decode() {
    bytes.clear();
    slotOffset.clear();
    if (slotCount < MfmDisk::kSlotsPerByte) return;

    // sync on twelve zero bytes, then the first non-2 us pulse (page 8)
    // every sync run anchors its own stretch: rewritten fields shift
    constexpr uint32_t kSyncTransitions = MfmDisk::kSyncBytes * 8;
    std::vector<uint32_t> transitions;
    for (uint32_t i = 0; i < slotCount; ++i)
        if (cell(i)) transitions.push_back(i);
    if (transitions.size() < 2) return;
    auto gapAfter = [&](size_t k) {
        const uint32_t from = transitions[k];
        const uint32_t to = transitions[(k + 1) % transitions.size()];
        return (to + slotCount - from) % slotCount;
    };
    // start after an uneven gap so no run is split
    size_t first = transitions.size();
    for (size_t k = 0; k < transitions.size(); ++k)
        if (gapAfter(k) != 2) { first = (k + 1) % transitions.size(); break; }
    // only even pulses: no field
    if (first == transitions.size()) return;
    std::vector<uint32_t> anchors;
    uint32_t run = 0;
    for (size_t n = 0; n < transitions.size(); ++n) {
        const size_t k = (first + n) % transitions.size();
        if (gapAfter(k) == 2) { ++run; continue; }
        // only where a mark follows; data zeros are even too
        if (run >= kSyncTransitions - 1) {
            const uint32_t at = (transitions[k] + 2) % slotCount;
            const MfmByte b = readByte(*this, at, false);
            if (b.mark && (b.value == MfmDisk::kMarkA1 || b.value == MfmDisk::kMarkC2))
                anchors.push_back(at);
        }
        run = 0;
    }

    // no anchors: an unformatted track
    if (anchors.empty()) return;
    std::sort(anchors.begin(), anchors.end());

    // step bytes from each anchor; a splice's partial byte is lost
    for (size_t a = 0; a < anchors.size(); ++a) {
        const uint32_t from = anchors[a];
        const uint32_t to = a + 1 < anchors.size() ? anchors[a + 1] : anchors[0] + slotCount;
        const uint32_t count = (to - from) / MfmDisk::kSlotsPerByte;
        bool previous = false;
        // marks only in the run the sync leads into
        bool inMarks = true;
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t at = (from + i * MfmDisk::kSlotsPerByte) % slotCount;
            MfmByte b = readByte(*this, at, previous);
            if (!(inMarks && b.mark)) { b.mark = false; inMarks = false; }
            bytes.push_back(b);
            slotOffset.push_back(at);
            previous = (b.value & 1u) != 0;
        }
    }
    // rotate the offsets to ascend from the index
    const auto least = std::min_element(slotOffset.begin(), slotOffset.end());
    const size_t at = static_cast<size_t>(least - slotOffset.begin());
    std::rotate(slotOffset.begin(), slotOffset.begin() + at, slotOffset.end());
    std::rotate(bytes.begin(), bytes.begin() + at, bytes.end());
}

uint16_t MfmDisk::crc(const uint8_t* bytes, size_t length, uint16_t seed) {
    // page 9's crc, as its pseudo-code
    uint16_t c = seed;
    for (size_t i = 0; i < length; ++i) {
        uint8_t d = bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const unsigned x = ((c >> 15) ^ (d >> 7)) & 1u;
            c = static_cast<uint16_t>(c ^ (x << 4) ^ (x << 11));
            c = static_cast<uint16_t>((c << 1) | x);
            d = static_cast<uint8_t>(d << 1);
        }
    }
    return c;
}

unsigned MfmDisk::bytesPerTrack(unsigned sectors, bool doubleDensity) {
    const unsigned gap = doubleDensity ? kInterSectorGapDouble
                                       : kInterSectorGapSingle;
    // page 8's sector, in bytes
    const unsigned sector = kSyncBytes + 4 + 4 + 2 + kIntraSectorGapBytes +
                            kSyncBytes + 4 + kSectorSize + 2 + gap;
    // the track head, plus the tail gap
    return kGapToIndexBytes + kSyncBytes + 4 + kGapToFirstSectorBytes +
           sectors * sector + kTailGapBytes;
}

MfmDisk::MfmDisk(std::string name, std::vector<uint8_t> image, unsigned sectors)
    : name_(std::move(name)), image_(std::move(image)), sectors_(sectors) {}

std::optional<MfmDisk> MfmDisk::load(std::string name, const std::string& path) {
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
    if (moof::isMoof(file)) return loadMoof(std::move(name), path, std::move(file));

    const size_t single = size_t(kTracks) * kSides * kSectorsSingleDensity *
                          kSectorSize;
    const size_t doubled = size_t(kTracks) * kSides * kSectorsDoubleDensity *
                           kSectorSize;

    // a disk copy 4.2 image must agree with its file
    std::optional<diskcopy::Header> header = diskcopy::readHeader(file);
    if (header) {
        if (header->tagSize != 0) return std::nullopt;
        if (header->dataSize != single && header->dataSize != doubled)
            return std::nullopt;
        const uint8_t* data = &file[diskcopy::Header::kSize];
        if (diskcopy::checksum(data, header->dataSize) != header->dataSum)
            return std::nullopt;
        file.erase(file.begin(), file.begin() + diskcopy::Header::kSize);
    }

    // a raw image cut short: the rest of the disk unrecorded
    if (const size_t whole = header ? 0 : rawfloppy::trimmedDiskSize(file); whole == single || whole == doubled)
        file.resize(whole, 0);
    unsigned sectors = 0;
    if (file.size() == single) sectors = kSectorsSingleDensity;
    else if (file.size() == doubled) sectors = kSectorsDoubleDensity;
    else return std::nullopt;

    MfmDisk disk(std::move(name), std::move(file), sectors);
    disk.path_ = path;
    if (header) {
        disk.diskCopy_ = true;
        disk.containerName_ = header->name;
        disk.diskCopyEncoding_ = header->encoding;
        disk.diskCopyFormat_ = header->format;
    }
    return disk;
}

// a moof bit is a 1 us cell: one slot of a 1.44m track (moof reference)
std::optional<MfmDisk> MfmDisk::loadMoof(std::string name, const std::string& path,
                                         std::vector<uint8_t> file) {
    const std::optional<moof::Layout> layout = moof::read(file);
    if (!layout || layout->type != moof::kDiskDshd ||
        layout->bitTiming != moof::kMfmBitTiming)
        return std::nullopt;

    const size_t bytes = size_t(kTracks) * kSides * kSectorsDoubleDensity * kSectorSize;
    MfmDisk disk(std::move(name), std::vector<uint8_t>(bytes, 0u), kSectorsDoubleDensity);
    disk.path_ = path;
    disk.writeProtected_ = layout->writeProtected;
    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned s = 0; s < kSides; ++s) {
            MfmTrack& surface = disk.encoded_[t][s];
            const std::optional<moof::TrackBits> bits = moof::trackBits(file, *layout, t, s);
            if (!bits) return std::nullopt;
            if (bits->blank) {
                // no transitions, a formatted track's length
                surface.resizeSlots(slotsPerTrack(kSectorsDoubleDensity, true));
                disk.blank_[t][s] = true;
            } else {
                surface.resizeSlots(bits->bits);
                for (uint32_t i = 0; i < bits->bits; ++i)
                    if (moof::bit(file, *bits, i)) surface.setCell(i, true);
            }
            surface.stale = true;
        }
    }

    // the sector image, for whatever reads the disk as blocks
    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned s = 0; s < kSides; ++s) {
            for (const DecodedSector& d : disk.decodeTrack(t, s)) {
                if (d.sector < kFirstSectorNumber) continue;
                const unsigned slot = d.sector - kFirstSectorNumber;
                if (slot >= kSectorsDoubleDensity) continue;
                const size_t offset =
                    ((size_t(t) * kSides + s) * kSectorsDoubleDensity + slot) * kSectorSize;
                std::copy(d.data, d.data + kSectorSize,
                          disk.image_.begin() + static_cast<long>(offset));
            }
        }
    }
    disk.moofFile_ = std::move(file);
    return disk;
}

std::vector<uint8_t> MfmDisk::buildMoof() const {
    return moof::build(
        moofFile_, kSides,
        [this](unsigned t, unsigned s) {
            return blank_[t][s] ? 0u : encoded_[t][s].slotCount;
        },
        [this](unsigned t, unsigned s, uint32_t i) { return encoded_[t][s].cell(i); });
}

const MfmTrack& MfmDisk::track(unsigned track, unsigned side) {
    if (track >= kTracks) track = kTracks - 1;
    if (side >= kSides) side = 0;
    MfmTrack& s = encoded_[track][side];
    if (s.slotCount == 0) encodeTrack(track, side);
    if (s.stale) { s.decode(); s.stale = false; }
    return s;
}

MfmTrack& MfmDisk::surface(unsigned track, unsigned side) {
    if (track >= kTracks) track = kTracks - 1;
    if (side >= kSides) side = 0;
    if (encoded_[track][side].slotCount == 0) encodeTrack(track, side);
    return encoded_[track][side];
}

void MfmDisk::writeCell(unsigned track, unsigned side, uint32_t slot, bool one) {
    if (track >= kTracks || side >= kSides) return;
    MfmTrack& s = encoded_[track][side];
    if (s.slotCount == 0) encodeTrack(track, side);
    if (s.slotCount == 0) return;
    if (s.cell(slot) == one) return;
    s.setCell(slot, one);
    written_[track][side] = true;
    blank_[track][side] = false;
    dirty_ = true;
    s.stale = true;
}

namespace {

// a byte to lay, with its mark flag
struct Pending {
    uint8_t value;
    bool mark;
};

void append(std::vector<Pending>& out, uint8_t value, unsigned count = 1) {
    for (unsigned i = 0; i < count; ++i) out.push_back(Pending{value, false});
}

void appendMark(std::vector<Pending>& out, uint8_t value, unsigned count) {
    for (unsigned i = 0; i < count; ++i) out.push_back(Pending{value, true});
}

}  // namespace

void MfmDisk::encodeTrack(unsigned track, unsigned side) {
    MfmTrack& out = encoded_[track][side];
    const bool dd = doubleDensity();
    const unsigned sectors = sectors_;
    const unsigned interGap = dd ? kInterSectorGapDouble : kInterSectorGapSingle;

    std::vector<Pending> bytes;
    bytes.reserve(bytesPerTrack(sectors, dd));

    // the index mark: three $C2 marks then $FC (page 8)
    append(bytes, kGapByte, kGapToIndexBytes);
    append(bytes, 0x00, kSyncBytes);
    appendMark(bytes, kMarkC2, 3);
    append(bytes, kIndexMarkByte);
    append(bytes, kGapByte, kGapToFirstSectorBytes);

    // physical order; no interleave is given
    for (unsigned slot = 0; slot < sectors; ++slot) {
        const unsigned sectorNumber = slot + kFirstSectorNumber;

        append(bytes, 0x00, kSyncBytes);
        appendMark(bytes, kMarkA1, 3);
        append(bytes, kAddressMarkByte);
        const uint8_t address[4] = {
            static_cast<uint8_t>(track), static_cast<uint8_t>(side),
            static_cast<uint8_t>(sectorNumber), kBlockSizeCode};
        // the crc covers the marks too
        const uint8_t marks[4] = {kMarkA1, kMarkA1, kMarkA1, kAddressMarkByte};
        uint16_t sum = crc(marks, 4);
        sum = crc(address, 4, sum);
        for (uint8_t b : address) append(bytes, b);
        append(bytes, static_cast<uint8_t>(sum >> 8));
        append(bytes, static_cast<uint8_t>(sum));

        append(bytes, kGapByte, kIntraSectorGapBytes);

        append(bytes, 0x00, kSyncBytes);
        appendMark(bytes, kMarkA1, 3);
        append(bytes, kDataMarkByte);
        const size_t index =
            (size_t(track) * kSides + side) * sectors + slot;
        static const uint8_t kBlank[kSectorSize] = {};
        const size_t offset = index * kSectorSize;
        const uint8_t* data = (offset + kSectorSize <= image_.size())
                                  ? &image_[offset]
                                  : kBlank;
        const uint8_t dataMarks[4] = {kMarkA1, kMarkA1, kMarkA1, kDataMarkByte};
        uint16_t dsum = crc(dataMarks, 4);
        dsum = crc(data, kSectorSize, dsum);
        for (unsigned i = 0; i < kSectorSize; ++i) append(bytes, data[i]);
        append(bytes, static_cast<uint8_t>(dsum >> 8));
        append(bytes, static_cast<uint8_t>(dsum));

        append(bytes, kGapByte, interGap);
    }

    append(bytes, kGapByte, kTailGapBytes);

    out.resizeSlots(static_cast<uint32_t>(bytes.size()) * kSlotsPerByte);
    uint32_t at = 0;
    bool previous = false;
    for (const Pending& p : bytes) {
        previous = layByte(out, at, p.value, p.mark, previous);
        at += kSlotsPerByte;
    }
    out.decode();
    out.stale = false;
}

std::vector<MfmDisk::DecodedSector> MfmDisk::decodeTrack(unsigned track,
                                                         unsigned side) {
    std::vector<DecodedSector> found;
    if (track >= kTracks || side >= kSides) return found;
    MfmTrack& s = encoded_[track][side];
    if (s.slotCount == 0) encodeTrack(track, side);
    if (s.stale) { s.decode(); s.stale = false; }
    const std::vector<MfmByte>& b = s.bytes;
    const size_t count = b.size();
    if (count < kSectorSize) return found;

    auto at = [&](size_t i) -> const MfmByte& { return b[i % count]; };

    for (size_t i = 0; i < count; ++i) {
        // an address field: three $A1 marks and $FE
        if (!(at(i).mark && at(i).value == kMarkA1 &&
              at(i + 1).mark && at(i + 1).value == kMarkA1 &&
              at(i + 2).mark && at(i + 2).value == kMarkA1 &&
              at(i + 3).value == kAddressMarkByte))
            continue;

        uint8_t field[10];
        for (unsigned k = 0; k < 10; ++k) field[k] = at(i + k).value;
        if (crc(field, 10) != 0) continue;
        const unsigned sector = field[6];
        if (field[7] != kBlockSizeCode) continue;

        // the data mark is searched for within the gap
        const size_t window = kIntraSectorGapBytes + kSyncBytes + 16;
        for (size_t j = i + 10; j < i + 10 + window; ++j) {
            if (!(at(j).mark && at(j).value == kMarkA1 &&
                  at(j + 1).mark && at(j + 1).value == kMarkA1 &&
                  at(j + 2).mark && at(j + 2).value == kMarkA1 &&
                  at(j + 3).value == kDataMarkByte))
                continue;
            // read on the mark's grid
            std::vector<uint8_t> whole(4 + kSectorSize + 2);
            const uint32_t base = s.slotOffset[j % count];
            bool previous = false;
            for (size_t k = 0; k < whole.size(); ++k) {
                const MfmByte m = s.byteAt(
                    base + static_cast<uint32_t>(k) * kSlotsPerByte, previous);
                whole[k] = m.value;
                previous = (m.value & 1u) != 0;
            }
            if (crc(whole.data(), whole.size()) != 0) break;
            DecodedSector d;
            d.track = track;
            d.side = side;
            d.sector = sector;
            for (unsigned k = 0; k < kSectorSize; ++k) d.data[k] = whole[4 + k];
            found.push_back(d);
            break;
        }
    }
    return found;
}

std::optional<MfmDisk::FlushResult> MfmDisk::flush() {
    FlushResult result;
    if (!dirty_) return result;

    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned side = 0; side < kSides; ++side) {
            if (!written_[t][side]) continue;
            ++result.tracks;
            result.expected += sectors_;
            for (const DecodedSector& d : decodeTrack(t, side)) {
                if (d.sector < kFirstSectorNumber) continue;
                const unsigned slot = d.sector - kFirstSectorNumber;
                if (slot >= sectors_) continue;
                ++result.decoded;
                const size_t offset =
                    ((size_t(t) * kSides + side) * sectors_ + slot) * kSectorSize;
                if (offset + kSectorSize > image_.size()) continue;
                if (std::equal(d.data, d.data + kSectorSize,
                               image_.begin() + static_cast<long>(offset)))
                    continue;
                std::copy(d.data, d.data + kSectorSize,
                          image_.begin() + static_cast<long>(offset));
                ++result.changed;
            }
        }
    }

    if (path_.empty()) return result;
    // written back in the container it came from
    std::vector<uint8_t> out;
    if (moof()) {
        // the surface itself goes back, as written
        out = buildMoof();
    } else if (diskCopy_) {
        out = diskcopy::buildHeader(containerName_, image_, {}, 0,
                                    diskCopyEncoding_, diskCopyFormat_);
        out.insert(out.end(), image_.begin(), image_.end());
    } else {
        out = image_;
    }
    FILE* f = openFile(path_, "wb");
    if (!f) return std::nullopt;
    const size_t wrote = std::fwrite(out.data(), 1, out.size(), f);
    std::fclose(f);
    if (wrote != out.size()) return std::nullopt;
    dirty_ = false;
    for (unsigned t = 0; t < kTracks; ++t)
        for (unsigned side = 0; side < kSides; ++side) written_[t][side] = false;
    return result;
}

}  // namespace happymac
