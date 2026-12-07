// gcr_disk_moof.cpp - moof images: each track's bit stream as it was read
// references: MOOF Disk Image Reference 1.0 (Applesauce, 2022)

#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/moof_file.hpp"

namespace happymac {

bool GcrDisk::storeSector(const DecodedSector& sector) {
    if (sector.side >= sides_) return false;
    const unsigned sectors = sectorsPerTrack(sector.track);
    const unsigned base = firstSectorOfTrack(sector.track) * sides_ +
                          sector.side * sectors;
    const size_t offset = size_t(base + sector.sector) * kSectorSize;
    if (offset + kSectorSize > image_.size()) return false;
    // only sectors whose contents differ are changes
    bool changed = false;
    for (unsigned k = 0; k < kSectorSize; ++k) {
        if (image_[offset + k] == sector.data[k]) continue;
        image_[offset + k] = sector.data[k];
        changed = true;
    }
    // a raw image drops tags; the others keep them
    const size_t tagAt = (offset / kSectorSize) * kTagSize;
    if (tagAt + kTagSize <= tags_.size()) {
        for (unsigned k = 0; k < kTagSize; ++k) {
            if (tags_[tagAt + k] == sector.tag[k]) continue;
            tags_[tagAt + k] = sector.tag[k];
            changed = true;
        }
    }
    return changed;
}

std::optional<GcrDisk> GcrDisk::loadMoof(std::string name,
                                         const std::string& path,
                                         std::vector<uint8_t> file) {
    const std::optional<moof::Layout> layout = moof::read(file);
    if (!layout) return std::nullopt;
    // gcr at 2 us a cell only: mfm and twiggy are other disks
    if (layout->type != moof::kDiskSsdd && layout->type != moof::kDiskDsdd)
        return std::nullopt;
    if (layout->bitTiming != moof::kGcrBitTiming) return std::nullopt;

    const unsigned sides = layout->type == moof::kDiskSsdd ? 1u : 2u;
    const size_t oneSide = size_t(sectorsPerSide()) * kSectorSize;
    GcrDisk disk(std::move(name), std::vector<uint8_t>(oneSide * sides, 0u), sides);
    disk.tags_.assign(size_t(sectorsPerSide()) * sides * kTagSize, 0u);
    disk.path_ = path;
    disk.container_ = Container::Moof;
    disk.writeProtected_ = layout->writeProtected;

    for (unsigned t = 0; t < kTracks; ++t) {
        for (unsigned s = 0; s < sides; ++s) {
            GcrTrack& surface = disk.encoded_[t][s];
            const std::optional<moof::TrackBits> bits =
                moof::trackBits(file, *layout, t, s);
            if (!bits) return std::nullopt;
            if (bits->blank) {
                // no flux at all, a revolution long
                surface.resizeCells(sectorsPerTrack(t) * kSectorSpacingCells);
                surface.stale = true;
                disk.blank_[t][s] = true;
                continue;
            }
            surface.resizeCells(bits->bits);
            for (uint32_t i = 0; i < bits->bits; ++i)
                if (moof::bit(file, *bits, i)) surface.setCell(i, true);
            surface.stale = true;
        }
    }

    // the sector image, for whatever reads the disk as blocks
    for (unsigned t = 0; t < kTracks; ++t)
        for (unsigned s = 0; s < sides; ++s)
            for (const DecodedSector& sector : disk.decodeTrack(t, s))
                disk.storeSector(sector);

    disk.moofFile_ = std::move(file);
    return disk;
}

std::vector<uint8_t> GcrDisk::buildMoof() const {
    return moof::build(
        moofFile_, sides_,
        [this](unsigned t, unsigned s) {
            return blank_[t][s] ? 0u : encoded_[t][s].cells;
        },
        [this](unsigned t, unsigned s, uint32_t i) { return encoded_[t][s].cell(i); });
}

}  // namespace happymac
