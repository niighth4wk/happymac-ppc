// floppy_media.cpp - blank floppy media
// references: Inside Macintosh Vol II; Macintosh Technical Note #272; MOOF Disk Image Reference 1.0

#include "happymac/media/floppy_media.hpp"

#include <cstdio>
#include <filesystem>
#include <optional>
#include <vector>

#include "happymac/core/file_io.hpp"
#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/mfm_disk.hpp"
#include "happymac/media/moof_file.hpp"
#include "happymac/media/disk_copy.hpp"
#include "happymac/media/twiggy_disk.hpp"

namespace happymac {

size_t floppyMediumBytes(FloppyMedium m) {
    switch (m) {
        // 800 sectors a side, 512 bytes
        case FloppyMedium::Gcr400K:
            return size_t(GcrDisk::sectorsPerSide()) * GcrDisk::kSectorSize;
        case FloppyMedium::Gcr800K:
            return size_t(GcrDisk::sectorsPerSide()) * GcrDisk::kSectorSize * 2;
        // 80 tracks x 2 sides x 9 or 18 sectors x 512
        case FloppyMedium::Mfm720K:
            return size_t(MfmDisk::kTracks) * MfmDisk::kSides *
                   MfmDisk::kSectorsSingleDensity * MfmDisk::kSectorSize;
        case FloppyMedium::Mfm1440K:
            return size_t(MfmDisk::kTracks) * MfmDisk::kSides *
                   MfmDisk::kSectorsDoubleDensity * MfmDisk::kSectorSize;
        case FloppyMedium::Twiggy: return TwiggyDisk::kImageBytes;
    }
    return 0;
}

namespace {

// a new file with these bytes; never replaces one
bool writeNewDisk(const std::string& path, const std::vector<uint8_t>& bytes,
                  std::string* why) {
    auto fail = [why](const char* reason) {
        if (why) *why = reason;
        return false;
    };
    if (path.empty()) return fail("no file name was given");
    if (FILE* exists = openFile(path, "rb")) {
        std::fclose(exists);
        return fail("a file with that name already exists");
    }
    FILE* f = openFile(path, "wb");
    if (!f) return fail("the file could not be created");
    const size_t wrote = std::fwrite(bytes.data(), 1, bytes.size(), f);
    const bool closed = std::fclose(f) == 0;
    if (wrote != bytes.size() || !closed) {
        std::error_code ec;
        std::filesystem::remove(filePath(path), ec);
        return fail("the disk is full or the file could not be written");
    }
    return true;
}

}  // namespace

bool createBlankFloppy(const std::string& path, FloppyMedium medium, std::string* why) {
    return writeNewDisk(path, std::vector<uint8_t>(floppyMediumBytes(medium), 0), why);
}

namespace {

// encoding and format bytes, as Apple's own images carry them
struct DiskCopyKind {
    uint8_t encoding;
    uint8_t format;
    bool tags;
};
std::optional<DiskCopyKind> diskCopyKind(FloppyMedium m) {
    switch (m) {
        case FloppyMedium::Gcr400K: return DiskCopyKind{0x00, 0x02, true};
        case FloppyMedium::Gcr800K: return DiskCopyKind{0x01, 0x22, true};
        case FloppyMedium::Mfm1440K: return DiskCopyKind{0x03, 0x22, false};
        default: break;
    }
    return std::nullopt;
}

}  // namespace

bool floppyMediumHasDiskCopy(FloppyMedium m) { return diskCopyKind(m).has_value(); }

bool createDiskCopyFloppy(const std::string& path, FloppyMedium medium,
                          const std::string& name, std::string* why) {
    const std::optional<DiskCopyKind> kind = diskCopyKind(medium);
    if (!kind) {
        if (why) *why = "this kind of disk has no Disk Copy 4.2 form here";
        return false;
    }
    const std::vector<uint8_t> data(floppyMediumBytes(medium), 0);
    // twelve tag bytes a sector on gcr disks
    const std::vector<uint8_t> tags(
        kind->tags ? data.size() / GcrDisk::kSectorSize * GcrDisk::kTagSize : 0, 0);
    std::vector<uint8_t> out = diskcopy::buildHeader(
        name, data, tags, kind->tags ? GcrDisk::kTagSize : 0, kind->encoding, kind->format);
    out.insert(out.end(), data.begin(), data.end());
    out.insert(out.end(), tags.begin(), tags.end());
    return writeNewDisk(path, out, why);
}

bool floppyMediumUnformattable(FloppyMedium m) {
    // the moof disk types: 400k, 800k, 1.44m (its info chunk)
    return m == FloppyMedium::Gcr400K || m == FloppyMedium::Gcr800K ||
           m == FloppyMedium::Mfm1440K;
}

bool createUnformattedFloppy(const std::string& path, FloppyMedium medium,
                             std::string* why) {
    switch (medium) {
        case FloppyMedium::Gcr400K:
            return writeNewDisk(path, moof::blank(moof::kDiskSsdd, moof::kGcrBitTiming), why);
        case FloppyMedium::Gcr800K:
            return writeNewDisk(path, moof::blank(moof::kDiskDsdd, moof::kGcrBitTiming), why);
        case FloppyMedium::Mfm1440K:
            return writeNewDisk(path, moof::blank(moof::kDiskDshd, moof::kMfmBitTiming), why);
        default: break;
    }
    if (why) *why = "this kind of disk cannot be made unformatted";
    return false;
}

}  // namespace happymac
