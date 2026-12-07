// raw_floppy.hpp - a raw floppy image cut short at its end
// references: Inside Macintosh Vol II ch. 4 (mfs volume info); Inside Macintosh: Files 2-60 (hfs mdb)

#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <vector>

namespace happymac::rawfloppy {

// the standard disks: 400k, 800k (gcr), 720k, 1.44 mb (mfm)
inline constexpr size_t kGcr400K = 409600, kGcr800K = 819200, kMfm720K = 737280, kMfm1440K = 1474560;
inline constexpr size_t kSectorBytes = 512;

// the volume info block, sector 2: signature, drNmAlBlks, drAlBlkSiz, drAlBlSt
inline constexpr size_t kVolumeInfo = 1024;
inline constexpr unsigned kSignature = 0, kNmAlBlks = 18, kAlBlkSiz = 20, kAlBlSt = 28;
inline constexpr uint16_t kMfsSignature = 0xD2D7, kHfsSignature = 0x4244;
// hfs keeps an alternate mdb and a reserved sector after its last block
inline constexpr size_t kHfsTailSectors = 2;

// a copying tool may drop a disk's unused tail sectors; the disk is the
// standard size its own volume spans (hfs fills it to within a block), the missing
// sectors unrecorded (zero). 0: not such an image
inline size_t trimmedDiskSize(const std::vector<uint8_t>& file) {
    const size_t n = file.size();
    if (n % kSectorBytes || n < kVolumeInfo + kSectorBytes) return 0;
    for (size_t s : {kGcr400K, kMfm720K, kGcr800K, kMfm1440K})
        if (n == s) return 0;
    const uint8_t* m = file.data() + kVolumeInfo;
    auto get16 = [&](unsigned at) { return size_t(m[at]) << 8 | m[at + 1]; };
    const size_t signature = get16(kSignature);
    const size_t blockBytes = get16(kAlBlkSiz) << 16 | get16(kAlBlkSiz + 2);
    if ((signature != kMfsSignature && signature != kHfsSignature) || !blockBytes || blockBytes % kSectorBytes)
        return 0;
    size_t end = get16(kAlBlSt) * kSectorBytes + get16(kNmAlBlks) * blockBytes;
    if (signature == kHfsSignature) end += kHfsTailSectors * kSectorBytes;
    for (size_t s : {kGcr400K, kMfm720K, kGcr800K, kMfm1440K})
        if (s > n && s >= end && (signature == kMfsSignature || s - end < blockBytes)) return s;
    return 0;
}

}  // namespace happymac::rawfloppy
