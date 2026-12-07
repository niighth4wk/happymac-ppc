// hfs_disk.hpp - a disk image opened for the disk browser
// references: Inside Macintosh: Devices ch. 3 (partition map); ECMA-119; ECMA-130 sec. 14

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac::hfs {

// one volume: where it lies in the disk
struct Partition {
    size_t offset = 0, length = 0;  // bytes
    std::string name, type;          // from the partition map; empty on a floppy
};

// a disk image file: blocks, container, hfs volumes
// raw, disk copy 4.2 or vhd; partitions from the apple partition map
// cd images: iso as is; raw 2352-byte bin unwrapped and rewrapped
class DiskFile {
public:
    enum class Container { Raw, DiskCopy42, VhdFixed, VhdDynamic, VhdDifferencing, CdRaw, CdCue };

    // why gets a sentence when it cannot
    static std::optional<DiskFile> load(const std::string& path, std::string* why = nullptr);
    // the same, from bytes; a cue sheet's bin is read beside it
    static std::optional<DiskFile> fromBytes(const std::string& path, std::vector<uint8_t> file,
                                             std::string* why = nullptr);

    const std::string& path() const { return path_; }
    // the file the bytes are saved to: a cue's bin, or path()
    const std::string& storagePath() const { return storagePath_.empty() ? path_ : storagePath_; }
    Container container() const { return container_; }
    // a cd-rom image
    bool compactDisc() const;
    std::vector<uint8_t>& blocks() { return blocks_; }
    const std::vector<uint8_t>& blocks() const { return blocks_; }
    // the hfs volumes, in partition-map order
    std::vector<Partition> partitions() const;
    // has an apple partition map
    bool partitioned() const;

    // written beside the old file, then renamed over it
    bool save(std::string* why = nullptr) const;
    // the whole file as save would write it
    std::optional<std::vector<uint8_t>> toBytes(std::string* why = nullptr) const;

private:
    std::string path_, storagePath_;
    Container container_ = Container::Raw;
    std::vector<uint8_t> blocks_;
    // a raw cd track: the data file and its sectors
    std::vector<uint8_t> raw_;
    size_t trackOffset_ = 0;
    unsigned sectorBytes_ = 0;
    std::vector<uint8_t> tags_;  // Disk Copy 4.2 only
    std::string diskCopyName_;
    uint8_t diskCopyEncoding_ = 0, diskCopyFormat_ = 0;
};

// the same walk over blocks held elsewhere
bool partitioned(const std::vector<uint8_t>& blocks);
std::vector<Partition> partitionsOf(const std::vector<uint8_t>& blocks);

// an a/ux partition's file system, by its superblock's magic number
// berkeley fast (fs_magic at 8192 + 1372); system v (s_magic at 512 + 504)
enum class UnixFileSystem { Fast, SystemV };
std::optional<UnixFileSystem> unixFileSystemAt(const std::vector<uint8_t>& blocks, size_t offset,
                                               size_t length);

// drAtrb bit 8 clear: mounted, or not unmounted since (IM: Files 2-61)
enum class VolumeUse { NoHfsVolume, Unmounted, Mounted };
VolumeUse volumeUse(const std::vector<uint8_t>& blocks);

// an iso 9660 descriptor: "CD001" at sector 16 (ECMA-119 8.1)
bool iso9660(const std::vector<uint8_t>& blocks);

// a raw mode 1 sector, 2352 bytes (ECMA-130 sec. 14)
namespace cd {
inline constexpr unsigned kRawSectorBytes = 2352, kUserDataBytes = 2048, kUserDataOffset = 16;
// sync, mode 1, edc and both parities agree
bool mode1Sector(const uint8_t* sector);
bool mode1Consistent(const uint8_t* sector);
// compute edc, zero field, p and q parity
void encodeMode1(uint8_t* sector);
}  // namespace cd

}  // namespace happymac::hfs
