// disk_image.hpp - hard disk image files: raw and vhd
// references: none (a host file format, not hardware)

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac {

// a hard disk image as a container of 512-byte blocks
// raw: a whole number of blocks, or refused
// vhd: fixed, dynamic and differencing; every field checked
// a differencing disk reads through to its parent, and is written
// back as a differencing disk: the parent is never changed
class DiskImage {
public:
    static constexpr unsigned kBlockSize = 512;

    enum class Format { Raw, VhdFixed, VhdDynamic, VhdDifferencing };

    // load, detecting the format; why says why not
    static std::optional<DiskImage> load(const std::string& path,
                                         std::string* why = nullptr);

    // a new blank image; the guest formats it (not differencing)
    static bool create(const std::string& path, size_t blocks, Format format,
                       std::string* why = nullptr);

    // the same, from memory; path finds a differencing disk's parent
    static std::optional<DiskImage> parse(std::vector<uint8_t> file,
                                          std::string* why = nullptr,
                                          const std::string& path = {});
    // the file's bytes in format (not differencing: see below)
    std::vector<uint8_t> serialize(Format format) const;
    // blocks as the differencing disk at path, branched from its parent:
    // the sectors that differ from the parent, its locators kept
    static std::optional<std::vector<uint8_t>> serializeDifferencing(
        const std::vector<uint8_t>& blocks, const std::string& path,
        std::string* why = nullptr);

    // write the blocks back in format
    bool save(const std::string& path, Format format,
              std::string* why = nullptr) const;
    bool save(const std::string& path, std::string* why = nullptr) const {
        return save(path, format_, why);
    }

    Format format() const { return format_; }
    static const char* formatName(Format f);
    // the format a file name suggests
    static Format formatForExtension(const std::string& path);

    const std::vector<uint8_t>& blocks() const { return blocks_; }
    std::vector<uint8_t>& blocks() { return blocks_; }
    std::vector<uint8_t> take() { return std::move(blocks_); }
    size_t blockCount() const { return blocks_.size() / kBlockSize; }

    // the largest disk this will build
    static constexpr size_t kMaxBlocks = 4ull * 1024 * 1024 * 1024 / kBlockSize
                                         * 8;  // 32 GB

    // wrap blocks already in memory
    static DiskImage fromBlocks(std::vector<uint8_t> blocks, Format format) {
        return DiskImage(std::move(blocks), format);
    }

    // how many differencing disks deep a chain may go
    static constexpr unsigned kMaxChainDepth = 16;

private:
    DiskImage(std::vector<uint8_t> blocks, Format format)
        : blocks_(std::move(blocks)), format_(format) {}
    static std::optional<DiskImage> parseAt(std::vector<uint8_t> file, std::string* why,
                                            const std::string& path, unsigned depth);

    std::vector<uint8_t> blocks_;
    Format format_ = Format::Raw;
};

}  // namespace happymac
