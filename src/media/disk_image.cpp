// disk_image.cpp - raw and vhd hard disk images
// references: none (a host file format; every field is cross-checked)

#include "happymac/media/disk_image.hpp"

#include "happymac/core/file_io.hpp"

#include <cstdio>
#include <algorithm>
#include <cstring>
#include <ctime>

namespace happymac {
namespace {

constexpr size_t kFooterSize = 512;
constexpr size_t kBlockSize = DiskImage::kBlockSize;
constexpr size_t kDynamicHeaderSize = 1024;
constexpr uint32_t kUnallocated = 0xFFFFFFFFu;
constexpr uint32_t kDiskTypeFixed = 2;
constexpr uint32_t kDiskTypeDynamic = 3;
constexpr uint32_t kDiskTypeDifferencing = 4;
// two megabytes, as every vhd seen uses
constexpr uint32_t kDefaultBlockSize = 0x200000;

void fail(std::string* why, const char* what) {
    if (why) *why = what;
}

uint32_t be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
uint64_t be64(const uint8_t* p) {
    return (static_cast<uint64_t>(be32(p)) << 32) | be32(p + 4);
}
void putBe16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v);
}
void putBe32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>(v >> 16);
    p[2] = static_cast<uint8_t>(v >> 8);
    p[3] = static_cast<uint8_t>(v);
}
void putBe64(uint8_t* p, uint64_t v) {
    putBe32(p, static_cast<uint32_t>(v >> 32));
    putBe32(p + 4, static_cast<uint32_t>(v));
}

// footer checksum: one's complement of the byte sum
uint32_t footerChecksum(const uint8_t* footer, size_t length) {
    uint32_t sum = 0;
    for (size_t i = 0; i < length; ++i) {
        if (i >= 64 && i < 68) continue;  // the checksum field
        sum += footer[i];
    }
    return ~sum;
}

uint32_t headerChecksum(const uint8_t* header, size_t length) {
    uint32_t sum = 0;
    for (size_t i = 0; i < length; ++i) {
        if (i >= 36 && i < 40) continue;  // the checksum field
        sum += header[i];
    }
    return ~sum;
}

// seconds since 2000-01-01 utc
uint32_t vhdTimestamp() {
    const std::time_t now = std::time(nullptr);
    std::tm epoch = {};
    epoch.tm_year = 100;   // 2000
    epoch.tm_mon = 0;
    epoch.tm_mday = 1;
    const std::time_t base = std::mktime(&epoch);
    if (now <= base) return 0;
    return static_cast<uint32_t>(now - base);
}

// the c/h/s triple the footer expects
void geometry(uint64_t totalSectors, uint16_t* cylinders, uint8_t* heads,
              uint8_t* sectorsPerTrack) {
    if (totalSectors > 65535ull * 16 * 255) totalSectors = 65535ull * 16 * 255;
    uint64_t spt, headCount, cylinderTimesHeads;
    if (totalSectors >= 65535ull * 16 * 63) {
        spt = 255;
        headCount = 16;
        cylinderTimesHeads = totalSectors / spt;
    } else {
        spt = 17;
        cylinderTimesHeads = totalSectors / spt;
        headCount = (cylinderTimesHeads + 1023) / 1024;
        if (headCount < 4) headCount = 4;
        if (cylinderTimesHeads >= headCount * 1024 || headCount > 16) {
            spt = 31;
            headCount = 16;
            cylinderTimesHeads = totalSectors / spt;
        }
        if (cylinderTimesHeads >= headCount * 1024) {
            spt = 63;
            headCount = 16;
            cylinderTimesHeads = totalSectors / spt;
        }
    }
    *cylinders = static_cast<uint16_t>(cylinderTimesHeads / headCount);
    *heads = static_cast<uint8_t>(headCount);
    *sectorsPerTrack = static_cast<uint8_t>(spt);
}

std::vector<uint8_t> buildFooter(uint64_t byteSize, uint32_t diskType,
                                 uint64_t dataOffset) {
    std::vector<uint8_t> f(kFooterSize, 0);
    std::memcpy(f.data(), "conectix", 8);
    putBe32(f.data() + 8, 0x00000002);          // features: reserved bit
    putBe32(f.data() + 12, 0x00010000);         // file format version 1.0
    putBe64(f.data() + 16, dataOffset);
    putBe32(f.data() + 24, vhdTimestamp());
    std::memcpy(f.data() + 28, "hmac", 4);      // creator application
    putBe32(f.data() + 32, 0x00010000);         // creator version
    std::memcpy(f.data() + 36, "Wi2k", 4);      // creator host OS
    putBe64(f.data() + 40, byteSize);           // original size
    putBe64(f.data() + 48, byteSize);           // current size
    uint16_t cylinders = 0;
    uint8_t heads = 0, spt = 0;
    geometry(byteSize / DiskImage::kBlockSize, &cylinders, &heads, &spt);
    putBe16(f.data() + 56, cylinders);
    f[58] = heads;
    f[59] = spt;
    putBe32(f.data() + 60, diskType);
    // a unique id from the clock; a differencing child names its parent by it
    const uint32_t stamp = vhdTimestamp();
    for (int i = 0; i < 16; ++i)
        f[68 + i] = static_cast<uint8_t>((stamp >> ((i % 4) * 8)) ^ (i * 37));
    f[84] = 0;  // not saved state
    putBe32(f.data() + 64, footerChecksum(f.data(), kFooterSize));
    return f;
}

bool writeAll(const std::string& path, const std::vector<uint8_t>& bytes,
              std::string* why) {
    FILE* f = openFile(path, "wb");
    if (!f) { fail(why, "could not open the file for writing"); return false; }
    const size_t written = std::fwrite(bytes.data(), 1, bytes.size(), f);
    std::fclose(f);
    if (written != bytes.size()) {
        fail(why, "could not write the whole file - is the disk full?");
        return false;
    }
    return true;
}

// --- dynamic and differencing layout ---

struct Layout {
    uint64_t headerAt, tableAt;
    uint32_t entries, blockBytes, bitmapBytes;
};

// the dynamic header and block table, checked against the file
std::optional<Layout> readLayout(const std::vector<uint8_t>& file, uint64_t size,
                                 std::string* why) {
    const uint8_t* footer = file.data() + file.size() - kFooterSize;
    Layout l{};
    l.headerAt = be64(footer + 16);
    if (l.headerAt + kDynamicHeaderSize > file.size()) {
        fail(why, "the VHD's dynamic header lies outside the file");
        return std::nullopt;
    }
    const uint8_t* header = file.data() + l.headerAt;
    if (std::memcmp(header, "cxsparse", 8) != 0) {
        fail(why, "the VHD's dynamic header is missing");
        return std::nullopt;
    }
    if (be32(header + 36) != headerChecksum(header, kDynamicHeaderSize)) {
        fail(why, "the VHD's dynamic header checksum does not agree");
        return std::nullopt;
    }
    l.tableAt = be64(header + 16);
    l.entries = be32(header + 28);
    l.blockBytes = be32(header + 32);
    if (l.blockBytes == 0 || l.blockBytes % kBlockSize != 0) {
        fail(why, "the VHD's block size is not a whole number of 512-byte "
                  "blocks");
        return std::nullopt;
    }
    if (l.tableAt + uint64_t(l.entries) * 4 > file.size()) {
        fail(why, "the VHD's block table lies outside the file");
        return std::nullopt;
    }
    if (uint64_t(l.entries) * l.blockBytes < size) {
        fail(why, "the VHD's block table is too small for the disk it "
                  "describes");
        return std::nullopt;
    }
    // a sector bitmap before each block, sector-rounded
    const uint32_t sectorsPerBlock = l.blockBytes / kBlockSize;
    l.bitmapBytes =
        ((sectorsPerBlock + 7) / 8 + kBlockSize - 1) / kBlockSize * kBlockSize;
    return l;
}

// --- a differencing disk's parent ---

// the header's parent fields and locator table
constexpr size_t kParentIdAt = 40, kParentIdBytes = 16;
constexpr size_t kParentNameAt = 64, kParentNameBytes = 512;
constexpr size_t kLocatorsAt = 576, kLocatorBytes = 24, kLocatorCount = 8;
constexpr size_t kFooterIdAt = 68;

std::optional<std::vector<uint8_t>> readFileBytes(const std::string& path) {
    FILE* f = openFile(path, "rb");
    if (!f) return std::nullopt;
    std::fseek(f, 0, SEEK_END);
    const long length = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (length <= 0) { std::fclose(f); return std::nullopt; }
    std::vector<uint8_t> bytes(static_cast<size_t>(length));
    const size_t read = std::fread(bytes.data(), 1, bytes.size(), f);
    std::fclose(f);
    if (read != bytes.size()) return std::nullopt;
    return bytes;
}

void putUtf8(std::string& out, uint32_t c) {
    if (c < 0x80) { out += char(c); return; }
    if (c < 0x800) {
        out += char(0xC0 | (c >> 6));
    } else {
        if (c < 0x10000) {
            out += char(0xE0 | (c >> 12));
        } else {
            out += char(0xF0 | (c >> 18));
            out += char(0x80 | ((c >> 12) & 0x3F));
        }
        out += char(0x80 | ((c >> 6) & 0x3F));
    }
    out += char(0x80 | (c & 0x3F));
}

// utf-16 to utf-8, to the first nul
// sources disagree on a windows locator's byte order: the path decides
// (a character below u+0100 has a zero high byte, on whichever side)
std::string fromUtf16(const uint8_t* p, size_t bytes, bool assumeBigEndian) {
    size_t zeroFirst = 0, zeroSecond = 0;
    for (size_t i = 0; i + 1 < bytes; i += 2) {
        if (!p[i] && !p[i + 1]) break;
        if (!p[i]) ++zeroFirst;
        if (!p[i + 1]) ++zeroSecond;
    }
    const bool bigEndian = zeroFirst == zeroSecond ? assumeBigEndian : zeroFirst > zeroSecond;
    std::string out;
    for (size_t i = 0; i + 1 < bytes; i += 2) {
        uint32_t c = bigEndian ? (uint32_t(p[i]) << 8 | p[i + 1]) : (uint32_t(p[i + 1]) << 8 | p[i]);
        if (c == 0) break;
        if (c >= 0xD800 && c < 0xDC00 && i + 3 < bytes) {
            const uint32_t low = bigEndian ? (uint32_t(p[i + 2]) << 8 | p[i + 3])
                                           : (uint32_t(p[i + 3]) << 8 | p[i + 2]);
            if (low >= 0xDC00 && low < 0xE000) {
                c = 0x10000 + ((c - 0xD800) << 10) + (low - 0xDC00);
                i += 2;
            }
        }
        putUtf8(out, c);
    }
    return out;
}

std::string directoryOf(const std::string& path) {
    const size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? std::string() : path.substr(0, slash + 1);
}

std::string forwardSlashes(std::string s) {
    for (char& c : s) if (c == '\\') c = '/';
    return s;
}

// a file url (macx locator) as a path
std::string fromFileUrl(std::string url) {
    if (url.rfind("file://", 0) == 0) url = url.substr(7);
    if (url.rfind("localhost/", 0) == 0) url = url.substr(9);
    std::string out;
    for (size_t i = 0; i < url.size(); ++i) {
        if (url[i] == '%' && i + 2 < url.size()) {
            out += char(std::stoi(url.substr(i + 1, 2), nullptr, 16));
            i += 2;
        } else {
            out += url[i];
        }
    }
    // "/C:/..." on windows
    if (out.size() > 2 && out[0] == '/' && out[2] == ':') out = out.substr(1);
    return out;
}

// the places a differencing disk says its parent is, most specific first
std::vector<std::string> parentCandidates(const std::vector<uint8_t>& file, const uint8_t* header,
                                          const std::string& childPath) {
    const std::string dir = directoryOf(childPath);
    std::vector<std::string> relative, absolute, url;
    for (size_t k = 0; k < kLocatorCount; ++k) {
        const uint8_t* e = header + kLocatorsAt + k * kLocatorBytes;
        const uint32_t length = be32(e + 8);
        const uint64_t at = be64(e + 16);
        if (length == 0 || at + length > file.size()) continue;
        const uint8_t* data = file.data() + at;
        if (std::memcmp(e, "W2ru", 4) == 0) {
            std::string rel = forwardSlashes(fromUtf16(data, length, false));
            while (rel.rfind("./", 0) == 0) rel = rel.substr(2);
            relative.push_back(dir + rel);
        } else if (std::memcmp(e, "W2ku", 4) == 0) {
            absolute.push_back(forwardSlashes(fromUtf16(data, length, false)));
        } else if (std::memcmp(e, "MacX", 4) == 0) {
            url.push_back(fromFileUrl(std::string(reinterpret_cast<const char*>(data), length)
                                          .c_str()));
        }
    }
    std::vector<std::string> out = relative;
    out.insert(out.end(), absolute.begin(), absolute.end());
    out.insert(out.end(), url.begin(), url.end());
    // last, the parent's name beside this disk (big-endian, as the header's own field)
    std::string name = forwardSlashes(fromUtf16(header + kParentNameAt, kParentNameBytes, true));
    const size_t slash = name.find_last_of('/');
    if (slash != std::string::npos) name = name.substr(slash + 1);
    if (!name.empty()) out.push_back(dir + name);
    return out;
}

struct ParentFile {
    std::string path;
    std::vector<uint8_t> bytes;
};

// the parent the header names, found and checked by its id and size
std::optional<ParentFile> findParent(const std::vector<uint8_t>& file, const uint8_t* header,
                                     const std::string& childPath, uint64_t size,
                                     std::string* why) {
    if (childPath.empty()) {
        fail(why, "this is a differencing VHD, which can be read only from its file, "
                  "beside the parent disk it was branched from");
        return std::nullopt;
    }
    std::string mismatch;
    for (const std::string& candidate : parentCandidates(file, header, childPath)) {
        auto bytes = readFileBytes(candidate);
        if (!bytes) continue;
        const bool isVhd = bytes->size() > kFooterSize &&
                           std::memcmp(bytes->data() + bytes->size() - kFooterSize, "conectix", 8) == 0;
        const uint8_t* footer = bytes->data() + bytes->size() - kFooterSize;
        if (!isVhd || std::memcmp(footer + kFooterIdAt, header + kParentIdAt, kParentIdBytes) != 0) {
            mismatch = candidate;
            continue;
        }
        if (be64(footer + 48) != size) {
            fail(why, "the differencing VHD's parent is not the same size as the disk");
            return std::nullopt;
        }
        return ParentFile{candidate, std::move(*bytes)};
    }
    if (!mismatch.empty()) {
        fail(why, ("the differencing VHD's parent was found at " + mismatch +
                   ", but it is not the disk this one was branched from").c_str());
        return std::nullopt;
    }
    fail(why, "the differencing VHD's parent disk was not found where it says it is");
    return std::nullopt;
}

}  // namespace

const char* DiskImage::formatName(Format f) {
    switch (f) {
        case Format::Raw: return "raw";
        case Format::VhdFixed: return "VHD, fixed";
        case Format::VhdDifferencing: return "VHD, differencing";
        default: return "VHD, dynamic";
    }
}

DiskImage::Format DiskImage::formatForExtension(const std::string& path) {
    const size_t dot = path.rfind('.');
    if (dot == std::string::npos) return Format::Raw;
    std::string ext = path.substr(dot + 1);
    for (char& c : ext) c = static_cast<char>(std::tolower(c));
    if (ext == "vhd") return Format::VhdFixed;
    return Format::Raw;
}

std::optional<DiskImage> DiskImage::load(const std::string& path,
                                         std::string* why) {
    FILE* f = openFile(path, "rb");
    if (!f) { fail(why, "the file could not be opened"); return std::nullopt; }
    std::fseek(f, 0, SEEK_END);
    const long length = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (length <= 0) {
        std::fclose(f);
        fail(why, "the file is empty");
        return std::nullopt;
    }
    std::vector<uint8_t> file(static_cast<size_t>(length));
    const size_t read = std::fread(file.data(), 1, file.size(), f);
    std::fclose(f);
    if (read != file.size()) {
        fail(why, "the file could not be read to the end");
        return std::nullopt;
    }
    return parse(std::move(file), why, path);
}

std::optional<DiskImage> DiskImage::parse(std::vector<uint8_t> file, std::string* why,
                                          const std::string& path) {
    return parseAt(std::move(file), why, path, 0);
}

std::optional<DiskImage> DiskImage::parseAt(std::vector<uint8_t> file, std::string* why,
                                            const std::string& path, unsigned depth) {
    if (file.empty()) { fail(why, "the file is empty"); return std::nullopt; }
    // a vhd ends with its footer; else raw
    const bool looksLikeVhd =
        file.size() > kFooterSize &&
        std::memcmp(file.data() + file.size() - kFooterSize, "conectix", 8) == 0;
    if (!looksLikeVhd) {
        if (file.size() % kBlockSize != 0) {
            fail(why, "a raw disk image must be a whole number of 512-byte "
                      "blocks, and this file is not");
            return std::nullopt;
        }
        return DiskImage(std::move(file), Format::Raw);
    }

    const uint8_t* footer = file.data() + file.size() - kFooterSize;
    if (be32(footer + 64) != footerChecksum(footer, kFooterSize)) {
        fail(why, "the VHD footer's checksum does not agree with the footer, so "
                  "the file is damaged");
        return std::nullopt;
    }
    const uint32_t type = be32(footer + 60);
    const uint64_t size = be64(footer + 48);
    if (size == 0 || size % kBlockSize != 0) {
        fail(why, "the VHD records a size that is not a whole number of "
                  "512-byte blocks");
        return std::nullopt;
    }
    if (type == kDiskTypeFixed) {
        // the footer says how much data there is
        if (file.size() - kFooterSize != size) {
            fail(why, "the VHD's recorded size does not match the file's length");
            return std::nullopt;
        }
        file.resize(static_cast<size_t>(size));
        return DiskImage(std::move(file), Format::VhdFixed);
    }

    if (type != kDiskTypeDynamic && type != kDiskTypeDifferencing) {
        fail(why, "the VHD is of a kind this emulator does not read");
        return std::nullopt;
    }

    // dynamic or differencing: a block table; only written blocks present
    const auto layout = readLayout(file, size, why);
    if (!layout) return std::nullopt;
    const uint8_t* header = file.data() + layout->headerAt;

    std::vector<uint8_t> blocks;
    const bool differencing = type == kDiskTypeDifferencing;
    if (differencing) {
        // the parent first; this disk's own sectors go over it
        if (depth >= kMaxChainDepth) {
            fail(why, "the VHD's chain of parent disks is too long (or loops)");
            return std::nullopt;
        }
        const auto parent = findParent(file, header, path, size, why);
        if (!parent) return std::nullopt;
        std::string parentWhy;
        auto loaded = parseAt(parent->bytes, &parentWhy, parent->path, depth + 1);
        if (!loaded) {
            fail(why, ("the differencing VHD's parent could not be read: " + parentWhy).c_str());
            return std::nullopt;
        }
        blocks = loaded->take();
    } else {
        blocks.assign(static_cast<size_t>(size), 0);
    }

    const uint32_t sectorsPerBlock = layout->blockBytes / kBlockSize;
    for (uint32_t i = 0; i < layout->entries; ++i) {
        const uint64_t offset = uint64_t(be32(file.data() + layout->tableAt + i * 4));
        if (offset == kUnallocated) continue;  // zero, or the parent's
        const uint64_t bitmapAt = offset * kBlockSize;
        const uint64_t at = bitmapAt + layout->bitmapBytes;
        const uint64_t into = uint64_t(i) * layout->blockBytes;
        if (into >= size) continue;
        uint64_t span = layout->blockBytes;
        if (into + span > size) span = size - into;
        if (at + span > file.size()) {
            fail(why, "the VHD names a data block that lies outside the file");
            return std::nullopt;
        }
        if (!differencing) {
            std::memcpy(blocks.data() + into, file.data() + at, static_cast<size_t>(span));
            continue;
        }
        // a set bit: the sector is here, else the parent's (msb is sector 0)
        const uint32_t sectors = static_cast<uint32_t>(span / kBlockSize);
        for (uint32_t s = 0; s < sectors && s < sectorsPerBlock; ++s) {
            if (!(file[size_t(bitmapAt + s / 8)] & (0x80u >> (s % 8)))) continue;
            std::memcpy(blocks.data() + into + uint64_t(s) * kBlockSize,
                        file.data() + at + uint64_t(s) * kBlockSize, kBlockSize);
        }
    }
    return DiskImage(std::move(blocks), differencing ? Format::VhdDifferencing
                                                     : Format::VhdDynamic);
}

bool DiskImage::save(const std::string& path, Format format,
                     std::string* why) const {
    if (format == Format::VhdDifferencing) {
        // built from the file as it is now, before it is replaced
        auto bytes = serializeDifferencing(blocks_, path, why);
        return bytes && writeAll(path, *bytes, why);
    }
    return writeAll(path, serialize(format), why);
}

std::vector<uint8_t> DiskImage::serialize(Format format) const {
    const uint64_t size = blocks_.size();
    if (format == Format::Raw) return blocks_;
    if (format == Format::VhdDifferencing) return {};  // needs its parent: serializeDifferencing

    if (format == Format::VhdFixed) {
        std::vector<uint8_t> out = blocks_;
        const std::vector<uint8_t> footer =
            buildFooter(size, kDiskTypeFixed, 0xFFFFFFFFFFFFFFFFull);
        out.insert(out.end(), footer.begin(), footer.end());
        return out;
    }

    // dynamic: footer, header, table, then nonzero blocks
    const uint32_t blockBytes = kDefaultBlockSize;
    const uint32_t entries =
        static_cast<uint32_t>((size + blockBytes - 1) / blockBytes);
    const uint32_t sectorsPerBlock = blockBytes / kBlockSize;
    const uint32_t bitmapBytes =
        ((sectorsPerBlock + 7) / 8 + kBlockSize - 1) / kBlockSize * kBlockSize;

    const std::vector<uint8_t> footer =
        buildFooter(size, kDiskTypeDynamic, kFooterSize);

    std::vector<uint8_t> header(kDynamicHeaderSize, 0);
    std::memcpy(header.data(), "cxsparse", 8);
    putBe64(header.data() + 8, 0xFFFFFFFFFFFFFFFFull);
    putBe64(header.data() + 16, kFooterSize + kDynamicHeaderSize);
    putBe32(header.data() + 24, 0x00010000);
    putBe32(header.data() + 28, entries);
    putBe32(header.data() + 32, blockBytes);
    putBe32(header.data() + 36, headerChecksum(header.data(), header.size()));

    const uint64_t tableAt = kFooterSize + kDynamicHeaderSize;
    const uint64_t tableBytes =
        (uint64_t(entries) * 4 + kBlockSize - 1) / kBlockSize * kBlockSize;

    std::vector<uint8_t> out;
    out.reserve(static_cast<size_t>(tableAt + tableBytes + size + kFooterSize));
    out.insert(out.end(), footer.begin(), footer.end());  // the leading copy
    out.insert(out.end(), header.begin(), header.end());
    const size_t tableStart = out.size();
    out.resize(out.size() + static_cast<size_t>(tableBytes), 0xFF);

    for (uint32_t i = 0; i < entries; ++i) {
        const uint64_t from = uint64_t(i) * blockBytes;
        uint64_t span = blockBytes;
        if (from + span > size) span = size - from;
        bool used = false;
        for (uint64_t b = 0; b < span && !used; ++b)
            if (blocks_[static_cast<size_t>(from + b)]) used = true;
        if (!used) continue;  // unallocated; reads back as zero

        putBe32(out.data() + tableStart + i * 4,
                static_cast<uint32_t>(out.size() / kBlockSize));
        // every sector of an allocated block present
        out.insert(out.end(), bitmapBytes, 0xFF);
        out.insert(out.end(), blocks_.begin() + static_cast<size_t>(from),
                   blocks_.begin() + static_cast<size_t>(from + span));
        if (span < blockBytes)
            out.insert(out.end(), static_cast<size_t>(blockBytes - span), 0);
    }
    out.insert(out.end(), footer.begin(), footer.end());
    return out;
}

bool DiskImage::create(const std::string& path, size_t blocks, Format format,
                       std::string* why) {
    if (blocks == 0) { fail(why, "a disk of no blocks is not a disk"); return false; }
    if (format == Format::VhdDifferencing) {
        fail(why, "a differencing disk is branched from a parent, not created blank");
        return false;
    }
    if (blocks > kMaxBlocks) {
        fail(why, "that is larger than this emulator will build");
        return false;
    }
    const DiskImage image(std::vector<uint8_t>(blocks * kBlockSize, 0), format);
    return image.save(path, format, why);
}

// --- writing a differencing disk ---

std::optional<std::vector<uint8_t>> DiskImage::serializeDifferencing(
    const std::vector<uint8_t>& blocks, const std::string& path, std::string* why) {
    auto original = readFileBytes(path);
    if (!original || original->size() <= kFooterSize ||
        std::memcmp(original->data() + original->size() - kFooterSize, "conectix", 8) != 0) {
        fail(why, "a differencing VHD is written back only over its own file, and "
                  "there is none at this path");
        return std::nullopt;
    }
    const std::vector<uint8_t>& file = *original;
    std::vector<uint8_t> footer(file.end() - kFooterSize, file.end());
    const uint64_t size = be64(footer.data() + 48);
    if (be32(footer.data() + 60) != kDiskTypeDifferencing || size != blocks.size()) {
        fail(why, "the file to write over is not this differencing disk");
        return std::nullopt;
    }
    const auto layout = readLayout(file, size, why);
    if (!layout) return std::nullopt;
    const uint8_t* oldHeader = file.data() + layout->headerAt;
    const auto parentFile = findParent(file, oldHeader, path, size, why);
    if (!parentFile) return std::nullopt;
    std::string parentWhy;
    auto parent = parseAt(parentFile->bytes, &parentWhy, parentFile->path, 1);
    if (!parent) {
        fail(why, ("the differencing VHD's parent could not be read: " + parentWhy).c_str());
        return std::nullopt;
    }
    const std::vector<uint8_t>& base = parent->blocks();

    // footer, header, table, the locators' data, then the blocks that differ
    std::vector<uint8_t> header(oldHeader, oldHeader + kDynamicHeaderSize);
    const uint64_t tableAt = kFooterSize + kDynamicHeaderSize;
    const uint64_t tableBytes =
        (uint64_t(layout->entries) * 4 + kBlockSize - 1) / kBlockSize * kBlockSize;
    std::vector<uint8_t> out(static_cast<size_t>(tableAt + tableBytes), 0);
    std::fill(out.begin() + tableAt, out.end(), 0xFF);
    putBe64(header.data() + 16, tableAt);

    for (size_t k = 0; k < kLocatorCount; ++k) {
        uint8_t* e = header.data() + kLocatorsAt + k * kLocatorBytes;
        const uint32_t space = be32(e + 4);
        const uint32_t length = be32(e + 8);
        const uint64_t at = be64(e + 16);
        if (be32(e) == 0 || length == 0 || at + length > file.size()) continue;
        // the space is sectors in the format, bytes in some writers: keep it as found
        const uint64_t spaceBytes =
            (uint64_t(space) * kBlockSize >= length && space < 0x10000u) ? uint64_t(space) * kBlockSize
                                                                         : space;
        const uint64_t room = (std::max<uint64_t>(spaceBytes, length) + kBlockSize - 1) /
                              kBlockSize * kBlockSize;
        putBe64(e + 16, out.size());
        const size_t from = out.size();
        out.resize(out.size() + static_cast<size_t>(room), 0);
        std::memcpy(out.data() + from, file.data() + at, length);
    }
    putBe32(header.data() + 36, headerChecksum(header.data(), kDynamicHeaderSize));

    const uint32_t sectorsPerBlock = layout->blockBytes / kBlockSize;
    for (uint32_t i = 0; i < layout->entries; ++i) {
        const uint64_t into = uint64_t(i) * layout->blockBytes;
        if (into >= size) break;
        uint64_t span = layout->blockBytes;
        if (into + span > size) span = size - into;
        std::vector<uint8_t> bitmap(layout->bitmapBytes, 0);
        bool any = false;
        for (uint32_t s = 0; s < span / kBlockSize && s < sectorsPerBlock; ++s) {
            const size_t a = static_cast<size_t>(into + uint64_t(s) * kBlockSize);
            if (std::memcmp(blocks.data() + a, base.data() + a, kBlockSize) == 0) continue;
            bitmap[s / 8] = static_cast<uint8_t>(bitmap[s / 8] | (0x80u >> (s % 8)));
            any = true;
        }
        if (!any) continue;  // the parent's, every sector
        putBe32(out.data() + tableAt + i * 4, static_cast<uint32_t>(out.size() / kBlockSize));
        out.insert(out.end(), bitmap.begin(), bitmap.end());
        out.insert(out.end(), blocks.begin() + static_cast<size_t>(into),
                   blocks.begin() + static_cast<size_t>(into + span));
        if (span < layout->blockBytes)
            out.insert(out.end(), static_cast<size_t>(layout->blockBytes - span), 0);
    }

    putBe64(footer.data() + 16, kFooterSize);  // the header follows the leading copy
    putBe32(footer.data() + 64, footerChecksum(footer.data(), kFooterSize));
    std::memcpy(out.data(), footer.data(), kFooterSize);
    std::memcpy(out.data() + kFooterSize, header.data(), kDynamicHeaderSize);
    out.insert(out.end(), footer.begin(), footer.end());
    return out;
}

}  // namespace happymac
