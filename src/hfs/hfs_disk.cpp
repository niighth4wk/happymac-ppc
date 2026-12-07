// hfs_disk.cpp - disk images for the disk browser
// references: Inside Macintosh: Devices 3-25 to 3-29; Inside Macintosh: Files 2-60; ECMA-130;
//             4.3BSD fs.h; System V filsys.h

#include "happymac/hfs/hfs_disk.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>

#include "happymac/media/disk_copy.hpp"
#include "happymac/media/disk_image.hpp"
#include "happymac/core/file_io.hpp"

namespace happymac::hfs {

namespace {

// "ER" at block 0, "PM" entries from block 1
constexpr uint16_t kDriverDescriptorSignature = 0x4552;
constexpr uint16_t kPartitionSignature = 0x504D;
constexpr size_t kBlock = 512;
enum : unsigned {
    kPmMapBlkCnt = 4, kPmPyPartStart = 8, kPmPartBlkCnt = 12, kPmPartName = 16, kPmParType = 48,
};

uint16_t get16(const uint8_t* p) { return uint16_t(p[0] << 8 | p[1]); }
uint32_t get32(const uint8_t* p) {
    return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3];
}

std::string fixedString(const uint8_t* p, size_t n) {
    size_t len = 0;
    while (len < n && p[len]) ++len;
    return std::string(reinterpret_cast<const char*>(p), len);
}

void say(std::string* why, const std::string& s) { if (why) *why = s; }

bool endsWith(const std::string& s, const char* tail) {
    const size_t n = std::strlen(tail);
    if (s.size() < n) return false;
    for (size_t i = 0; i < n; ++i)
        if (std::tolower(static_cast<unsigned char>(s[s.size() - n + i])) != tail[i]) return false;
    return true;
}

// the raw sector sync field
constexpr uint8_t kSync[12] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
constexpr unsigned kModeByte = 15;

bool readAll(const std::string& path, std::vector<uint8_t>* out) {
    std::FILE* f = openFile(path, "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    const long length = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (length < 0) { std::fclose(f); return false; }
    out->resize(size_t(length));
    const size_t got = std::fread(out->data(), 1, out->size(), f);
    std::fclose(f);
    return got == out->size();
}

// the cue sheet's first data track
struct CueTrack {
    std::string file;
    size_t offset = 0, length = 0;  // bytes in the file; 0 length: to the end
    unsigned sectorBytes = 0;
};

std::optional<CueTrack> firstCueTrack(const std::vector<uint8_t>& sheet, std::string* why) {
    auto upper = [](std::string s) {
        for (char& c : s) c = char(std::toupper(static_cast<unsigned char>(c)));
        return s;
    };
    CueTrack t;
    std::string file;
    // before the first track, in it, in the next
    enum { kBefore, kFirst, kNext } state = kBefore;
    std::optional<uint32_t> index1;
    size_t lineStart = 0;
    const std::string text(sheet.begin(), sheet.end());
    while (lineStart < text.size()) {
        size_t lineEnd = text.find('\n', lineStart);
        if (lineEnd == std::string::npos) lineEnd = text.size();
        std::string line = text.substr(lineStart, lineEnd - lineStart);
        lineStart = lineEnd + 1;
        size_t at = line.find_first_not_of(" \t\r");
        if (at == std::string::npos) continue;
        size_t end = line.find_first_of(" \t\r", at);
        const std::string command = upper(line.substr(at, end == std::string::npos ? std::string::npos : end - at));
        std::string rest = end == std::string::npos ? std::string() : line.substr(end);
        rest.erase(0, std::min(rest.size(), rest.find_first_not_of(" \t")));
        while (!rest.empty() && (rest.back() == '\r' || rest.back() == ' ')) rest.pop_back();
        unsigned number = 0, m = 0, s = 0, f = 0;
        const bool index = command == "INDEX" &&
                           std::sscanf(rest.c_str(), "%u %u:%u:%u", &number, &m, &s, &f) == 4;
        const uint32_t frames = (m * 60 + s) * 75 + f;
        if (command == "FILE") {
            if (state != kBefore) break;  // the track ends with its file
            if (!rest.empty() && rest[0] == '"') file = rest.substr(1, rest.find('"', 1) - 1);
            else file = rest.substr(0, rest.find(' '));
        } else if (command == "TRACK" && state != kBefore) {
            state = kNext;
        } else if (index && state == kNext) {
            if (index1 && frames > *index1) t.length = size_t(frames - *index1) * t.sectorBytes;
            break;
        } else if (command == "TRACK") {
            const std::string mode = upper(rest.substr(rest.find(' ') + 1));
            if (mode == "MODE1/2048") t.sectorBytes = cd::kUserDataBytes;
            else if (mode == "MODE1/2352") t.sectorBytes = cd::kRawSectorBytes;
            else {
                say(why, "The CD's first track is " + mode + "; the Disk Browser opens a disc whose "
                         "first track is Mode 1 data (MODE1/2048 or MODE1/2352).");
                return std::nullopt;
            }
            t.file = file;
            state = kFirst;
        } else if (index && state == kFirst && number == 1) {
            index1 = frames;
        }
    }
    if (state == kBefore || t.file.empty()) { say(why, "The CUE sheet names no track."); return std::nullopt; }
    t.offset = size_t(index1.value_or(0)) * t.sectorBytes;
    return t;
}

}  // namespace

// --- cd-rom sectors ---
// ECMA-130: edc is a 32-bit crc, lsb first, at 2064
// p and q parity: rspc over gf(2^8), two planes of 24 x 43

namespace cd {

namespace {

struct Field {
    uint8_t exp[512]{};
    uint8_t log[256]{};
    Field() {
        unsigned x = 1;
        for (unsigned i = 0; i < 255; ++i) {
            exp[i] = exp[i + 255] = uint8_t(x);
            log[x] = uint8_t(i);
            x <<= 1;
            if (x & 0x100) x ^= 0x11D;     // x^8 + x^4 + x^3 + x^2 + 1
        }
    }
    uint8_t mul(uint8_t a, unsigned power) const { return a ? exp[log[a] + power % 255] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[log[a] + 255 - log[b]] : 0; }
};
const Field& field() { static const Field f; return f; }

uint32_t edc(const uint8_t* p, size_t n) {
    // the edc polynomial, bit-reversed
    constexpr uint32_t kReversed = 0xD8018001;
    uint32_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ ((crc & 1) ? kReversed : 0);
    }
    return crc;
}

constexpr unsigned kParityArea = 12;  // the codewords start at the header
constexpr unsigned kEdcAt = 2064, kZeroAt = 2068, kPAt = 2076, kQAt = 2248;
constexpr unsigned kColumns = 43, kRows = 24, kQWords = 26 * kColumns;   // 1118

// the symbol at word w of a plane
uint8_t& symbol(uint8_t* s, unsigned w, unsigned plane) { return s[kParityArea + 2 * w + plane]; }

// the two parity symbols closing a codeword
void parity(const std::vector<uint8_t>& data, uint8_t* p0, uint8_t* p1) {
    const Field& f = field();
    const unsigned n = unsigned(data.size()) + 2;
    uint8_t s0 = 0, s1 = 0;
    for (unsigned i = 0; i < data.size(); ++i) {
        s0 ^= data[i];
        s1 ^= f.mul(data[i], n - 1 - i);
    }
    // solve p0 and p1 from the two syndromes
    *p0 = f.div(uint8_t(s0 ^ s1), uint8_t(f.exp[1] ^ 1));
    *p1 = uint8_t(s0 ^ *p0);
}

std::vector<unsigned> pWords(unsigned column) {
    std::vector<unsigned> w;
    for (unsigned r = 0; r < kRows + 2; ++r) w.push_back(r * kColumns + column);
    return w;
}
std::vector<unsigned> qWords(unsigned diagonal) {
    std::vector<unsigned> w;
    for (unsigned k = 0; k < kColumns; ++k) w.push_back((diagonal * kColumns + k * (kColumns + 1)) % kQWords);
    w.push_back(kQWords + diagonal);
    w.push_back(kQWords + 26 + diagonal);
    return w;
}

bool syndromesZero(uint8_t* s, const std::vector<unsigned>& words, unsigned plane) {
    const Field& f = field();
    const unsigned n = unsigned(words.size());
    uint8_t s0 = 0, s1 = 0;
    for (unsigned i = 0; i < n; ++i) {
        const uint8_t c = symbol(s, words[i], plane);
        s0 ^= c;
        s1 ^= f.mul(c, n - 1 - i);
    }
    return s0 == 0 && s1 == 0;
}

}  // namespace

bool mode1Sector(const uint8_t* s) {
    return std::memcmp(s, kSync, sizeof kSync) == 0 && s[kModeByte] == 1;
}

void encodeMode1(uint8_t* s) {
    const uint32_t e = edc(s, kEdcAt);
    for (unsigned i = 0; i < 4; ++i) s[kEdcAt + i] = uint8_t(e >> (8 * i));
    std::memset(s + kZeroAt, 0, kPAt - kZeroAt);
    for (unsigned plane = 0; plane < 2; ++plane) {
        for (unsigned c = 0; c < kColumns; ++c) {
            const auto w = pWords(c);
            std::vector<uint8_t> data;
            for (unsigned r = 0; r < kRows; ++r) data.push_back(symbol(s, w[r], plane));
            parity(data, &symbol(s, w[kRows], plane), &symbol(s, w[kRows + 1], plane));
        }
        for (unsigned d = 0; d < 26; ++d) {
            const auto w = qWords(d);
            std::vector<uint8_t> data;
            for (unsigned k = 0; k < kColumns; ++k) data.push_back(symbol(s, w[k], plane));
            parity(data, &symbol(s, w[kColumns], plane), &symbol(s, w[kColumns + 1], plane));
        }
    }
    static_assert(kQAt == kParityArea + 2 * kQWords, "Q parity follows the P parity");
}

bool mode1Consistent(const uint8_t* sector) {
    if (!mode1Sector(sector)) return false;
    std::vector<uint8_t> s(sector, sector + kRawSectorBytes);
    const uint32_t e = edc(s.data(), kEdcAt);
    for (unsigned i = 0; i < 4; ++i)
        if (s[kEdcAt + i] != uint8_t(e >> (8 * i))) return false;
    for (unsigned i = kZeroAt; i < kPAt; ++i)
        if (s[i]) return false;
    for (unsigned plane = 0; plane < 2; ++plane) {
        for (unsigned c = 0; c < kColumns; ++c)
            if (!syndromesZero(s.data(), pWords(c), plane)) return false;
        for (unsigned d = 0; d < 26; ++d)
            if (!syndromesZero(s.data(), qWords(d), plane)) return false;
    }
    return true;
}

}  // namespace cd

std::optional<UnixFileSystem> unixFileSystemAt(const std::vector<uint8_t>& blocks, size_t offset,
                                               size_t length) {
    // the berkeley superblock: SBOFF 8192, fs_magic $011954 at 1372
    constexpr size_t kFastSuperblock = 8192, kFastMagicAt = 1372;
    constexpr uint32_t kFastMagic = 0x011954;
    // the system v superblock: block 1, s_magic $FD187E20 at 504
    constexpr size_t kSystemVSuperblock = 512, kSystemVMagicAt = 504;
    constexpr uint32_t kSystemVMagic = 0xFD187E20;
    if (offset > blocks.size() || length > blocks.size() - offset) return std::nullopt;
    const uint8_t* p = blocks.data() + offset;
    if (length >= kFastSuperblock + kFastMagicAt + 4 &&
        get32(p + kFastSuperblock + kFastMagicAt) == kFastMagic)
        return UnixFileSystem::Fast;
    if (length >= kSystemVSuperblock + kSystemVMagicAt + 4 &&
        get32(p + kSystemVSuperblock + kSystemVMagicAt) == kSystemVMagic)
        return UnixFileSystem::SystemV;
    return std::nullopt;
}

bool iso9660(const std::vector<uint8_t>& blocks) {
    constexpr size_t kDescriptor = 16 * cd::kUserDataBytes;
    return blocks.size() >= kDescriptor + 6 && std::memcmp(blocks.data() + kDescriptor + 1, "CD001", 5) == 0;
}

bool DiskFile::compactDisc() const {
    return container_ == Container::CdRaw || container_ == Container::CdCue || iso9660(blocks_);
}

std::optional<DiskFile> DiskFile::load(const std::string& path, std::string* why) {
    std::vector<uint8_t> file;
    if (!readAll(path, &file)) {
        say(why, "The file could not be read.");
        return std::nullopt;
    }
    return fromBytes(path, std::move(file), why);
}

std::optional<DiskFile> DiskFile::fromBytes(const std::string& path, std::vector<uint8_t> file,
                                            std::string* why) {
    DiskFile d;
    d.path_ = path;
    // a raw cd track: the file, its user data as blocks
    auto unwrap = [&d, why](std::vector<uint8_t> raw, size_t offset, size_t length, unsigned sectorBytes) {
        if (offset > raw.size()) { say(why, "The CD's data track lies outside its file."); return false; }
        if (!length || offset + length > raw.size()) length = raw.size() - offset;
        length -= length % sectorBytes;
        if (!length) { say(why, "The CD's data track has no sectors."); return false; }
        d.raw_ = std::move(raw);
        d.trackOffset_ = offset;
        d.sectorBytes_ = sectorBytes;
        const size_t sectors = length / sectorBytes;
        const unsigned skip = sectorBytes == cd::kRawSectorBytes ? cd::kUserDataOffset : 0;
        d.blocks_.resize(sectors * cd::kUserDataBytes);
        for (size_t i = 0; i < sectors; ++i)
            std::memcpy(d.blocks_.data() + i * cd::kUserDataBytes, d.raw_.data() + offset + i * sectorBytes + skip,
                        cd::kUserDataBytes);
        return true;
    };
    if (endsWith(path, ".cue")) {
        auto track = firstCueTrack(file, why);
        if (!track) return std::nullopt;
        // the bin is relative to the sheet's folder
        const size_t slash = path.find_last_of("/\\");
        std::vector<uint8_t> raw;
        d.storagePath_ = (slash == std::string::npos ? std::string() : path.substr(0, slash + 1)) + track->file;
        if (!readAll(d.storagePath_, &raw)) {
            say(why, "The CUE sheet's data file, " + track->file + ", could not be read.");
            return std::nullopt;
        }
        d.container_ = Container::CdCue;
        if (!unwrap(std::move(raw), track->offset, track->length, track->sectorBytes)) return std::nullopt;
        return d;
    }
    if (file.size() >= cd::kRawSectorBytes && file.size() % cd::kRawSectorBytes == 0 &&
        std::memcmp(file.data(), kSync, sizeof kSync) == 0) {
        // a bin with no sheet: sectors from byte 0
        if (file[kModeByte] != 1) {
            say(why, "This CD image's first sector is not Mode 1 data (its mode byte is " +
                         std::to_string(file[kModeByte]) + "); the Disk Browser opens Mode 1 discs.");
            return std::nullopt;
        }
        d.container_ = Container::CdRaw;
        if (!unwrap(std::move(file), 0, 0, cd::kRawSectorBytes)) return std::nullopt;
        return d;
    }
    if (auto h = diskcopy::readHeader(file)) {
        d.container_ = Container::DiskCopy42;
        d.diskCopyName_ = h->name;
        d.diskCopyEncoding_ = h->encoding;
        d.diskCopyFormat_ = h->format;
        const auto data = file.begin() + diskcopy::Header::kSize;
        d.blocks_.assign(data, data + h->dataSize);
        d.tags_.assign(data + h->dataSize, data + h->dataSize + h->tagSize);
        return d;
    }
    std::string reason;
    auto image = DiskImage::parse(std::move(file), &reason, path);
    if (!image) {
        say(why, "This is not a disk image HappyMac knows (" + reason + ").");
        return std::nullopt;
    }
    switch (image->format()) {
        case DiskImage::Format::Raw: d.container_ = Container::Raw; break;
        case DiskImage::Format::VhdFixed: d.container_ = Container::VhdFixed; break;
        case DiskImage::Format::VhdDynamic: d.container_ = Container::VhdDynamic; break;
        case DiskImage::Format::VhdDifferencing: d.container_ = Container::VhdDifferencing; break;
    }
    d.blocks_ = image->take();
    return d;
}

// the map's block size, 0 if no map (sbBlkSize)
static size_t mapBlockBytes(const std::vector<uint8_t>& blocks) {
    if (blocks.size() < 2 * kBlock || get16(blocks.data()) != kDriverDescriptorSignature) return 0;
    if (get16(blocks.data() + kBlock) == kPartitionSignature) return kBlock;
    const size_t declared = get16(blocks.data() + 2);
    if (declared > kBlock && declared % kBlock == 0 && blocks.size() >= 2 * declared &&
        get16(blocks.data() + declared) == kPartitionSignature)
        return declared;
    return 0;
}

bool partitioned(const std::vector<uint8_t>& blocks) { return mapBlockBytes(blocks) != 0; }

std::vector<Partition> partitionsOf(const std::vector<uint8_t>& blocks) {
    std::vector<Partition> out;
    const size_t block = mapBlockBytes(blocks);
    if (!block) {
        out.push_back(Partition{0, blocks.size(), std::string(), std::string()});
        return out;
    }
    // pmMapBlkCnt, from the first entry
    const uint32_t entries = get32(blocks.data() + block + kPmMapBlkCnt);
    for (uint32_t i = 0; i < entries; ++i) {
        const size_t at = block * (1 + size_t(i));
        if (at + kBlock > blocks.size()) break;
        const uint8_t* e = blocks.data() + at;
        if (get16(e) != kPartitionSignature) break;
        Partition p;
        p.offset = size_t(get32(e + kPmPyPartStart)) * block;
        p.length = size_t(get32(e + kPmPartBlkCnt)) * block;
        p.name = fixedString(e + kPmPartName, 32);
        p.type = fixedString(e + kPmParType, 32);
        if (p.offset + p.length > blocks.size()) continue;
        // an a/ux partition with a file system on it; swap has none
        if (p.type != "Apple_HFS" &&
            !(p.type == "Apple_UNIX_SVR2" && unixFileSystemAt(blocks, p.offset, p.length)))
            continue;
        out.push_back(std::move(p));
    }
    return out;
}

VolumeUse volumeUse(const std::vector<uint8_t>& blocks) {
    // the mdb at logical block 2: drSigWord, drAtrb
    constexpr size_t kMdb = 2 * kBlock;
    constexpr uint16_t kHfsSignature = 0x4244;
    constexpr unsigned kDrAtrb = 10;
    constexpr uint16_t kAtrbUnmounted = 1u << 8;
    bool any = false;
    for (const Partition& p : partitionsOf(blocks)) {
        if (p.length < kMdb + kBlock || p.offset + kMdb + kBlock > blocks.size()) continue;
        const uint8_t* m = blocks.data() + p.offset + kMdb;
        if (get16(m) != kHfsSignature) continue;
        any = true;
        if (!(get16(m + kDrAtrb) & kAtrbUnmounted)) return VolumeUse::Mounted;
    }
    return any ? VolumeUse::Unmounted : VolumeUse::NoHfsVolume;
}

bool DiskFile::partitioned() const { return hfs::partitioned(blocks_); }

std::vector<Partition> DiskFile::partitions() const { return partitionsOf(blocks_); }

std::optional<std::vector<uint8_t>> DiskFile::toBytes(std::string* why) const {
    if (container_ == Container::CdRaw || container_ == Container::CdCue) {
        std::vector<uint8_t> out = raw_;
        const size_t sectors = blocks_.size() / cd::kUserDataBytes;
        const unsigned skip = sectorBytes_ == cd::kRawSectorBytes ? cd::kUserDataOffset : 0;
        for (size_t i = 0; i < sectors; ++i) {
            uint8_t* s = out.data() + trackOffset_ + i * sectorBytes_;
            const uint8_t* data = blocks_.data() + i * cd::kUserDataBytes;
            if (std::memcmp(s + skip, data, cd::kUserDataBytes) == 0) continue;  // unchanged, kept as it was
            if (sectorBytes_ == cd::kRawSectorBytes && !cd::mode1Sector(s)) {
                say(why, "The disk could not be saved: CD sector " + std::to_string(i) +
                             " is not a Mode 1 sector, so its error correction cannot be written again.");
                return std::nullopt;
            }
            std::memcpy(s + skip, data, cd::kUserDataBytes);
            if (sectorBytes_ == cd::kRawSectorBytes) cd::encodeMode1(s);
        }
        return out;
    }
    if (container_ == Container::DiskCopy42) {
        std::vector<uint8_t> out = diskcopy::buildHeader(
            diskCopyName_, blocks_, tags_, tags_.empty() ? 0 : 12, diskCopyEncoding_,
            diskCopyFormat_);
        out.insert(out.end(), blocks_.begin(), blocks_.end());
        out.insert(out.end(), tags_.begin(), tags_.end());
        return out;
    }
    if (container_ == Container::VhdDifferencing) {
        // the parent is never written: only this disk's own sectors
        std::string reason;
        auto out = DiskImage::serializeDifferencing(blocks_, storagePath(), &reason);
        if (!out) say(why, "The disk could not be saved (" + reason + ").");
        return out;
    }
    const DiskImage::Format format =
        container_ == Container::VhdFixed     ? DiskImage::Format::VhdFixed
        : container_ == Container::VhdDynamic ? DiskImage::Format::VhdDynamic
                                              : DiskImage::Format::Raw;
    return DiskImage::fromBlocks(blocks_, format).serialize(format);
}

bool DiskFile::save(std::string* why) const {
    const std::string temporary = storagePath() + ".happymac-new";
    const auto bytes = toBytes(why);
    if (!bytes) return false;
    const std::vector<uint8_t>& out = *bytes;
    bool written = false;
    std::FILE* f = openFile(temporary, "wb");
    if (f) {
        written = std::fwrite(out.data(), 1, out.size(), f) == out.size();
        written = (std::fclose(f) == 0) && written;
    }
    std::error_code ec;
    if (!written) {
        std::filesystem::remove(filePath(temporary), ec);
        say(why, "The disk could not be saved: the new file could not be written.");
        return false;
    }
    std::filesystem::rename(filePath(temporary), filePath(storagePath()), ec);
    if (ec) {
        std::filesystem::remove(filePath(temporary), ec);
        say(why, "The disk could not be saved: the file may be open in another program.");
        return false;
    }
    return true;
}

}  // namespace happymac::hfs
