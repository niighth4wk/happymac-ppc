// cd_disc.cpp - a compact disc read from an iso image or cue sheet
// references: Centris/Quadra 800 Developer Note appendix A

#include "happymac/media/cd_disc.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

#include "happymac/media/disk_copy.hpp"
#include "happymac/core/file_io.hpp"

namespace happymac {

const uint8_t CdDisc::kSilence[CdDisc::kRawSectorBytes] = {};

CdDisc::CdDisc(std::vector<uint8_t> iso) : bytes_(std::move(iso)) {
    if (bytes_.size() % kUserDataBytes)
        bytes_.resize((bytes_.size() / kUserDataBytes + 1) * kUserDataBytes, 0);
    leadOut_ = uint32_t(bytes_.size() / kUserDataBytes);
    CdTrack t;
    t.number = 1;
    t.end = leadOut_;
    tracks_.push_back(t);
}

namespace {

bool readFile(const std::string& path, std::vector<uint8_t>& out) {
    std::ifstream in(filePath(path), std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

std::string upper(std::string s) {
    for (char& c : s) c = char(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

// mm:ss:ff as sectors
bool parseMsf(const std::string& text, uint32_t& frames) {
    unsigned m = 0, s = 0, f = 0;
    char c1 = 0, c2 = 0;
    std::istringstream in(text);
    if (!(in >> m >> c1 >> s >> c2 >> f) || c1 != ':' || c2 != ':' || s >= 60 ||
        f >= CdDisc::kSectorsPerSecond)
        return false;
    frames = (m * 60 + s) * CdDisc::kSectorsPerSecond + f;
    return true;
}

// the rest of a line; a quoted name kept whole
std::string quotedOrWord(std::istringstream& in) {
    in >> std::ws;
    std::string name;
    if (in.peek() == '"') {
        in.get();
        std::getline(in, name, '"');
    } else {
        in >> name;
    }
    return name;
}

}  // namespace

std::optional<CdDisc> CdDisc::open(const std::string& path, std::string* why) {
    auto fail = [&](const std::string& reason) -> std::optional<CdDisc> {
        if (why) *why = reason;
        return std::nullopt;
    };
    std::string extension = std::filesystem::path(filePath(path)).extension().string();
    if (upper(extension) != ".CUE") {
        std::vector<uint8_t> bytes;
        if (!readFile(path, bytes)) return fail("the file could not be opened");
        if (bytes.empty()) return fail("the file is empty");
        // .image: raw sectors (disk copy 6) or a disk copy 4.2 container
        if (const auto header = diskcopy::readHeader(bytes)) {
            const auto first = bytes.begin() + std::ptrdiff_t(diskcopy::Header::kSize);
            bytes = std::vector<uint8_t>(first, first + std::ptrdiff_t(header->dataSize));
            if (bytes.empty()) return fail("the Disk Copy image holds no data");
        }
        return CdDisc(std::move(bytes));
    }

    std::vector<uint8_t> sheetBytes;
    if (!readFile(path, sheetBytes)) return fail("the CUE sheet could not be opened");
    const std::filesystem::path folder = std::filesystem::path(filePath(path)).parent_path();

    // each file's tracks; laid out once the sheet is read
    struct SheetTrack {
        unsigned number = 0;
        bool audio = false;
        unsigned sectorBytes = 0;
        uint32_t silentPregap = 0;  // PREGAP: not in the file
        std::optional<uint32_t> index0, index1;  // sectors into the file
    };
    struct SheetFile {
        std::vector<uint8_t> bytes;
        std::vector<SheetTrack> tracks;
    };
    std::vector<SheetFile> files;

    std::istringstream sheet(std::string(sheetBytes.begin(), sheetBytes.end()));
    std::string line;
    unsigned lineNumber = 0;
    while (std::getline(sheet, line)) {
        ++lineNumber;
        std::istringstream in(line);
        std::string command;
        if (!(in >> command)) continue;
        command = upper(command);
        const std::string where = "line " + std::to_string(lineNumber) + " of the CUE sheet";
        if (command == "REM" || command == "TITLE" || command == "PERFORMER" ||
            command == "SONGWRITER" || command == "CATALOG" || command == "ISRC" ||
            command == "FLAGS" || command == "CDTEXTFILE" || command == "POSTGAP") {
            if (command == "POSTGAP") return fail(where + ": POSTGAP is not supported");
            continue;  // nothing the sectors depend on
        }
        if (command == "FILE") {
            const std::string name = quotedOrWord(in);
            std::string type;
            in >> type;
            if (upper(type) != "BINARY")
                return fail(where + ": only BINARY files are supported (this is " + type + ")");
            SheetFile f;
            const std::filesystem::path p = folder / std::filesystem::path(std::u8string(name.begin(), name.end()));
            std::ifstream data(p, std::ios::binary);
            if (!data) return fail(where + ": " + name + " could not be opened");
            f.bytes.assign(std::istreambuf_iterator<char>(data), std::istreambuf_iterator<char>());
            files.push_back(std::move(f));
            continue;
        }
        if (command == "TRACK") {
            if (files.empty()) return fail(where + ": TRACK before any FILE");
            SheetTrack t;
            std::string mode;
            in >> t.number >> mode;
            mode = upper(mode);
            if (mode == "AUDIO") { t.audio = true; t.sectorBytes = kRawSectorBytes; }
            else if (mode == "MODE1/2048") t.sectorBytes = kUserDataBytes;
            else if (mode == "MODE1/2352") t.sectorBytes = kRawSectorBytes;
            else return fail(where + ": track mode " + mode + " is not supported");
            if (t.number < 1 || t.number > 99) return fail(where + ": a track number is 1 to 99");
            files.back().tracks.push_back(t);
            continue;
        }
        if (command == "INDEX" || command == "PREGAP") {
            if (files.empty() || files.back().tracks.empty())
                return fail(where + ": " + command + " before any TRACK");
            SheetTrack& t = files.back().tracks.back();
            unsigned index = 1;
            if (command == "INDEX") in >> index;
            std::string time;
            in >> time;
            uint32_t frames = 0;
            if (!parseMsf(time, frames)) return fail(where + ": " + time + " is not mm:ss:ff");
            if (command == "PREGAP") t.silentPregap = frames;
            else if (index == 0) t.index0 = frames;
            else if (index == 1) t.index1 = frames;
            // index 2 and up only mark places
            continue;
        }
        return fail(where + ": " + command + " is not supported");
    }

    CdDisc disc;
    uint32_t lba = 0;  // where the next file's first sector lands
    for (SheetFile& f : files) {
        if (f.tracks.empty()) continue;
        const unsigned size = f.tracks.front().sectorBytes;
        for (const SheetTrack& t : f.tracks)
            if (t.sectorBytes != size)
                return fail("one file holds tracks of different sector sizes, "
                            "which is not supported");
        if (f.bytes.size() % size)
            f.bytes.resize((f.bytes.size() / size + 1) * size, 0);
        const uint32_t fileSectors = uint32_t(f.bytes.size() / size);
        const size_t base = disc.bytes_.size();
        uint32_t shift = 0;  // silent pregaps so far in this file
        for (const SheetTrack& t : f.tracks) {
            if (!t.index1) return fail("track " + std::to_string(t.number) + " has no INDEX 01");
            shift += t.silentPregap;
            CdTrack d;
            d.number = uint8_t(t.number);
            d.audio = t.audio;
            d.sectorBytes = size;
            d.start = lba + *t.index1 + shift;
            d.stored = lba + (t.index0 ? *t.index0 : *t.index1) + shift;
            d.pregap = d.stored - t.silentPregap;
            d.offset = base + size_t(t.index0 ? *t.index0 : *t.index1) * size;
            if (!disc.tracks_.empty()) disc.tracks_.back().end = d.pregap;
            disc.tracks_.push_back(d);
        }
        disc.bytes_.insert(disc.bytes_.end(), f.bytes.begin(), f.bytes.end());
        lba += fileSectors + shift;
        disc.tracks_.back().end = lba;
    }
    if (disc.tracks_.empty()) return fail("the CUE sheet names no tracks");
    for (size_t i = 0; i < disc.tracks_.size(); ++i) {
        const CdTrack& t = disc.tracks_[i];
        if (t.number != disc.tracks_.front().number + i)
            return fail("the CUE sheet's tracks are not numbered in order");
        if (t.start < t.pregap || t.end <= t.start)
            return fail("track " + std::to_string(t.number) + " has no sectors");
    }
    if (disc.tracks_.front().pregap != 0)
        return fail("the first track does not start the disc");
    disc.leadOut_ = lba;
    return disc;
}

bool CdDisc::hasAudio() const {
    return std::any_of(tracks_.begin(), tracks_.end(), [](const CdTrack& t) { return t.audio; });
}

const CdTrack* CdDisc::trackAt(uint32_t lba) const {
    for (const CdTrack& t : tracks_)
        if (lba >= t.pregap && lba < t.end) return &t;
    return nullptr;
}

const CdTrack* CdDisc::track(unsigned number) const {
    for (const CdTrack& t : tracks_)
        if (t.number == number) return &t;
    return nullptr;
}

const uint8_t* CdDisc::stored(const CdTrack& t, uint32_t lba) const {
    if (lba < t.stored) return nullptr;
    const size_t at = t.offset + size_t(lba - t.stored) * t.sectorBytes;
    if (at + t.sectorBytes > bytes_.size()) return nullptr;
    return bytes_.data() + at;
}

const uint8_t* CdDisc::userData(uint32_t lba) const {
    const CdTrack* t = trackAt(lba);
    if (!t || t->audio) return nullptr;
    const uint8_t* s = stored(*t, lba);
    if (!s) return nullptr;
    return t->sectorBytes == kRawSectorBytes ? s + kRawDataOffset : s;
}

const uint8_t* CdDisc::audioSector(uint32_t lba) const {
    const CdTrack* t = trackAt(lba);
    if (!t || !t->audio) return nullptr;
    const uint8_t* s = stored(*t, lba);
    return s ? s : kSilence;
}

}  // namespace happymac
