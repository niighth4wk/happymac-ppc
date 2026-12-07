// rom_image.hpp - a macintosh rom image and its identity
// references: Guide to the Macintosh Family Hardware ch. 6

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace happymac {

// a known rom, identified by its stored checksum
struct RomIdentity {
    uint32_t checksum;
    const char* machine;
    const char* revision;
    // other models' profile ids this image also serves
    const char* also[8] = {};
};

// a loaded rom image
class RomImage {
public:
    // load from disk; nullopt if unreadable
    static std::optional<RomImage> load(const std::string& path);

    static RomImage fromBytes(std::vector<uint8_t> bytes) {
        return RomImage(std::move(bytes));
    }

    const std::vector<uint8_t>& bytes() const { return bytes_; }
    size_t size() const { return bytes_.size(); }

    // the checksum in the first long word
    uint32_t storedChecksum() const;

    // sum of big-endian words from offset 4, 32 bits
    uint32_t computedChecksum() const;

    bool checksumValid() const { return storedChecksum() == computedChecksum(); }

    // the reset pc; the initial ssp is the checksum itself
    uint32_t resetPc() const;
    uint32_t resetSsp() const { return storedChecksum(); }

    // identify by checksum, or nullptr
    const RomIdentity* identify() const;

private:
    explicit RomImage(std::vector<uint8_t> b) : bytes_(std::move(b)) {}
    std::vector<uint8_t> bytes_;
};

}  // namespace happymac
