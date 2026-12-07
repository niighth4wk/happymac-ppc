// nubus_card.hpp - a nubus card, as far as its declaration rom
// references: Designing Cards and Drivers for the Macintosh II and SE (1987) ch. 8; GMFH ch. 3

#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// a nubus card's declaration rom on the bus
// format block grows down from the top of the slot
// ByteLanes: low nibble lanes, high its complement
// directory offset: 24 bits, sign-extended from bit 23
// dumps come in four conventions; the crc picks one
// the card's own registers are not modelled here
class NuBusCard : public Device {
public:
    // `slot` $9-$E; any dump convention
    NuBusCard(std::string name, unsigned slot, std::vector<uint8_t> declarationRom)
        : name_(std::move(name)), slot_(slot) {
        adopt(std::move(declarationRom));
    }

    const std::string& name() const override { return name_; }
    unsigned slot() const { return slot_; }

    // 16 MB at $Fs000000
    Address slotBase() const {
        return 0xF0000000u | (static_cast<Address>(slot_) << 24);
    }

    bool declarationRomIsValid() const { return valid_; }
    // the crc matched: the dump read right
    bool checksumMatches() const { return crcMatches_; }
    uint8_t byteLanes() const { return byteLanes_; }
    uint32_t declarationRomLength() const { return length_; }
    uint32_t storedCrc() const { return crc_; }
    int32_t directoryOffset() const { return directoryOffset_; }
    unsigned lane() const { return lane_; }
    unsigned long long romReads() const { return romReads_; }
    // unanswered accesses: the card's registers
    unsigned long long unanswered() const { return unanswered_; }

    // the dump's convention, for reports
    const char* dumpConvention() const { return convention_; }

    // the rom step an offset addresses, or rom_.size()
    // the rom repeats at every megabyte's top
    // several lanes: bytes take the lanes in turn
    size_t stepAt(Address slotOffset) const {
        if (lanes_ == 0) return rom_.size();
        const uint32_t within = slotOffset & 0x000FFFFFu;
        const unsigned lane = within & 3u;
        const unsigned driven = byteLanes_ & 0x0Fu;
        if (!(driven & (1u << lane))) return rom_.size();
        const uint32_t wordsDown = (0x000FFFFCu - (within & ~3u)) / 4u;
        unsigned above = 0;      // lanes this card drives above this one
        for (unsigned l = lane + 1; l < 4; ++l)
            if (driven & (1u << l)) ++above;
        const size_t step = size_t(wordsDown) * lanes_ + above;
        return step < rom_.size() ? step : rom_.size();
    }

    // in the rom's band, on any lane
    bool withinRomBand(Address slotOffset) const {
        if (length_ == 0 || lanes_ == 0) return false;
        const uint32_t within = slotOffset & 0x000FFFFFu;
        const uint32_t span = uint32_t((length_ + lanes_ - 1) / lanes_) * 4u;
        return within >= (0x00100000u - span);
    }

    // the board id from the board sResource, or 0
    uint16_t boardId() const {
        if (!valid_) return 0;
        const size_t size = rom_.size();
        // positions count up from the lowest byte
        auto byte = [&](long position) -> unsigned {
            return position >= 0 && size_t(position) < size ? rom_[size - 1 - size_t(position)] : 0xFFu;
        };
        auto target = [&](long at) {
            long v = long((byte(at + 1) << 16) | (byte(at + 2) << 8) | byte(at + 3));
            if (v & 0x800000L) v -= 0x1000000L;
            return at + v;
        };
        auto find = [&](long list, unsigned id) -> long {
            for (long at = list; byte(at) != 0xFFu; at += 4)
                if (byte(at) == id) return at;
            return -1;
        };
        const long directory = long(size) - 20 + directoryOffset_;
        for (long at = directory; byte(at) != 0xFFu; at += 4) {
            const long list = target(at);
            const long type = find(list, 0x01);          // sRsrcType
            if (type < 0) continue;
            const long t = target(type);
            if (((byte(t) << 8) | byte(t + 1)) != 0x0001u) continue;   // catBoard
            const long id = find(list, 0x20);            // boardId
            return id < 0 ? 0 : uint16_t((byte(id + 2) << 8) | byte(id + 3));
        }
        return 0;
    }

    void access(BusCycle& c, Address slotOffset) override {
        // acknowledge every lane of a decoded address
        // the slot scan probes all four lanes
        if (withinRomBand(slotOffset)) {
            const size_t step = stepAt(slotOffset);
            if (c.kind == AccessKind::Read) {
                ++romReads_;
                c.data = step < rom_.size() ? rom_[step] : kUndrivenLane;
            }
            c.termination = Termination::Dtack;
            return;
        }

        const size_t step = stepAt(slotOffset);
        if (step >= rom_.size()) {
            // an undecoded address faults, not stalls
            ++unanswered_;
            c.termination = Termination::Berr;
            return;
        }
        if (c.kind == AccessKind::Read) {
            ++romReads_;
            c.data = rom_[step];
            c.termination = Termination::Dtack;
        }
        // writes acknowledged and dropped
        else if (c.kind == AccessKind::Write) {
            c.termination = Termination::Dtack;
        }
    }

protected:
    // rom byte from the bottom (a unit's address)
    uint8_t& romByteFromBottom(size_t position) { return rom_[rom_.size() - 1 - position]; }
    size_t romBytes() const { return rom_.size(); }

private:
    // canonical: index 0 is the top byte, upright
    void adopt(std::vector<uint8_t> file) {
        if (file.size() < 20) { rom_ = std::move(file); return; }

        struct Candidate { bool reversed; bool inverted; const char* name; };
        static const Candidate kCandidates[] = {
            {true,  false, "low address first, upright"},
            {false, true,  "top first, inverted"},
            {false, false, "top first, upright"},
            {true,  true,  "low address first, inverted"},
        };

        for (const Candidate& how : kCandidates) {
            std::vector<uint8_t> trial(file.size());
            for (size_t i = 0; i < file.size(); ++i) {
                const uint8_t byte =
                    how.reversed ? file[file.size() - 1 - i] : file[i];
                trial[i] = how.inverted ? uint8_t(byte ^ 0xFFu) : byte;
            }
            rom_ = std::move(trial);
            readFormatBlock();
            if (valid_) {
                convention_ = how.name;
                crcMatches_ = computeCrc() == crc_;
                if (crcMatches_) return;      // proved, not merely plausible
            }
        }

        // nothing validated: keep the file, invalid
        rom_ = std::move(file);
        readFormatBlock();
    }

    // ch. 8's crc: rotate left, add; crc field as 0
    uint32_t computeCrc() const {
        if (length_ == 0 || length_ > rom_.size()) return 0;
        uint32_t sum = 0;
        for (size_t step = length_; step-- > 0;) {
            sum = (sum << 1) | (sum >> 31);
            if (step >= 8 && step <= 11) continue;      // the CRC field
            sum += rom_[step];
        }
        return sum;
    }

    void readFormatBlock() {
        valid_ = false;
        crcMatches_ = false;
        if (rom_.size() < 20) return;

        // msb at the lowest address: the highest step
        auto field = [&](size_t step, size_t size) {
            uint32_t v = 0;
            for (size_t k = size; k-- > 0;) v = (v << 8) | rom_[step + k];
            return v;
        };

        byteLanes_ = rom_[0];
        const uint32_t testPattern = field(2, 4);
        crc_ = field(8, 4);
        length_ = field(12, 4);

        // 24 bits, sign-extended
        const uint32_t raw = field(16, 4) & 0x00FFFFFFu;
        directoryOffset_ = int32_t(raw << 8) >> 8;

        const unsigned low = byteLanes_ & 0x0Fu;
        const unsigned high = (byteLanes_ >> 4) & 0x0Fu;
        const bool lanesValid = ((~low) & 0x0Fu) == high && low != 0;

        lanes_ = 0;
        for (unsigned bit = 0; bit < 4; ++bit)
            if (low & (1u << bit)) { ++lanes_; lane_ = bit; }

        valid_ = (testPattern == 0x5A932BC7u) && lanesValid && rom_[1] == 0;
    }

    std::string name_;
    unsigned slot_;
    std::vector<uint8_t> rom_;     ///< canonical: index 0 is the top byte
    uint32_t length_ = 0;
    uint32_t crc_ = 0;
    int32_t directoryOffset_ = 0;
    uint8_t byteLanes_ = 0;
    unsigned lanes_ = 0;      ///< how many lanes the card drives
    unsigned lane_ = 0;       ///< which one, when it drives exactly one
    bool valid_ = false;
    bool crcMatches_ = false;
    const char* convention_ = "unrecognised";
    // undriven lane: $FF, which the test rejects
    static constexpr uint8_t kUndrivenLane = 0xFF;
    unsigned long long romReads_ = 0;
    unsigned long long unanswered_ = 0;
};

}  // namespace happymac
