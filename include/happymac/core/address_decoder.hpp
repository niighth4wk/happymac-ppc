// address_decoder.hpp - per-machine, per-address-line bus decoding
// references: Guide to the Macintosh Family Hardware ch. 3, 6; Macintosh LC Developer Note

#pragma once

#include <cstdint>
#include <string>
#include <functional>
#include <vector>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/core/memory.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// the address map mode; each machine's own chip leaves it
enum class MapMode : uint8_t {
    Overlay = 1 << 0,
    Normal  = 1 << 1,
    Any     = Overlay | Normal,
};

inline uint8_t operator&(MapMode a, MapMode b) {
    return static_cast<uint8_t>(a) & static_cast<uint8_t>(b);
}

// which lines a device decodes, and which it receives
// partial decoding is the aliasing (GMFH ch. 3)
struct DecodeRule {
    std::string name;
    Address significant = 0;   ///< lines the decoder examines to select this device
    Address match = 0;         ///< required values on those lines
    Address select = 0;        ///< lines passed through to the device
    MapMode modes = MapMode::Any;
    Device* device = nullptr;

    // the glue's termination for this region (GMFH ch. 3)
    // applied only to a cycle the device completed
    Termination termination = Termination::Dtack;

    bool matches(Address a, MapMode mode) const {
        return (modes & mode) && ((a & significant) == (match & significant));
    }

    // where the window starts inside its device
    Address deviceOffset = 0;

    Address deviceAddress(Address a) const { return (a & select) + deviceOffset; }

    // the device's data bus width in bytes; 0 = any
    // narrower: pieces, most significant first (GMFH, MC68020)
    unsigned portBytes = 0;

    // an i/o chip; read by the experimental faster processor
    bool io = false;

    // an autovector responder: never a data cycle's device
    bool acknowledgeOnly = false;
};

// how unmatched addresses end is the machine's (GMFH ch. 3)
class AddressDecoder {
public:
    // what this machine does with an unclaimed address
    enum class Unmapped {
        // always acknowledge, undriven: classic macintosh
        AcknowledgeUndriven,
        // leave pending; the bus watchdog faults it
        Stall,
        // fault at once
        BusError,
    };

    explicit AddressDecoder(Unmapped unmapped) : unmapped_(unmapped) {}

    void addRule(DecodeRule rule) {
        rule.io = rule.device && rule.device->isIo();
        rule.acknowledgeOnly = rule.device && rule.device->acknowledgeOnly();
        rules_.push_back(std::move(rule));
        bucketStart_.clear();  // the index is stale; rebuilt lazily
        touch();
    }

    // a rule changed in place: a glue register moving a boundary
    void replaceRule(size_t index, DecodeRule rule) {
        rule.io = rule.device && rule.device->isIo();
        rule.acknowledgeOnly = rule.device && rule.device->acknowledgeOnly();
        rules_.at(index) = std::move(rule);
        bucketStart_.clear();
        touch();
    }

    MapMode mode() const { return mode_; }
    void setMode(MapMode m) {
        mode_ = m;
        touch();
    }

    // counts every change to how an address decodes, and to what watches the bus;
    // a processor keeping a page of memory checks it has not moved
    const uint32_t& generation() const { return generation_; }
    void touch() { ++generation_; }
    bool overlayExitArmed() const { return overlayExitArmed_; }

    // whether the last cycle went to an i/o device
    bool lastAccessIo() const { return lastAccessIo_; }

    // leave the overlay on the first access to a window (GMFH ch. 3)
    // the switching access is decoded in the new map
    void leaveOverlayOnAccessWithin(Address low, Address high) {
        overlayExitLow_ = low;
        overlayExitHigh_ = high;
        overlayExitArmed_ = true;
        touch();
    }

    // a 24-bit map translated into the 32-bit one (V8)
    // the translation must leave its own results unchanged
    void setAddressTranslation(std::function<Address(Address)> translate) {
        translate_ = std::move(translate);
        touch();
    }

    // the address as the rules see it; instruments use this
    Address decodedAddress(Address a) const { return translate_ ? translate_(a) : a; }

    // present a cycle to whichever device claims it
    void present(BusCycle& cycle) {
        // interrupt acknowledge is cpu space, not translated
        if (translate_ && cycle.kind != AccessKind::InterruptAck) {
            const Address original = cycle.address;
            cycle.address = translate_(original);
            presentDecoded(cycle);
            cycle.address = original;
            return;
        }
        presentDecoded(cycle);
    }

    // a cycle whose first matching rule is plain ram or rom, answered here as that
    // device's own access would; false, with nothing changed, for anything else
    bool presentDirect(BusCycle& cycle) {
        if (translate_ || overlayExitArmed_ || cycle.kind == AccessKind::InterruptAck) return false;
        if (bucketStart_.empty()) buildIndex();
        const Address bucket = cycle.address >> 16;
        const uint32_t end = bucketStart_[bucket + 1u];
        for (uint32_t k = bucketStart_[bucket]; k < end; ++k) {
            const DecodeRule& r = rules_[bucketRules_[k]];
            if (!r.matches(cycle.address, mode_) || r.acknowledgeOnly) continue;
            if (!r.device || (r.portBytes != 0 && cycle.size > r.portBytes)) return false;
            const Device::Storage storage = r.device->storage();
            if (storage == Device::Storage::None) return false;
            const Address a = r.deviceAddress(cycle.address);
            if (storage == Device::Storage::ReadWrite) {
                auto& ram = static_cast<Ram&>(*r.device);
                if (a + cycle.size > ram.size()) return false;  // pending there: the next rule's
                if (cycle.kind == AccessKind::Write) {
                    writeBigEndian(ram.data() + a, cycle.size, cycle.data);
                    cycle.completeWrite();
                } else {
                    cycle.completeRead(readBigEndian(ram.data() + a, cycle.size));
                }
            } else {
                const auto& rom = static_cast<const Rom&>(*r.device);
                if (a + cycle.size > rom.size()) return false;
                if (cycle.kind == AccessKind::Write) cycle.completeWrite();
                else cycle.completeRead(readBigEndian(rom.data() + a, cycle.size));
            }
            lastAccessIo_ = r.io;
            cycle.termination = r.termination;  // completed with /dtack, so the glue's
            return true;
        }
        return false;
    }

private:
    void presentDecoded(BusCycle& cycle) {
        if (overlayExitArmed_ && mode_ == MapMode::Overlay &&
            cycle.address >= overlayExitLow_ && cycle.address <= overlayExitHigh_) {
            mode_ = MapMode::Normal;
            touch();
        }

        if (bucketStart_.empty()) buildIndex();
        lastAccessIo_ = false;
        const Address bucket = cycle.address >> 16;
        const uint32_t end = bucketStart_[bucket + 1u];
        for (uint32_t k = bucketStart_[bucket]; k < end; ++k) {
            const DecodeRule& r = rules_[bucketRules_[k]];
            if (!r.matches(cycle.address, mode_)) continue;
            if (r.acknowledgeOnly && cycle.kind != AccessKind::InterruptAck) continue;
            lastAccessIo_ = r.io;
            if (r.device != nullptr && r.portBytes != 0 &&
                cycle.size > r.portBytes) {
                presentNarrow(cycle, r);
            } else if (r.device) {
                r.device->access(cycle, r.deviceAddress(cycle.address));
            }
            if (cycle.finished()) {
                if (cycle.termination == Termination::Dtack)
                    cycle.termination = r.termination;
                return;
            }
            // a pending device has stalled the bus; stop here
            if (r.device) return;
        }
        if (cycle.finished()) return;
        if (claimedBySome(cycle.address)) return;  // a device stalled deliberately

        switch (unmapped_) {
            case Unmapped::AcknowledgeUndriven:
                // the pals always answer (GMFH ch. 3); data undriven
                cycle.termination = Termination::Dtack;
                break;
            case Unmapped::Stall:
                break;  // the watchdog resolves it
            case Unmapped::BusError:
                cycle.termination = Termination::Berr;
                break;
        }
    }

public:
    const std::vector<DecodeRule>& rules() const { return rules_; }

private:
    std::function<Address(Address)> translate_;
    // an access to a narrower device, as byte cycles
    // a piece may stall; progress is kept to resume
    struct NarrowAccess {
        bool active = false;
        Address address = 0;
        unsigned size = 0;
        AccessKind kind = AccessKind::Read;
        unsigned done = 0;
        BusData data = 0;
        bool undriven = true;
    };
    NarrowAccess narrow_;

    void presentNarrow(BusCycle& cycle, const DecodeRule& r) {
        if (!narrow_.active || narrow_.address != cycle.address ||
            narrow_.size != cycle.size || narrow_.kind != cycle.kind) {
            narrow_ = NarrowAccess{true, cycle.address, cycle.size, cycle.kind,
                                   0, cycle.kind == AccessKind::Write ? cycle.data
                                                                      : BusData(0),
                                   true};
        }
        while (narrow_.done < narrow_.size) {
            const unsigned shift = 8u * (narrow_.size - 1u - narrow_.done);
            BusCycle piece;
            piece.address = cycle.address + narrow_.done;
            piece.size = 1;
            piece.kind = cycle.kind;
            if (cycle.kind == AccessKind::Write)
                piece.data = (narrow_.data >> shift) & 0xFFu;
            r.device->access(piece, r.deviceAddress(piece.address));
            if (!piece.finished()) return;  // still stalled; resume later
            if (piece.termination == Termination::Berr) {
                narrow_.active = false;
                cycle.termination = Termination::Berr;
                return;
            }
            if (cycle.kind == AccessKind::Read) {
                narrow_.data |= BusData(piece.data & 0xFFu) << shift;
                if (!piece.undriven) narrow_.undriven = false;
            }
            ++narrow_.done;
        }
        narrow_.active = false;
        if (cycle.kind == AccessKind::Write) cycle.completeWrite();
        else {
            cycle.completeRead(narrow_.data);
            cycle.undriven = narrow_.undriven;
        }
    }

    bool claimedBySome(Address a) const {
        const Address bucket = a >> 16;
        for (uint32_t k = bucketStart_[bucket]; k < bucketStart_[bucket + 1u]; ++k)
            if (!rules_[bucketRules_[k]].acknowledgeOnly &&
                rules_[bucketRules_[k]].matches(a, mode_)) return true;
        return false;
    }

    // rules bucketed by the address's top 16 bits, in rule order
    // a speed index only; every candidate is still matched
    static constexpr uint32_t kBuckets = 0x10000;
    void buildIndex() const {
        bucketStart_.assign(kBuckets + 1u, 0u);
        bucketRules_.clear();
        for (uint32_t bucket = 0; bucket < kBuckets; ++bucket) {
            bucketStart_[bucket] = static_cast<uint32_t>(bucketRules_.size());
            const Address address = static_cast<Address>(bucket) << 16;
            for (size_t i = 0; i < rules_.size(); ++i) {
                const Address high = rules_[i].significant & 0xFFFF0000u;
                if ((address & high) == (rules_[i].match & high))
                    bucketRules_.push_back(static_cast<uint8_t>(i));
            }
        }
        bucketStart_[kBuckets] = static_cast<uint32_t>(bucketRules_.size());
    }

    std::vector<DecodeRule> rules_;
    MapMode mode_ = MapMode::Normal;
    uint32_t generation_ = 0;
    Unmapped unmapped_;
    // rule indices by the top 16 bits; a cache of rules_
    mutable std::vector<uint32_t> bucketStart_;
    mutable std::vector<uint8_t> bucketRules_;
    // whether the last cycle went to an i/o device
    bool lastAccessIo_ = false;
    bool overlayExitArmed_ = false;
    Address overlayExitLow_ = 0;
    Address overlayExitHigh_ = 0;
};

}  // namespace happymac
