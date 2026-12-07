// ethertalk_nb_card.hpp - apple's ethertalk nb card (3com 670-0210)
// references: the card's declaration ROM; Apple 'enet' 8, EtherTalk NB Driver v6.0.5

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "happymac/devices/network/dp8390.hpp"
#include "happymac/devices/expansion/nubus_card.hpp"
#include "happymac/machines/machine.hpp"

namespace happymac {

// a dp8390d, 16 KB buffer and a declaration rom
// map derived from apple's driver:
// buffer at minorBase $D0000; even bytes
// registers at +$10000, r at ($F - r) * 4, lane 0
// INT on /NMRQ; station address the bottom six rom bytes
class EtherTalkNbCard : public NuBusCard {
public:
    // board id
    static constexpr uint16_t kBoardId = 8;
    // minorBase from sResource $80
    static constexpr uint32_t kMinorBase = 0xD0000;
    // 16 KB of buffer
    static constexpr uint32_t kBufferBytes = 0x4000;
    // dp8390 registers, four bytes apart
    static constexpr uint32_t kRegisters = kMinorBase + 0x10000;
    static constexpr uint32_t kRegisterStride = 4;
    // station address bytes, from the bottom
    static constexpr size_t kAddressBytes = 6;

    EtherTalkNbCard(std::string name, unsigned slot, std::vector<uint8_t> declarationRom)
        : NuBusCard(std::move(name), slot, std::move(declarationRom)), nic_(this->name() + " DP8390") {
        nic_.attachMemory([this](uint16_t a) { return buffer_[a % kBufferBytes]; },
                          [this](uint16_t a, uint8_t v) { buffer_[a % kBufferBytes] = v; });
    }

    // another unit: its address into the rom, if uncovered
    bool setStationAddress(const std::array<uint8_t, 6>& station) {
        if (!declarationRomIsValid() || declarationRomLength() + kAddressBytes > romBytes()) return false;
        for (size_t i = 0; i < kAddressBytes; ++i) romByteFromBottom(i) = station[i];
        return true;
    }
    // the rom's address
    std::array<uint8_t, 6> stationAddress() {
        std::array<uint8_t, 6> a{};
        for (size_t i = 0; i < kAddressBytes && i < romBytes(); ++i) a[i] = romByteFromBottom(i);
        return a;
    }

    void attachClock(Machine& machine) { nic_.attachClock(machine.scheduler(), machine.clock()); }
    // /NMRQ, active low; INT inverted
    void attachInterrupt(Signal& line) {
        Signal* l = &line;
        const int driver = line.addDriver();
        nic_.onInterrupt([l, driver](bool asserted) { l->drive(driver, !asserted); });
    }
    using Device::reset;  // the base reset(bool) stays visible
    // nubus /RESET to the chip
    void reset() { nic_.reset(); }
    Dp8390& nic() { return nic_; }

    void access(BusCycle& c, Address slotOffset) override {
        const uint32_t within = slotOffset & 0x000FFFFFu;
        if (within >= kMinorBase && within < kMinorBase + kBufferBytes) {
            const uint32_t at = within - kMinorBase;
            if (c.kind == AccessKind::Read) {
                BusData v = 0;
                for (unsigned i = 0; i < c.size; ++i) v = (v << 8) | buffer_[(at + i) % kBufferBytes];
                c.completeRead(v);
            } else {
                for (unsigned i = 0; i < c.size; ++i)
                    buffer_[(at + i) % kBufferBytes] = uint8_t(c.data >> ((c.size - 1 - i) * 8));
                c.completeWrite();
            }
            return;
        }
        if (within >= kRegisters && within < kRegisters + 16 * kRegisterStride) {
            // lane 0 only; other lanes undriven
            BusData v = 0;
            for (unsigned i = 0; i < c.size; ++i) {
                const uint32_t a = within + i;
                const bool lane0 = (a % kRegisterStride) == 0;
                const unsigned ra = 0xFu - ((a - kRegisters) / kRegisterStride);
                if (c.kind == AccessKind::Read)
                    v = (v << 8) | (lane0 ? nic_.read(ra) : kUndrivenLane);
                else if (lane0)
                    nic_.write(ra, uint8_t(c.data >> ((c.size - 1 - i) * 8)));
            }
            if (c.kind == AccessKind::Read) c.completeRead(v);
            else c.completeWrite();
            return;
        }
        NuBusCard::access(c, slotOffset);
    }

private:
    // undefined on hardware
    static constexpr uint8_t kUndrivenLane = 0xFF;
    Dp8390 nic_;
    std::array<uint8_t, kBufferBytes> buffer_{};
};

}  // namespace happymac
