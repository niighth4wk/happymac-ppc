// hmc.hpp - the hmc, the power macintosh 6100's memory controller
// references: Power Macintosh Computers Developer Note (1994) ch. 2; PDM ERS 2.0 appendix A.1 (HMC ERS)

#pragma once

#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"

namespace happymac {

// a 35-bit configuration register shifted one bit an access (as the rom drives it)
class Hmc : public Device {
public:
    static constexpr uint32_t kBase = 0x50F40000;
    static constexpr uint32_t kData = 0x0;
    static constexpr uint32_t kResetPosition = 0x8;
    static constexpr unsigned kBits = 35;  // the rom shifts 32 bits, then 3
    // vbase picks the video origin; set gives 0 (PDM ERS fig. 3, 3.4)
    static constexpr unsigned kVideoBaseBit = 33;
    static constexpr uint32_t kVideoOriginClear = 0x00100000;

    using NotBuilt = std::function<void(const std::string& what)>;
    explicit Hmc(NotBuilt notBuilt) : notBuilt_(std::move(notBuilt)) {}

    const std::string& name() const override { return name_; }

    void clearRegisters() {
        config_ = 0;
        position_ = 0;
    }

    // the configuration, bit n as the nth bit shifted in
    uint64_t configuration() const { return config_; }
    uint32_t videoOrigin() const { return ((config_ >> kVideoBaseBit) & 1u) ? 0u : kVideoOriginClear; }

    void access(BusCycle& c, Address a) override {
        if (c.kind == AccessKind::InterruptAck) return;
        const bool write = c.kind == AccessKind::Write;
        if (c.size == 1 && a == kResetPosition && write) {
            position_ = 0;
            c.completeWrite();
            return;
        }
        if (c.size == 1 && a == kData && position_ < kBits) {
            const uint64_t bit = uint64_t(1) << position_++;
            if (bit & kCacheSizeBits) {
                // CSIZ reads the cache slot's size pins and takes no write (A.1 7.0)
                if (write) c.completeWrite();
                else c.completeRead((kCacheSizePins & bit) ? 1 : 0);
            } else if (write) {
                config_ = (c.data & 1) ? (config_ | bit) : (config_ & ~bit);
                c.completeWrite();
                if ((c.data & 1) && bit == (uint64_t(1) << kVideoTestBit) && notBuilt_)
                    notBuilt_("HMC video test mode (VTST)");
                if ((c.data & 1) && bit == (uint64_t(1) << kL2EnableBit) && notBuilt_)
                    notBuilt_("HMC L2 cache enable (L2_EN), with no cache fitted");
            } else {
                // bits 1-7 of the byte are unsourced; the rom keeps only bit 0
                c.completeRead((config_ & bit) ? 1 : 0);
            }
            return;
        }
        char what[96];
        std::snprintf(what, sizeof what, "HMC register +$%X (%s of %u byte%s, bit %u)", unsigned(a),
                      write ? "write" : "read", c.size, c.size == 1 ? "" : "s", position_);
        if (notBuilt_) notBuilt_(what);
        if (write) c.completeWrite();
        else c.completeRead(0);
    }

    // --- the 601's transactions with the hmc, in bus clocks (PDM ERS A.1 2.2, 7.0) ---
    // ts is clock 1; with no l2 no tag lookup delays ras (A.1 3.5)

    // ras low, then the read delay: the first beat's acknowledge (A.1 7.0 RASD, RDAC)
    unsigned dramReadFirstClocks() const {
        return kTransferStartClocks + rasDurationClocks() + readDelayClocks() + initialClock();
    }
    // a later beat of a page-mode burst: cas low for RCASD's clocks
    unsigned dramReadBeatClocks() const { return kCasDurationClocks[field(kRcasdBit, 2)]; }
    // write buffer beats: first 3 clocks (2 with WINIT), then 2 (1 with WBRST)
    unsigned dramWriteFirstClocks() const { return (bit(kWinitBit) ? 2u : 3u) + initialClock(); }
    unsigned dramWriteBeatClocks() const { return bit(kWbrstBit) ? 1u : 2u; }
    // ras precharge before ras falls again on the same bank
    unsigned rasPrechargeClocks() const { return kRasPrechargeClocks[field(kRaspBit, 2)]; }
    // a rom beat, transfer start and acknowledge included; NBLROM halves the later ones
    unsigned romFirstClocks() const { return kRomClocks[field(kRomdBit, 2)] + initialClock(); }
    unsigned romBeatClocks() const {
        const unsigned first = kRomClocks[field(kRomdBit, 2)];
        return bit(kNblromBit) ? first / 2 : first;
    }
    // cas-before-ras refresh every 52 x (RFSH + 1) bus clocks (A.1 3.3)
    unsigned refreshPeriodClocks() const { return kRefreshPrescaleClocks * (field(kRfshBit, 6) + 1); }
    unsigned refreshClocks() const { return rasDurationClocks(); }
    // address-only: aack on the third clock after transfer start (A.1 2.2.2)
    static constexpr unsigned kAddressOnlyClocks = 4;
    // the motherboard bank: 8 MB with MB_RAM clear, the rom's polarity (A.1 3.2)
    uint32_t motherboardBankBytes() const { return bit(kMbRamBit) ? 4u << 20 : 8u << 20; }

    // --- dram decode, $0000_0000-$3FFF_FFFF (A.1 3.2, PDM ERS figure 5) ---
    static constexpr uint32_t kDramDecodeBytes = 0x40000000;
    // simm banks a and b alternate at SIZE's boundary
    unsigned simmBankFor(uint32_t a) const { return (a >> kBankBoundaryBit[field(kSizeBit, 2)]) & 1u; }

private:
    static constexpr unsigned kTransferStartClocks = 1;
    static constexpr unsigned kRaspBit = 6, kRcasdBit = 4, kWinitBit = 3, kWbrstBit = 2;
    static constexpr unsigned kRasdBit = 8, kRdacBit = 12, kRfshBit = 16, kRomdBit = 22;
    static constexpr unsigned kRefreshPrescaleClocks = 52;
    static constexpr uint64_t kCacheSizeBits = 0x3;
    static constexpr unsigned kL2EnableBit = 27, kVideoTestBit = 32;
    // the l2 cache simm's size pins: 0, no cache fitted (none is built)
    static constexpr uint64_t kCacheSizePins = 0;
    static constexpr unsigned kNblromBit = 24, kSizeBit = 29, kMbRamBit = 31, kL2InitBit = 34;
    static constexpr unsigned kBankBoundaryBit[4] = {27, 21, 23, 25};
    static constexpr unsigned kCasDurationClocks[4] = {4, 3, 2, 1};
    static constexpr unsigned kRasPrechargeClocks[4] = {5, 4, 3, 2};
    static constexpr unsigned kReadDelayClocks[4] = {3, 2, 1, 0};
    static constexpr unsigned kRasDurationClocks[4] = {6, 5, 4, 3};
    static constexpr unsigned kRomClocks[4] = {12, 10, 8, 6};
    bool bit(unsigned n) const { return (config_ >> n) & 1u; }
    unsigned field(unsigned low, unsigned width) const { return unsigned(config_ >> low) & ((1u << width) - 1u); }
    unsigned rasDurationClocks() const { return kRasDurationClocks[field(kRasdBit, 2)]; }
    unsigned readDelayClocks() const { return kReadDelayClocks[field(kRdacBit, 2)]; }
    // L2_INIT clear adds a clock to a dram or rom transaction's first beat (A.1 7.0)
    unsigned initialClock() const { return bit(kL2InitBit) ? 0u : 1u; }

    NotBuilt notBuilt_;
    std::string name_ = "HMC";
    uint64_t config_ = 0;
    unsigned position_ = 0;
};

}  // namespace happymac
