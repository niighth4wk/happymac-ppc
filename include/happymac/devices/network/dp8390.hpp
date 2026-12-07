// dp8390.hpp - the dp8390d nic of the ethertalk nb card
// references: National Semiconductor DP8390D/NS32490D data sheet (LAN Databook 1992), sections 7-12

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "happymac/devices/network/ethernet_cable.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the dp8390 nic; local dma into the card's buffer memory
// no collisions, fifo timing, remote dma data or crc errors
class Dp8390 : public EthernetPort {
public:
    explicit Dp8390(std::string name) : name_(std::move(name)) {}
    const std::string& name() const { return name_; }

    // command register bits (10.3)
    enum Command : uint8_t {
        kCrStp = 1u << 0, kCrSta = 1u << 1, kCrTxp = 1u << 2,
        kCrRd0 = 1u << 3, kCrRd1 = 1u << 4, kCrRd2 = 1u << 5,
        kCrPsShift = 6,
    };
    // ISR: "PRX PTX RXE TXE OVW CNT RDC RST"
    enum Interrupt : uint8_t {
        kIsrPrx = 1u << 0, kIsrPtx = 1u << 1, kIsrRxe = 1u << 2, kIsrTxe = 1u << 3,
        kIsrOvw = 1u << 4, kIsrCnt = 1u << 5, kIsrRdc = 1u << 6, kIsrRst = 1u << 7,
    };
    // DCR: "WTS BOS LAS LS ARM FT0 FT1"
    enum DataConfiguration : uint8_t {
        kDcrWts = 1u << 0, kDcrBos = 1u << 1, kDcrLas = 1u << 2, kDcrLs = 1u << 3,
        kDcrArm = 1u << 4,
    };
    // TCR: "CRC LB0 LB1 ATD OFST"
    static constexpr uint8_t kTcrCrc = 1u << 0;
    static constexpr unsigned kTcrLbShift = 1;
    // RCR: "SEP AR AB AM PRO MON"
    enum ReceiveConfiguration : uint8_t {
        kRcrSep = 1u << 0, kRcrAr = 1u << 1, kRcrAb = 1u << 2, kRcrAm = 1u << 3,
        kRcrPro = 1u << 4, kRcrMon = 1u << 5,
    };
    // RSR: "PRX CRC FAE FO MPA PHY DIS DFR"
    enum ReceiveStatus : uint8_t {
        kRsrPrx = 1u << 0, kRsrCrc = 1u << 1, kRsrMpa = 1u << 4, kRsrPhy = 1u << 5,
        kRsrDis = 1u << 6,
    };
    // TSR: "PTX - COL ABT CRS FU CDH OWC"
    static constexpr uint8_t kTsrPtx = 1u << 0;

    // the card's buffer memory, a byte at a time
    using MemoryRead = std::function<uint8_t(uint16_t address)>;
    using MemoryWrite = std::function<void(uint16_t address, uint8_t value)>;
    void attachMemory(MemoryRead read, MemoryWrite write) {
        readMemory_ = std::move(read);
        writeMemory_ = std::move(write);
    }
    void attachClock(Scheduler& scheduler, const MasterClock& clock) {
        scheduler_ = &scheduler;
        clock_ = &clock;
    }
    // INT, true while asserted; cleared by writing ISR
    void onInterrupt(std::function<void(bool)> observer) {
        interruptObserver_ = std::move(observer);
        updateInterrupt();
    }
    // the cable beyond the transceiver (null: none)
    void attachCable(EthernetCable* cable) override;

    // the reset pin (section 11)
    void reset();
    uint8_t read(unsigned ra);
    void write(unsigned ra, uint8_t value);

    // --- instruments -----------------------------------------------------------
    unsigned long long framesSent() const override { return framesSent_; }
    unsigned long long framesReceived() const override { return framesReceived_; }
    std::string summary() const override;
    uint8_t command() const { return cr_; }
    uint8_t interruptStatus() const { return isr_; }
    uint8_t currentPage() const { return curr_; }
    uint8_t boundary() const { return bnry_; }

    // a frame arriving now; tests and the cable
    void receive(const std::vector<uint8_t>& frame);

private:
    unsigned page() const { return (cr_ >> kCrPsShift) & 3u; }
    bool started() const { return (cr_ & (kCrSta | kCrStp)) == kCrSta; }
    unsigned loopbackMode() const { return (tcr_ >> kTcrLbShift) & 3u; }
    // WTS and BOS swap each word's bytes
    uint16_t swizzle(uint16_t address) const {
        return (dcr_ & kDcrWts) && (dcr_ & kDcrBos) ? uint16_t(address ^ 1u) : address;
    }
    uint8_t localRead(uint16_t a) const { return readMemory_ ? readMemory_(a) : 0xFF; }
    void localWrite(uint16_t a, uint8_t v) { if (writeMemory_) writeMemory_(a, v); }

    void commandWritten(uint8_t value);
    void startTransmit();
    void transmissionEnded(uint64_t generation);
    bool accepts(const std::vector<uint8_t>& frame, bool& multicast) const;
    void missed();
    void count(uint8_t& counter);
    void listen(uint64_t generation);
    void scheduleListen(double seconds);
    void raise(uint8_t bits);
    void updateInterrupt();

    std::string name_;
    // page 0 and the registers every page shares
    uint8_t cr_ = 0, isr_ = 0, imr_ = 0, dcr_ = 0, tcr_ = 0, rcr_ = 0;
    uint8_t pstart_ = 0, pstop_ = 0, bnry_ = 0, tpsr_ = 0, tsr_ = 0, ncr_ = 0, rsr_ = 0;
    uint16_t tbcr_ = 0, rsar_ = 0, rbcr_ = 0, crda_ = 0, clda_ = 0;
    uint8_t cntr0_ = 0, cntr1_ = 0, cntr2_ = 0;
    // page 1
    std::array<uint8_t, 6> par_{};
    std::array<uint8_t, 8> mar_{};
    uint8_t curr_ = 0;
    // the fifo after a loopback (section 12)
    std::array<uint8_t, 8> fifo_{};
    unsigned fifoRead_ = 0;

    MemoryRead readMemory_;
    MemoryWrite writeMemory_;
    Scheduler* scheduler_ = nullptr;
    const MasterClock* clock_ = nullptr;
    std::function<void(bool)> interruptObserver_;
    EthernetCable* cable_ = nullptr;
    uint64_t listenGeneration_ = 0;
    std::vector<uint8_t> arriving_;
    bool transmitting_ = false;
    bool stopPending_ = false;  // STP while a frame was going out
    uint64_t transmitGeneration_ = 0;
    std::vector<uint8_t> frame_;
    unsigned long long framesSent_ = 0;
    unsigned long long framesReceived_ = 0;
};

}  // namespace happymac
