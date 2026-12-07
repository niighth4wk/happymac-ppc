// sonic.hpp - sonic, the dp83932 ethernet controller
// references: National Semiconductor DP83932B data sheet (LAN Databook 1992); Quadra 700 schematic 050-8020 sheet 31

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "happymac/core/device.hpp"
#include "happymac/devices/network/ethernet_cable.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// sonic as the quadra 700 wires it: bmode high, aaui port
// a bus master; no collisions, fifo timing or retry
class Sonic : public Device, public EthernetPort {
public:
    bool isIo() const override { return true; }  // Device::isIo
    explicit Sonic(std::string name) : name_(std::move(name)) {}
    const std::string& name() const override { return name_; }
    static constexpr unsigned kBlockBytes = 0x100;   ///< 64 registers x 4 bytes

    // table 4-1, by RA5-RA0
    enum Reg : unsigned {
        kCr = 0x00, kDcr = 0x01, kRcr = 0x02, kTcr = 0x03, kImr = 0x04, kIsr = 0x05,
        kUtda = 0x06, kCtda = 0x07, kTps = 0x08, kTfc = 0x09, kTsa0 = 0x0A, kTsa1 = 0x0B,
        kTfs = 0x0C, kUrda = 0x0D, kCrda = 0x0E, kCrba0 = 0x0F, kCrba1 = 0x10,
        kRbwc0 = 0x11, kRbwc1 = 0x12, kEobc = 0x13, kUrra = 0x14, kRsa = 0x15, kRea = 0x16,
        kRrp = 0x17, kRwp = 0x18, kTrba0 = 0x19, kTrba1 = 0x1A, kTbwc0 = 0x1B, kTbwc1 = 0x1C,
        kLlfa = 0x1F, kTtda = 0x20, kCep = 0x21, kCap2 = 0x22, kCap1 = 0x23, kCap0 = 0x24,
        kCe = 0x25, kCdp = 0x26, kCdc = 0x27, kSr = 0x28, kWt0 = 0x29, kWt1 = 0x2A,
        kRsc = 0x2B, kCrct = 0x2C, kFaet = 0x2D, kMpt = 0x2E, kMdt = 0x2F, kDcr2 = 0x3F,
    };
    // figure 4-4
    enum Command : uint16_t {
        kCrHtx = 1u << 0, kCrTxp = 1u << 1, kCrRxDis = 1u << 2, kCrRxEn = 1u << 3,
        kCrStp = 1u << 4, kCrSt = 1u << 5, kCrRst = 1u << 7, kCrRrra = 1u << 8,
        kCrLcam = 1u << 9,
    };
    // figure 4-9
    enum Interrupt : uint16_t {
        kIsrRfo = 1u << 0, kIsrMp = 1u << 1, kIsrFae = 1u << 2, kIsrCrc = 1u << 3,
        kIsrRbae = 1u << 4, kIsrRbe = 1u << 5, kIsrRde = 1u << 6, kIsrTc = 1u << 7,
        kIsrTxEr = 1u << 8, kIsrTxDn = 1u << 9, kIsrPktRx = 1u << 10, kIsrPint = 1u << 11,
        kIsrLcd = 1u << 12, kIsrHbl = 1u << 13, kIsrBr = 1u << 14,
    };
    // figure 4-7
    enum TransmitControl : uint16_t {
        kTcrPtx = 1u << 0, kTcrBcm = 1u << 1, kTcrFu = 1u << 2, kTcrPmb = 1u << 3,
        kTcrOwc = 1u << 5, kTcrExc = 1u << 6, kTcrCrsl = 1u << 7, kTcrNcrs = 1u << 8,
        kTcrDef = 1u << 9, kTcrExd = 1u << 10, kTcrExDis = 1u << 12, kTcrCrci = 1u << 13,
        kTcrPowc = 1u << 14, kTcrPintr = 1u << 15,
    };
    // figure 4-6
    enum ReceiveControl : uint16_t {
        kRcrPrx = 1u << 0, kRcrLbk = 1u << 1, kRcrFaer = 1u << 2, kRcrCrcr = 1u << 3,
        kRcrCol = 1u << 4, kRcrCrs = 1u << 5, kRcrLpkt = 1u << 6, kRcrBc = 1u << 7,
        kRcrMc = 1u << 8, kRcrLbShift = 9, kRcrAmc = 1u << 11, kRcrPro = 1u << 12,
        kRcrBrd = 1u << 13, kRcrRnt = 1u << 14, kRcrErr = 1u << 15,
    };
    static constexpr uint16_t kDcrDw = 1u << 5;    ///< "DW: DATA WIDTH SELECT", 1 = 32-bit
    static constexpr uint16_t kDcr2Rjcm = 1u << 0; ///< "RJCM: REJECT ON CAM MATCH"

    // mastered memory, big-endian, 1, 2 or 4 bytes
    using MemoryRead = std::function<uint32_t(uint32_t address, unsigned bytes)>;
    using MemoryWrite = std::function<void(uint32_t address, unsigned bytes, uint32_t value)>;
    void attachMemory(MemoryRead read, MemoryWrite write) {
        readMemory_ = std::move(read);
        writeMemory_ = std::move(write);
    }
    void attachClock(Scheduler& scheduler, const MasterClock& clock) {
        scheduler_ = &scheduler;
        clock_ = &clock;
    }
    // INT, active low with BMODE = 1
    void attachInterrupt(Signal& line) {
        interrupt_ = &line;
        interruptDriver_ = line.addDriver();
        updateInterrupt();
    }
    // a transceiver on the aaui port: carrier and heartbeat
    void fitTransceiver(bool fitted) { transceiver_ = fitted; }
    // the cable; needs a transceiver and the scheduler
    void attachCable(EthernetCable* cable) override;

    // hardware reset (section 4.3)
    void reset(bool asserted) override;
    void access(BusCycle& c, Address offset) override;

    // --- instruments -----------------------------------------------------------
    using AccessHook = std::function<void(unsigned reg, bool write, uint16_t value)>;
    void onAccess(AccessHook h) { hook_ = std::move(h); }
    uint16_t reg(unsigned r) const { return regs_[r & 0x3Fu]; }
    unsigned long long framesSent() const override { return framesSent_; }
    unsigned long long framesReceived() const override { return framesReceived_; }
    std::string summary() const override;
    uint64_t camEntry(unsigned i) const { return cam_[i & 15u]; }

private:
    void writeRegister(unsigned r, uint16_t v);
    uint16_t readRegister(unsigned r);
    void command(uint16_t v);
    void softwareReset();
    bool inReset() const { return (regs_[kCr] & kCrRst) != 0; }
    bool wide() const { return (regs_[kDcr] & kDcrDw) != 0; }
    unsigned fieldBytes() const { return wide() ? 4u : 2u; }
    uint16_t readField(uint32_t address);
    void writeField(uint32_t address, uint16_t value);
    uint32_t upper(unsigned r) const { return uint32_t(regs_[r]) << 16; }

    void loadCam();
    // read a resource descriptor into CRBA/RBWC
    void readResource();
    void startTransmit();
    void transmitNext();
    void transmissionEnded(uint64_t generation);
    void receive(const std::vector<uint8_t>& frame, bool loopback);
    bool accepts(const std::vector<uint8_t>& frame, uint16_t& status) const;
    // next cable frame, timed by its wire length
    void listen(uint64_t generation);
    void scheduleListen(double seconds);

    void raise(uint16_t bits);
    void updateInterrupt();
    // timer: half of the 10 MHz txc
    static constexpr double kTimerHz = 5'000'000.0;
    uint32_t timerValue() const;
    void freezeTimer();
    void runTimer();
    void timerRolledOver(uint64_t generation);
    bool timerRunning_ = false;
    uint32_t timerAtStart_ = 0;
    Tick timerStart_ = 0;
    uint64_t timerGeneration_ = 0;

    std::string name_;
    std::array<uint16_t, 64> regs_{};
    std::array<uint64_t, 16> cam_{};
    MemoryRead readMemory_;
    MemoryWrite writeMemory_;
    Scheduler* scheduler_ = nullptr;
    const MasterClock* clock_ = nullptr;
    Signal* interrupt_ = nullptr;
    int interruptDriver_ = 0;
    AccessHook hook_;

    bool transmitting_ = false;
    bool transceiver_ = false;       ///< fitTransceiver
    EthernetCable* cable_ = nullptr; ///< attachCable
    uint64_t listenGeneration_ = 0;
    std::vector<uint8_t> arriving_;
    uint64_t transmitGeneration_ = 0;
    std::vector<uint8_t> frame_;
    uint32_t descriptor_ = 0;        ///< the TXpkt being sent
    unsigned fragments_ = 0;
    // EOL stored from the last RXpkt.link (3.4.5)
    bool receiveEol_ = false;
    bool rbaExhausted_ = false;  // RRP reached RWP: no further rba
    unsigned long long framesSent_ = 0;
    unsigned long long framesReceived_ = 0;
};

}  // namespace happymac
