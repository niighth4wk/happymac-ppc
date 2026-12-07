// scc.hpp - the zilog z8530 serial communications controller
// references: Zilog SCC/ESCC User's Manual 1992; Inside Macintosh Vol III; GMFH ch. 3

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "happymac/core/device.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the z8530: registers, resets, /dcd, transmitter, receiver
// no sync framing, sdlc receive, dpll or daisy chain
class Scc : public Device {
public:
    bool isIo() const override { return true; }  // Device::isIo
    enum Channel : unsigned { kChannelB = 0, kChannelA = 1 };

    // RR0, figure 5-19
    enum ReadStatus : uint8_t {
        kRr0RxAvailable = 1u << 0,
        kRr0ZeroCount = 1u << 1,
        kRr0TxEmpty = 1u << 2,
        kRr0Dcd = 1u << 3,
        kRr0SyncHunt = 1u << 4,
        kRr0Cts = 1u << 5,
        kRr0TxUnderrun = 1u << 6,
        kRr0BreakAbort = 1u << 7,
    };

    // RR1, figure 5-20
    enum SpecialStatus : uint8_t {
        kRr1AllSent = 1u << 0,
        kRr1ParityError = 1u << 4,
        kRr1RxOverrun = 1u << 5,
        kRr1CrcFramingError = 1u << 6,
        kRr1EndOfFrame = 1u << 7,
    };

    // WR1; WR15 enables each external source
    enum WriteInterrupt : uint8_t {
        kWr1ExternalStatusEnable = 1u << 0,
        kWr1TxInterruptEnable = 1u << 1,
        kWr1ParityIsSpecial = 1u << 2,
        kWr1RxModeMask = 3u << 3,
        kWr1RxFirstOrSpecial = 1u << 3,
        kWr1RxAllOrSpecial = 2u << 3,
        kWr1RxSpecialOnly = 3u << 3,
        kWr1RequestOnReceive = 1u << 5,  ///< "/WAIT//REQUEST on Transmit or Receive"
        kWr1RequestFunction = 1u << 6,   ///< "When programmed to 1, the Request function"
        kWr1WaitRequestEnable = 1u << 7, ///< "WAIT/DMA Request Enable"
    };

    // WR3, figure 5-5
    enum ReceiveControl : uint8_t {
        kWr3RxEnable = 1u << 0,
        kWr3EnterHunt = 1u << 4,
    };

    // WR4
    enum Mode : uint8_t {
        kWr4ParityEnable = 1u << 0,
        kWr4StopMask = 3u << 2,     ///< 00 sync modes, 01 1, 10 1.5, 11 2 stop bits
        kWr4SyncModeMask = 3u << 4, ///< 00 monosync, 01 bisync, 10 SDLC, 11 external
        kWr4Sdlc = 2u << 4,
        kWr4ClockModeMask = 3u << 6,
    };

    // WR5, figure 5-6
    enum TransmitControl : uint8_t {
        kWr5TxCrcEnable = 1u << 0,
        kWr5TxEnable = 1u << 3,
    };

    // WR9, figure 5-11
    enum MasterControl : uint8_t {
        kWr9MasterInterruptEnable = 1u << 3,   ///< "MIE bit, WR9 D3"
        kWr9StatusHigh = 1u << 4,      ///< Status High / Status Low
        kWr9SoftwareIntAck = 1u << 5,
        kWr9ResetMask = 0xC0u,
        kWr9ResetNone = 0x00u,
        kWr9ResetChannelB = 0x40u,
        kWr9ResetChannelA = 0x80u,
        kWr9ForceHardwareReset = 0xC0u,
    };

    // WR10
    enum MiscControl : uint8_t {
        kWr10AbortOnUnderrun = 1u << 2,   ///< "Abort/Flag on Underrun"
        kWr10MarkIdle = 1u << 3,          ///< "Mark/Flag Idle"
        kWr10CrcPresetOnes = 1u << 7,
    };

    // WR14
    enum MiscControl14 : uint8_t {
        kWr14BrgEnable = 1u << 0,
        kWr14BrgSourcePclk = 1u << 1,
        kWr14LocalLoopback = 1u << 4,
    };

    // WR15, external/status sources
    enum ExternalStatusEnable : uint8_t {
        kWr15Wr7PrimeEnable = 1u << 0,  ///< the escc: wr7 writes reach wr7' (Am79C950 3.6.4.2)
        kWr15ZeroCountEnable = 1u << 1,
        kWr15DcdEnable = 1u << 3,     ///< "Bit 3: DCD Interrupt Enable"
        kWr15SyncHuntEnable = 1u << 4,
        kWr15CtsEnable = 1u << 5,
        kWr15TxUnderrunEnable = 1u << 6,
        kWr15BreakAbortEnable = 1u << 7,
    };

    // WR0 commands, bits 5-3
    enum Command : uint8_t {
        kCmdNull = 0,
        kCmdPointHigh = 1,
        kCmdResetExternalStatus = 2,
        kCmdSendAbort = 3,
        kCmdEnableIntOnNextRx = 4,
        kCmdResetTxIntPending = 5,
        kCmdErrorReset = 6,
        kCmdResetHighestIus = 7,
    };
    // WR0 bits 7-6, crc resets
    enum CrcCommand : uint8_t {
        kCrcNull = 0,
        kCrcResetRxChecker = 1,
        kCrcResetTxGenerator = 2,
        kCrcResetTxUnderrunLatch = 3,
    };

    // pclk and rtxc at 3.672 MHz (IM III)
    static constexpr double kMacintoshSccClock = 3'672'000.0;

    Scc(std::string name, unsigned registerSelectShift);

    const std::string& name() const override { return name_; }
    void access(BusCycle& cycle, Address deviceAddress) override;
    void reset(bool asserted) override;

    // time and pin clocks; none means no transmit
    void attachClock(Scheduler& scheduler, const MasterClock& clock,
                     double pclkHz = kMacintoshSccClock,
                     double rtxcAHz = kMacintoshSccClock,
                     double rtxcBHz = kMacintoshSccClock);

    // /dcd: the mouse's X1 (a) and Y1 (b)
    void attachDataCarrierDetect(Channel channel, Signal& line);
    // /INT, to /IPL1 on the classic mac
    void attachInterrupt(Signal& line);
    // /W//REQ: driven in request mode, open-drain in wait mode (2.5)
    void attachWaitRequest(Channel channel, Signal& line);

    // --- the line ---
    // each asynchronous character as it leaves TxD
    using CharacterSent = std::function<void(Channel, uint8_t)>;
    void onCharacterSent(CharacterSent f) { characterSent_ = std::move(f); }
    // a character complete at RxD, its stop bit seen
    void characterArrived(Channel c, uint8_t character);
    // one asynchronous character's time at the receiver's settings; 0 without a clock
    Tick characterTicks(Channel c) const;

    // --- inspection ---------------------------------------------------------
    uint8_t writeRegister(Channel c, unsigned n) const;

    // /dcd edges lost to the latch (diagnostic)
    unsigned missedExternalStatus(Channel c) const {
        return port_[c].missedExternalStatus;
    }
    uint8_t readStatus(Channel c) const;
    // /W//REQ as a dma request (2.5.2.2, 2.5.2.4)
    bool dmaRequest(Channel c) const;
    bool interruptPending() const;
    // one channel's share of INT, behind MIE
    bool channelInterruptPending(Channel c) const;
    unsigned resetCount() const { return resetCount_; }
    // characters and frames sent
    unsigned long long charactersSent(Channel c) const { return port_[c].charactersSent; }
    unsigned long long framesSent(Channel c) const { return port_[c].framesSent; }
    // instrument: every register access
    using AccessHook = std::function<void(Channel, bool write, unsigned reg, uint8_t)>;
    void onRegisterAccess(AccessHook h) { hook_ = std::move(h); }

    // --- curio's escc (Am79C950 3.3.6, 3.6.7) ---
    // ENRA/ENRB bits; 7-4 reserved, read as 0
    enum Enhancement : uint8_t {
        kEnrLocalTalk = 1u << 0,      ///< LTEN
        kEnrExtendedFifo = 1u << 1,   ///< EFEN
        kEnrRxThreshold4 = 1u << 2,   ///< RXT4
        kEnrTxThreshold4 = 1u << 3,   ///< TXT4
        kEnrImplemented = 0x0F,
    };
    // the E/N# pin on the address line above A/B and D/C
    void enableExtendedAddress() { extendedAddress_ = true; }
    uint8_t enhancementRegister(Channel c) const { return port_[c].enr; }
    /// the transmitter is sending something other than an idle line
    bool lineBusy(Channel c) const { return port_[c].slot != Slot::Idle; }
    uint8_t writeRegister7Prime(Channel c) const { return port_[c].wr7Prime; }
    // REQA#/REQB#, "Transmit Request ... for a DMA controller": low while the
    // transmit buffer has room (Am79C950 3.3.4.1, 3.6.7.1); driven as a level
    void attachTransmitRequest(Channel channel, Signal& line);
    // a part of the chip reached that is not modelled; the machine stops
    void onNotBuilt(std::function<void(const std::string&)> f) { notBuilt_ = std::move(f); }

private:
    // three-byte receive fifo (2.4.7)
    static constexpr unsigned kRxFifoDepth = 3;

    // what the shift register is sending
    // Opening and Closing: curio's localtalk sync pulse and flags, closing abort
    enum class Slot { Idle, Data, Crc, Flag, Abort, Opening, Closing };

    struct Port {
        uint8_t wr[16] = {};
        unsigned missedExternalStatus = 0;
        unsigned pointer = 0;
        bool dcd = false;              ///< the live pin
        bool externalStatusPending = false;
        bool externalStatusLatched = false;
        uint8_t latchedRr0 = 0;  // RR0 when the latch closed
        uint8_t reportedExternal = 0;  ///< the external bits last seen
        Signal* dcdLine = nullptr;
        Signal* waitRequestLine = nullptr;
        Signal* transmitRequestLine = nullptr;
        int transmitRequestDriver = 0;
        int waitRequestDriver = 0;

        // --- the transmitter ---
        bool txBufferFull = false;
        uint8_t txBuffer = 0;
        bool txInterruptPending = false;
        bool txUnderrunLatch = true;  // RR0 D6, set by reset
        bool sendingCrc = false;
        bool shifting = false;         ///< the shift register holds a character
        uint8_t shiftCharacter = 0;
        Slot slot = Slot::Idle;
        bool inFrame = false;          ///< SDLC: data has gone out since the last flag
        bool closingFlag = false;      ///< the flag after a crc or abort
        bool localTalkFrame = false;   ///< curio: a localtalk frame from its opening to its abort
        uint16_t txCrc = 0;
        unsigned onesRun = 0;          ///< consecutive 1s, for zero insertion
        Tick idleAnchor = 0;  // sdlc: a character boundary of the idle line
        uint64_t txGeneration = 0;
        unsigned long long charactersSent = 0;
        unsigned long long framesSent = 0;

        // --- the receiver ---
        std::array<uint8_t, kRxFifoDepth> rxData{};
        std::array<uint8_t, kRxFifoDepth> rxStatus{};
        unsigned rxCount = 0;
        uint8_t rr1Latched = 0;  // errors held until error reset
        bool hunting = true;
        bool rxFirstArmed = true;      ///< mode 01: the next character interrupts
        uint8_t enr = 0;               ///< curio: ENRA/ENRB, cleared by either reset
        uint8_t wr7Prime = 0;          ///< curio: the escc's sdlc enhancements, stored only
    };

    void writeControl(Channel c, uint8_t value);
    uint8_t readControl(Channel c);
    void enhancedAccess(BusCycle& cycle, Channel c, bool dataPort);
    void notBuilt(const std::string& what) { if (notBuilt_) notBuilt_(what); }
    void applyCommand(Channel c, uint8_t value);
    void channelReset(Channel c);
    void resetPort(Port& p);
    void hardwareReset();
    void onDcd(Channel c, bool level);
    uint8_t modifiedVector() const;
    void updateInterrupt();
    void updateWaitRequest(Channel c);

    uint8_t liveStatus(Channel c) const;
    void externalStatusChanged(Channel c);

    bool asynchronous(Channel c) const;
    bool sdlc(Channel c) const;
    Tick bitTicks(Channel c) const;
    unsigned txCharacterBits(Channel c) const;
    unsigned rxCharacterBits(Channel c) const;
    void writeData(Channel c, uint8_t value);
    void startAsync(Channel c);
    void startSdlc(Channel c);
    void slotEnded(Channel c, uint64_t generation);
    void beginSdlcSlot(Channel c, Tick at);
    unsigned stuffedBits(Port& p, uint32_t bits, unsigned count);
    void sendAbort(Channel c);
    void setTxUnderrunLatch(Channel c);

    void receive(Channel c, uint8_t character);
    uint8_t readData(Channel c);
    bool rxInterruptPending(const Port& p) const;
    bool specialConditionPending(const Port& p) const;

    std::string name_;
    unsigned registerShift_;
    Port port_[2];
    uint8_t wr9_ = 0;                  ///< "Only one WR9 exists in the SCC"
    Signal* interrupt_ = nullptr;
    int interruptDriver_ = 0;
    unsigned resetCount_ = 0;
    Scheduler* scheduler_ = nullptr;
    const MasterClock* clock_ = nullptr;
    double pclkHz_ = 0.0;
    double rtxcHz_[2] = {0.0, 0.0};
    AccessHook hook_;
    CharacterSent characterSent_;
    bool extendedAddress_ = false;
    std::function<void(const std::string&)> notBuilt_;
};

}  // namespace happymac
