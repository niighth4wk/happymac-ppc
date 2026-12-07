// ncr53c96.hpp - the ncr 53c96 advanced scsi controller
// references: NCR 53C94, 53C95, 53C96 Advanced SCSI Controller (February 1990); Quadra 700 Developer Note

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>

#include "happymac/core/device.hpp"
#include "happymac/devices/scsi/scsi_bus.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// the 53c96 as an initiator; its sequencer runs the protocol
// drives the same ScsiBus wires the targets see
// not modelled: target mode, reselection, sync, parity, test
class Ncr53c96 : public Device {
public:
    bool isIo() const override { return true; }  // Device::isIo
    // table 7, by address A3-A0
    enum Reg : unsigned {
        kCountLow = 0x0, kCountHigh = 0x1, kFifo = 0x2, kCommand = 0x3,
        kStatus = 0x4,          ///< write: destination bus ID
        kInterrupt = 0x5,       ///< write: select/reselect time-out
        kSequenceStep = 0x6,    ///< write: synchronous period
        kFifoFlags = 0x7,       ///< write: synchronous offset
        kConfig1 = 0x8,
        kClockFactor = 0x9,     ///< write only
        kTest = 0xA,            ///< write only
        kConfig2 = 0xB, kConfig3 = 0xC,
        kFifoBottom = 0xF,      ///< write only
    };

    // figure 8, status
    enum Status : uint8_t {
        kStatusInterrupt = 1u << 7, kStatusGrossError = 1u << 6,
        kStatusParityError = 1u << 5, kStatusTerminalCount = 1u << 4,
        kStatusValidGroup = 1u << 3, kStatusPhaseMask = 0x07u,
    };
    // figure 9, interrupt
    enum Interrupt : uint8_t {
        kIntScsiReset = 1u << 7, kIntIllegalCommand = 1u << 6,
        kIntDisconnect = 1u << 5, kIntBusService = 1u << 4,
        kIntFunctionComplete = 1u << 3, kIntReselected = 1u << 2,
        kIntSelectedAtn = 1u << 1, kIntSelected = 1u << 0,
    };
    // figure 7: bit 7 marks a dma command
    static constexpr uint8_t kCommandDma = 0x80;
    // table 19, bits 6-0
    enum Command : uint8_t {
        kNop = 0x00, kFlushFifo = 0x01, kResetChip = 0x02, kResetBus = 0x03,
        kReselect = 0x40, kSelect = 0x41, kSelectAtn = 0x42, kSelectAtnStop = 0x43,
        kEnableSelection = 0x44, kDisableSelection = 0x45, kSelectAtn3 = 0x46,
        kTransferInfo = 0x10, kCommandComplete = 0x11, kMessageAccepted = 0x12,
        kTransferPad = 0x18, kSetAtn = 0x1A, kResetAtn = 0x1B,
    };
    // 16 by 9-bit fifo
    static constexpr unsigned kFifoDepth = 16;

    // clockHz is CLK; registerShift places A0
    Ncr53c96(std::string name, ScsiBus& bus, Hertz clockHz, unsigned registerShift);

    const std::string& name() const override { return name_; }
    void reset(bool asserted) override;
    void access(BusCycle& cycle, Address deviceAddress) override;

    // INT, active high; activeLow for the quadra 700's INT/
    void attachInterrupt(Signal& line, bool activeLow = false);
    void attachClock(Scheduler& scheduler, const MasterClock& clock);

    // dma side: DREQ, and a byte under DACK
    bool dmaRequest() const;
    // DREQ as a pin, for a board wiring it to an interrupt
    void attachDmaRequest(Signal& line, bool inverted = false);
    uint8_t dmaRead();
    void dmaWrite(uint8_t value);
    // 16-bit dma: two bytes a word, high byte first
    void setWordDma(bool wide) { wordDma_ = wide; }
    uint16_t dmaReadWord();
    void dmaWriteWord(uint16_t value);
    // dma running with DREQ false: the target is behind
    bool dmaAwaitingTarget() const;

    // --- instruments ---
    using AccessHook = std::function<void(unsigned reg, bool write, uint8_t value)>;
    void onAccess(AccessHook h) { hook_ = std::move(h); }
    uint8_t lastCommand() const { return commandRegister_; }
    // what a dma engine sees: bytes in the fifo, and the transfer counter
    unsigned fifoCount() const { return unsigned(fifo_.size()); }
    uint32_t transferCount() const { return counter_; }

private:
    enum class Mode { Disconnected, Initiator };
    // what the sequencer is doing
    enum class Step {
        Idle,
        Selecting,          ///< SEL asserted, waiting for BSY or the time-out
        SelectMessage,      ///< sending the message byte(s) of a select with ATN
        SelectCommand,      ///< sending the CDB
        Transfer,           ///< transfer information / transfer pad
        CompleteStatus,     ///< initiator command complete: the status byte
        CompleteMessage,    ///< ... and the message byte
        Accepting,          ///< message accepted: waiting for what the target does next
    };

    void writeRegister(unsigned reg, uint8_t value);
    uint8_t readRegister(unsigned reg);
    void queueCommand(uint8_t value);
    void startCommand(uint8_t value);
    void resetChip();
    // flush and reset zero the bottom element too
    void flushFifo() { fifo_.clear(); bottom_ = 0; }
    bool fifoPush(uint8_t v);
    uint8_t fifoPop();

    // run whenever the bus or fifo changes
    void advance();
    bool advancing_ = false;
    bool advanceAgain_ = false;
    void busChanged();
    // one initiator REQ/ACK handshake; true if a byte moved
    bool handshakeOut(uint8_t value);
    bool handshakeIn(uint8_t& value);
    unsigned busPhase() const;
    void selectionTimedOut(uint64_t generation);
    void finish(uint8_t interrupt, unsigned sequenceStep);
    void disconnect(uint8_t interrupt);
    void raise(uint8_t interrupt, unsigned sequenceStep);
    void updateInterruptLine();
    void decrementCounter();

    std::string name_;
    ScsiBus& bus_;
    Hertz clockHz_;
    unsigned registerShift_;
    Scheduler* scheduler_ = nullptr;
    const MasterClock* clock_ = nullptr;
    Signal* interrupt_ = nullptr;
    int interruptDriver_ = 0;
    bool interruptActiveLow_ = false;
    Signal* dmaRequestLine_ = nullptr;
    int dmaRequestDriver_ = 0;
    bool dmaRequestInverted_ = false;
    void updateDmaRequestLine();
    AccessHook hook_;

    // --- registers ---
    uint16_t countLoad_ = 0;       ///< "Transfer count", written at 0 and 1
    uint32_t counter_ = 0;         ///< "Transfer counter"; 0 loaded means 65536
    std::deque<uint8_t> fifo_;
    uint8_t bottom_ = 0;           ///< the fifo's bottom element: what an empty fifo gives
    uint8_t commandRegister_ = 0;  ///< "The last executed (or executing) command"
    std::deque<uint8_t> pendingCommands_;   ///< "two deep"
    uint8_t destinationId_ = 0;
    uint8_t timeoutValue_ = 0;
    uint8_t syncPeriod_ = 0, syncOffset_ = 0;
    uint8_t config1_ = 0, config2_ = 0, config3_ = 0;
    uint8_t clockFactor_ = 2;
    uint8_t test_ = 0;

    // status, interrupt, sequence step; one stacked behind
    struct Report { uint8_t status = 0; uint8_t interrupt = 0; uint8_t step = 0; };
    Report current_;
    bool interruptActive_ = false;
    std::deque<Report> stacked_;
    uint8_t latchedStatus_ = 0;     ///< status bits 6-3, latched until read
    bool terminalCount_ = false;

    Mode mode_ = Mode::Disconnected;
    Step step_ = Step::Idle;
    uint8_t running_ = 0;           ///< the command the sequencer is running
    bool dmaActive_ = false;
    bool dmaReceiving_ = false;     ///< a DMA receive's bytes still to drain
    bool wordDma_ = false;
    bool residualOnly() const {
        return wordDma_ && (config3_ & kConfig3SaveResidual) && fifo_.size() == 1u;
    }
    static constexpr uint8_t kConfig3SaveResidual = 1u << 2;   ///< "Bit 2 (Save residual byte)"
    unsigned sequenceStep_ = 0;
    unsigned messagesLeft_ = 0;
    bool atn_ = false;
    bool ackHeld_ = false;          ///< ACK left asserted after a message in byte
    bool ackInterlock_ = false;     ///< ACK up until the target drops REQ
    bool interlockDrivesData_ = false;   ///< ...with the byte sent still on the bus
    unsigned initialPhase_ = 0;
    unsigned transferredInPhase_ = 0;
    uint64_t generation_ = 0;
};

}  // namespace happymac
