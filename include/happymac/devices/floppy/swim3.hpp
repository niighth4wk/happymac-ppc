// swim3.hpp - swim iii, the floppy controller of the first power macintoshes
// references: SWIM3 ERS V1.2 (Apple, 3/24/93); Apple's SonySWIM3.a; Power Macintosh
// Computers Developer Note (1994) ch. 2-3

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "happymac/core/device.hpp"
#include "happymac/core/signal.hpp"
#include "happymac/devices/floppy/floppy_drive.hpp"
#include "happymac/machines/machine.hpp"

namespace happymac {

// the head positioner, the timer, the interrupt block, and the read, write and
// format engine that moves sectors through the board's dma channel
class Swim3 : public Device {
public:
    // registers in the ers's order (pages 6-10)
    enum Register : unsigned {
        kData = 0x0,
        kTimer = 0x1,
        kError = 0x2,
        kParameter = 0x3,
        kPhase = 0x4,
        kSetup = 0x5,
        kModeZeroes = 0x6,  // read: the mode register
        kModeOnes = 0x7,    // read: the handshake register
        kInterrupt = 0x8,
        kStep = 0x9,
        kCurrentTrack = 0xA,
        kCurrentSector = 0xB,
        kGap = 0xC,         // read: the format byte
        kFirstSector = 0xD,
        kSectorsToTransfer = 0xE,
        kInterruptMask = 0xF,
    };
    static constexpr unsigned kRegisters = 16;

    // mode register (page 8)
    static constexpr uint8_t kModeEnableInterrupts = 1u << 0, kModeEnable1 = 1u << 1,
                             kModeEnable2 = 1u << 2, kModeGo = 1u << 3, kModeWrite = 1u << 4,
                             kModeSideSelect = 1u << 5, kModeFormat = 1u << 6, kModeGoStep = 1u << 7;

    // setup register (page 7)
    static constexpr uint8_t kSetupCopyProtect = 1u << 1, kSetupGcr = 1u << 2,
                             kSetupNoConversion = 1u << 4, kSetupIbm = 1u << 5;

    // interrupt register (page 9)
    static constexpr uint8_t kTimerDone = 1u << 0, kStepDone = 1u << 1, kIdRead = 1u << 2,
                             kSectorsDone = 1u << 3, kSenseChange = 1u << 4;

    // error register (page 6)
    static constexpr uint8_t kErrorUnderrun = 1u << 0, kErrorOverrun = 1u << 2,
                             kErrorAddressCrc = 1u << 6, kErrorDataCrc = 1u << 7;

    // handshake register (pages 7-8; bits 1 and 4 as SonySWIM3.a names them)
    static constexpr uint8_t kHandshakeMark = 1u << 0, kHandshakeInterruptPending = 1u << 1,
                             kHandshakeRdData = 1u << 2, kHandshakeSense = 1u << 3,
                             kHandshakeDriveEnabled = 1u << 4, kHandshakeError = 1u << 5,
                             kHandshakeTwoBytes = 1u << 6, kHandshakeOneByte = 1u << 7;

    // current track bit 7 is the head, current sector bit 7 last_id_valid (page 9)
    static constexpr uint8_t kIdLowBits = 0x7F, kHeadBit = 0x80, kIdValid = 0x80;
    // first sector: six bits of sector, bit 6 matches any (page 10)
    static constexpr uint8_t kFirstSectorBits = 0x3F, kAnySector = 0x40;
    // a raw read's flag byte before each byte, $80 a mark
    static constexpr uint8_t kRawMarkFlag = 0x80;

    // phase register bits 0-3 are phase lines 0-3; phase 3 is lstrb (page 6)
    static constexpr uint8_t kPhaseLines = 0x0F, kPhaseStrobe = 1u << 3;

    // "a 1us timer register" (page 6)
    static constexpr unsigned kTimerHz = 1'000'000;
    // "waiting 80us between steps" (page 3)
    static constexpr unsigned kStepIntervalMicroseconds = 80;

    // reset values the ers gives (pages 9-10)
    static constexpr uint8_t kTrackReset = 0xFF, kSectorReset = 0x7F, kFirstSectorReset = 0xFF;

    // a gcr read moves the sector byte and the field's 703 nibbles (page 4)
    static constexpr unsigned kGcrReadBytes = 704;
    // an mfm read moves 512 bytes after the marks (page 4)
    static constexpr unsigned kMfmReadBytes = 512;

    // the write stream's escape and its commands (pages 4-5)
    static constexpr uint8_t kEscape = 0x99, kWriteA1 = 0xA1, kWriteC2 = 0xC2, kWriteCrc = 0x04,
                             kUnescaped = 0x0F, kEndData = 0x08;
    static constexpr unsigned kUnescapedBytes = 512;

    // how often the engine catches up with the head (not the chip's)
    static constexpr unsigned kCatchUpMicroseconds = 128;

    using NotBuilt = std::function<void(const std::string&)>;
    // the dma channel: a byte to memory, or one from it; false when it has none
    using ToMemory = std::function<bool(uint8_t)>;
    using FromMemory = std::function<bool(uint8_t&)>;

    // registerShift: the address line of the register select (A9 behind the amic)
    Swim3(std::string name, Machine& machine, unsigned registerShift, FloppyDrive& drive1,
          FloppyDrive& drive2, NotBuilt notBuilt);

    const std::string& name() const override { return name_; }
    bool isIo() const override { return true; }
    void access(BusCycle& cycle, Address deviceAddress) override;
    // reset/ (page 10)
    void reset(bool asserted) override;

    // intreq (page 10); the board inverts it as it needs
    void attachInterrupt(Signal& line) {
        interrupt_ = &line;
        interruptDriver_ = line.addDriver();
        updateInterrupt();
    }
    // dmareq and dmaack, through the board's channel
    void attachDma(ToMemory toMemory, FromMemory fromMemory) {
        toMemory_ = std::move(toMemory);
        fromMemory_ = std::move(fromMemory);
    }

    // --- inspection ---
    uint8_t mode() const { return mode_; }
    uint8_t setup() const { return setup_; }
    uint8_t phase() const { return phase_; }
    uint8_t interruptFlags() const { return flags_; }
    uint8_t interruptMask() const { return mask_; }
    uint8_t stepCount() const { return step_; }
    uint8_t currentTrack() const { return track_; }
    uint8_t currentSector() const { return sector_; }
    uint8_t errors() const { return error_; }
    unsigned timerCount();
    bool interruptRequest() const { return interruptLevel_; }
    unsigned long long stepPulses() const { return stepPulses_; }
    unsigned long long idsRead() const { return idsRead_; }
    unsigned long long sectorsRead() const { return sectorsRead_; }
    unsigned long long sectorsWritten() const { return sectorsWritten_; }

private:
    // where the engine is in the stream under the head
    enum class Field { Hunt, Header, DataHunt, Data, DataCrc, WriteGap, Writing, Raw };

    void read(BusCycle& c, unsigned reg);
    void write(BusCycle& c, unsigned reg, uint8_t v);
    void notDescribed(BusCycle& c, unsigned reg, bool write);
    void writeMode(uint8_t bits, bool ones);
    void writePhase(uint8_t v);
    FloppyDrive& currentDrive();
    unsigned driveRegisterAddress() const;
    void catchUp();
    void raise(uint8_t flag);
    void updateInterrupt();
    void loadTimer(uint8_t count);
    void timerExpired();
    void stepEvent();
    void cancelStepping();
    void watchSense();
    uint8_t handshake();
    Tick microsecond() const { return machine_.clock().masterRate() / kTimerHz; }

    // --- the engine ---
    bool gcr() const { return (setup_ & kSetupGcr) != 0; }
    void startEngine();
    void stopEngine();
    void scheduleEngine(Tick delay);
    void engineEvent();
    void readGcr(uint8_t nibble);
    void readMfm(const MfmByte& byte);
    void idRead(uint8_t track, uint8_t head, uint8_t sector, uint8_t format, bool good);
    bool wanted(uint8_t sector) const;
    void deliver(uint8_t byte);
    void sectorEnded();
    void fail(uint8_t error);
    void writeSector();
    void startFormat();
    void writeStream(bool format);
    uint32_t ringCells();
    Tick revolutionTicks();

    std::string name_;
    Machine& machine_;
    unsigned shift_;
    FloppyDrive& drive1_;
    FloppyDrive& drive2_;
    NotBuilt notBuilt_;
    ToMemory toMemory_;
    FromMemory fromMemory_;

    Signal* interrupt_ = nullptr;
    int interruptDriver_ = -1;
    bool interruptLevel_ = false;

    uint8_t mode_ = 0, setup_ = 0, phase_ = 0, error_ = 0, parameter_ = 0;
    uint8_t flags_ = 0, mask_ = 0, step_ = 0;
    uint8_t track_ = kTrackReset, sector_ = kSectorReset, gap_ = 0, format_ = 0;
    uint8_t firstSector_ = kFirstSectorReset, sectorsToTransfer_ = 0;

    // phase 3's rise, for the strobe's width
    Tick strobeRaisedAt_ = 0;

    // the timer counts on a free-running 1 us clock (page 6)
    uint8_t timerLoaded_ = 0;
    Tick timerLoadedAt_ = 0;
    bool timerRunning_ = false;
    Scheduler::Handle timerEvent_ = 0;

    bool stepping_ = false;
    Scheduler::Handle stepEvent_ = 0;
    unsigned long long stepPulses_ = 0;

    // the sense line as last seen, for sense_change; watched until the flag is set
    bool senseLevel_ = true;
    bool senseKnown_ = false;
    bool senseWatching_ = false;
    Scheduler::Handle senseEvent_ = 0;

    // the engine: a generation ends stale events
    unsigned generation_ = 0;
    bool engineScheduled_ = false;
    Field field_ = Field::Hunt;
    uint64_t lastSerial_ = 0;
    bool serialValid_ = false;
    uint8_t window_[3] = {};
    unsigned marks_ = 0;
    std::vector<uint8_t> header_;
    unsigned fieldBytes_ = 0;
    unsigned gapLeft_ = 0;
    // a multi-sector request takes each sector after the first as it comes
    bool following_ = false;
    uint16_t crc_ = 0;
    unsigned long long idsRead_ = 0, sectorsRead_ = 0, sectorsWritten_ = 0;
};

}  // namespace happymac
