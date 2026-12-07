// amic.hpp - the amic, the power macintosh 6100's i/o controller
// references: Power Macintosh Computers Developer Note (1994) ch. 2, figure 2-2; Apple's ROM source (AMICEqu.a)

#pragma once

#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/devices/video/monitor.hpp"

namespace happymac {

// the amic's registers as Apple's equates name them; three windows
// an access to anything the sources do not describe stops the machine
class Amic {
public:
    // --- the windows (AMICEqu.a, DN figure 2-2) ---
    static constexpr uint32_t kPseudoVia2Base = 0x50F26000;
    static constexpr uint32_t kInterruptBase = 0x50F2A000;  // AMIC_DMA_BASE_REG - $7000
    static constexpr uint32_t kDmaBase = 0x50F31000;        // AMIC_DMA_BASE_REG
    static constexpr uint32_t kDmaBytes = 0x2000;           // two pages of dma registers
    static constexpr uint32_t kWindowBytes = 0x2000;
    // sound dma, beside awacs's port (InterruptHandlers.a)
    static constexpr uint32_t kSoundBase = 0x50F14000;
    static constexpr uint32_t kSoundLowWindow = 0x8, kSoundLowBytes = 0x8;  // +8 to +$F
    static constexpr uint32_t kSoundWindow = 0x10, kSoundBytes = 0x10;      // +$10 to +$1F
    static constexpr uint32_t kSoundFrames = 0x8;          // frames a buffer, 2 bytes high first
    static constexpr uint32_t kSoundPosition = 0xC;        // 3 bytes: the output's offset in its buffer
    static constexpr unsigned kSoundPositionShift = 6;     // the rom masks bits 17-6
    static constexpr uint32_t kSoundOutputControl = 0x10;  // bit 0 runs output; bits 1-2 the rate
    static constexpr uint32_t kSoundInputControl = 0x11;   // bit 7 enables sound input
    static constexpr uint32_t kSoundOutputStatus = 0x18;   // bits 7, 6: a buffer played
    static constexpr uint32_t kSoundInputStatus = 0x14;    // the sound in dma register (amic specification)
    static constexpr uint8_t kSoundRun = 1u << 0;
    static constexpr uint8_t kSoundRateBits = 0x06;
    static constexpr uint8_t kSoundRate44k = 0x04;  // the driver: $04 is 44.1 kHz, else 22.05
    static constexpr uint8_t kSoundRate22k = 0x00;
    // output buffers at the dma base (the rom and driver: +$1_0000, +$1_2000), each with its flag
    static constexpr uint32_t kSoundOutputBuffer[2] = {0x10000, 0x12000};
    static constexpr uint8_t kSoundBufferPlayed[2] = {1u << 6, 1u << 7};
    static constexpr uint8_t kSoundPlayedBits = 0xC0;
    // bit 5 too is cleared by writing 1: the system's driver refills only with it clear (derived)
    static constexpr uint8_t kSoundStatusFlags = 0xE0;
    static constexpr uint8_t kSoundStatusEnables = 0x0E;
    static constexpr unsigned kSoundOutputInterruptBit = 9;  // hwAmicSOUT (AMICEqu.a)  // the driver sets them with output
    // sound input into buffers at +$C000 and +$E000 (PDM ERS figure 13)
    static constexpr uint8_t kSoundInputRun = 1u << 7;
    static constexpr uint32_t kSoundInputBuffer[2] = {0xC000, 0xE000};
    static constexpr uint8_t kSoundInputFilled[2] = {1u << 6, 1u << 7};
    static constexpr uint8_t kSoundInputOverflow = 1u << 5, kSoundInputCodecStatus = 1u << 4;
    static constexpr uint8_t kSoundInputFlags = 0xF0;
    static constexpr unsigned kSoundInputEnableShift = 4;  // each flag's enable four bits below
    static constexpr unsigned kSoundInputInterruptBit = 8;
    static constexpr unsigned kSoundFrameBytes = 4;      // 16-bit left, 16-bit right
    // a frame is 1024 cycles of the 45.1584 MHz oscillator at 44.1 kHz
    static constexpr Hertz kSoundClock = 45'158'400;
    static constexpr unsigned kSoundCyclesPerFrame44k = 1024, kSoundCyclesPerFrame22k = 2048;
    // video control, as the sonora's (Apple's ROM source, HardwarePrivateEqu.a, SonoraPrimaryInit.a)
    static constexpr uint32_t kVideoBase = 0x50F28000;
    // a diagnostic register; bit 0 the EMMO pin (the rom fails at startup on 0)
    static constexpr uint32_t kDiagnosticBase = 0x50F2C000;
    static constexpr uint32_t kVideoMode = 0x0;   // monitor code and blanking; read back by the driver
    static constexpr uint32_t kVideoDepth = 0x1;  // framebuffer pixel depth
    static constexpr uint32_t kVideoSense = 0x2;  // the monitor sense lines
    // sense: bits 2-0 release lines a-c (0 drives low), bits 6-4 read them (SizeMem.a HMCMerge)
    static constexpr uint8_t kSenseDriveMask = 0x07;
    static constexpr unsigned kSenseReadShift = 4;

    // --- dma registers, offsets from kDmaBase (AMICEqu.a) ---
    static constexpr uint32_t kScsiControl = 0x1008;             // AMIC_DMA_SCSI_CNTL
    static constexpr uint32_t kEthernetTransmitControl = 0x0C20; // AMIC_DMA_XMIT_CNTL
    static constexpr uint32_t kEthernetReceiveControl = 0x1028;  // AMIC_DMA_RECV_CNTL
    static constexpr uint32_t kFloppyControl = 0x1068;           // AMIC_DMA_FLOPPY_CNTL
    static constexpr uint32_t kSccATransmitControl = 0x1088;     // AMIC_DMA_SCCA_XMIT_CNTL
    static constexpr uint32_t kSccAReceiveControl = 0x1098;      // AMIC_DMA_SCCA_RECV_CNTL
    static constexpr uint32_t kSccBTransmitControl = 0x10A8;     // AMIC_DMA_SCCB_XMIT_CNTL
    static constexpr uint32_t kSccBReceiveControl = 0x10B8;      // AMIC_DMA_SCCB_RECV_CNTL
    static constexpr uint32_t kChannelControls[] = {kScsiControl, kEthernetTransmitControl, kEthernetReceiveControl,
                                                    kFloppyControl, kSccATransmitControl, kSccAReceiveControl,
                                                    kSccBTransmitControl, kSccBReceiveControl};
    static constexpr unsigned kChannels = sizeof kChannelControls / sizeof kChannelControls[0];
    // each channel's bit in ISR1:ISR0 (AMICEqu.a hwAmic*); scsi has none
    static constexpr int kChannelInterruptBit[kChannels] = {-1, 5, 4, 6, 3, 2, 1, 0};
    static constexpr unsigned kScsi = 0, kEthernetTransmit = 1, kEthernetReceive = 2, kFloppy = 3,
                              kSccATransmit = 4, kSccAReceive = 5, kSccBTransmit = 6, kSccBReceive = 7;
    // the scsi channel's bits (AMICEqu.a); flush reads 1 until done
    static constexpr uint8_t kScsiDirection = 1u << 6, kScsiFlush = 1u << 4;
    static constexpr uint32_t kInterruptStatus0 = 0x8;  // AMIC_DMA_ISR0, bits 7-0
    static constexpr uint32_t kInterruptStatus1 = 0xA;  // AMIC_DMA_ISR1, bits 15-8
    // registers software writes and the engines read (AMICEqu.a)
    static constexpr uint32_t kDmaBaseAddress = 0x0000;      // AMIC_DMA_BASE_ADDR3-0, 4 bytes
    static constexpr uint32_t kReceiveHead = 0x1030;         // AMIC_DMA_RECV_HEAD
    static constexpr uint32_t kReceiveTail = 0x1034;         // AMIC_DMA_RECV_TAIL
    static constexpr uint32_t kTransmitCount0 = 0x1044;      // AMIC_DMA_XMIT_CNT0H, L
    static constexpr uint32_t kTransmitCount1 = 0x1054;      // AMIC_DMA_XMIT_CNT1H, L
    static constexpr uint32_t kFloppyBase = 0x1060;          // DMAFloppyBase, 4 bytes
    static constexpr uint32_t kFloppyCount = 0x1064;         // DMAFloppyCount
    static constexpr uint32_t kScsiBaseAddress = 0x1000;     // AMIC_SCSIBaseAddr (HALc96AMIC.a), 4 bytes
    // the scsi engine's next address, read only (derived)
    static constexpr uint32_t kScsiCurrentAddress = 0x1010;
    // port b transmit's byte count, high then low (derived)
    static constexpr uint32_t kSccBTransmitCount = 0x10A4;
    // and its buffer, where the driver fills it (derived)
    static constexpr uint32_t kSccBTransmitBufferOffset = 0x20000;
    // the dma area: 160 KB on a 256 KB boundary, "AMIC Requirement" (SizeMem.a)
    static constexpr uint32_t kDmaAlignment = 256u * 1024u;
    // ethernet transmit: set 0's buffer at $1_4000 in the area, set 1's 2 KB on (AMICEqu.a XMIT_BUFF0, 1)
    static constexpr uint32_t kTransmitBufferOffset = 0x14000;
    static constexpr uint32_t kTransmitBufferBytes = 0x800;
    // ethernet receive: a ring of 256-byte pages (PDMMace.a RecvBuff)
    static constexpr unsigned kReceivePages = 0xC0;
    static constexpr unsigned kReceivePageBytes = 256;
    static constexpr unsigned kReceiveStatusBytes = 8;
    // the floppy's 44 KB buffer, within one 64 KB window (derived)
    static constexpr uint32_t kFloppyBufferOffset = 0x15000;
    static constexpr uint32_t kDataRegisterOffsets[] = {
        kDmaBaseAddress, kDmaBaseAddress + 1, kDmaBaseAddress + 2, kDmaBaseAddress + 3,
        kScsiBaseAddress, kScsiBaseAddress + 1, kScsiBaseAddress + 2, kScsiBaseAddress + 3, kReceiveTail,
        kTransmitCount0, kTransmitCount0 + 1, kTransmitCount1, kTransmitCount1 + 1, kFloppyCount, kFloppyCount + 1,
        kSccBTransmitCount, kSccBTransmitCount + 1};
    static constexpr unsigned kDataRegisters = sizeof kDataRegisterOffsets / sizeof kDataRegisterOffsets[0];

    // --- pseudo via2 enables, offsets from kPseudoVia2Base (DN figure 2-2) ---
    // data b and monitor parameters, written as an rbv's
    static constexpr uint32_t kDataB = 0x00;
    static constexpr uint32_t kMonitorParameters = 0x10;
    static constexpr uint32_t kSlotInterruptEnable = 0x12;
    static constexpr uint32_t kInterruptEnable = 0x13;
    static constexpr uint8_t kEnableSet = 0x80;  // bit 7: 1 sets, 0 clears the bits written as 1
    // the slot interrupt register and the interrupt flag register (DN figure 2-2)
    static constexpr uint32_t kSlotInterrupts = 0x02;
    static constexpr uint32_t kInterruptFlags = 0x03;
    static constexpr uint8_t kSlotVbl = 1u << 6;
    static constexpr uint8_t kSlotLines = 0x7C;  // vbl, slot 3 to slot 0
    // the enables figure 2-2 names: slot bits 6-2; flags bits 6-5 and 3-0
    static constexpr uint8_t kSlotEnableBits = 0x7C, kInterruptEnableBits = 0x6F;
    static constexpr uint8_t kSlotFixedOnes = 0x03;
    static constexpr uint8_t kVia2AnySlot = 1u << 1;
    static constexpr uint8_t kVia2Irq = 1u << 7;
    // the monitor code in the video mode register; bit 7 blanks (DepVideoEqu.a)
    static constexpr uint8_t kMonitorCodeMask = 0x7F;
    // a monitor code's raster (DN table 3-10; codes from SonoraDeclVideo.r)
    struct VideoTiming {
        uint8_t code;
        Hertz dotClock;
        unsigned lineDots, frameLines, imageDots, imageLines;
    };
    static constexpr VideoTiming kVideoTimings[] = {
        {6, 31'334'400, 896, 525, 640, 480},   // 13-inch rgb, 66.62 hz
        {2, 15'667'200, 640, 407, 512, 384},   // 12-inch rgb, 60.15 hz
        {10, 17'234'000, 704, 407, 560, 384},  // 12-inch rgb at 560 dots
        {11, 25'175'000, 800, 525, 640, 480},  // vga, 59.94 hz
        {1, 57'283'200, 832, 918, 640, 870},   // portrait, 75.00 hz
        {9, 57'283'200, 1152, 667, 832, 624},  // 16-inch rgb, 74.55 hz
    };
    // any other code stops all syncs, as $9F does (PDM ERS 3.2)
    static constexpr uint8_t kDefinedMonitorCodes[] = {1, 2, 6, 9, 10, 11, 13};
    // the mode register's blanking bit, 1 blanks (DepVideoEqu.a SonoraVidBlnkBit)
    static constexpr uint8_t kVideoBlank = 0x80;
    // a9-a12 (a via's register select) are not decoded: apple's Rv2IER is $1C13
    static constexpr uint32_t kPseudoVia2Select = 0x01FF;
    // control/status bits (AMICEqu.a)
    static constexpr uint8_t kDmaReset = 1u << 0;   // DMARST, soft reset
    static constexpr uint8_t kDmaRun = 1u << 1;     // DMARUN
    static constexpr uint8_t kDmaInterruptEnable = 1u << 3;
    static constexpr uint8_t kDmaOverrun = 1u << 6;  // OVRRUN, ethernet receive; DMADIR elsewhere
    static constexpr uint8_t kDmaInterruptFlag = 1u << 7;
    // ethernet transmit: "if = 1, reg buffer is 'empty', set is available" (SET0, SET1)
    static constexpr uint8_t kTransmitSetEmpty[2] = {1u << 5, 1u << 6};

    // --- interrupt control, offset 0 of kInterruptBase (AMICEqu.a) ---
    // bits 0-5 read the sources, as the rom's level table at $4031_0740 decodes them
    enum Source : unsigned { kVia1 = 0, kVia2 = 1, kScc = 2, kEthernet = 3, kDma = 4, kNmi = 5, kSources = 6 };
    static constexpr uint32_t kInterruptControl = 0x0;  // AMIC_INT_CTL
    static constexpr uint8_t kSourceBits = (1u << kSources) - 1;
    static constexpr uint8_t kMaceEnable = 1u << 3;     // MACEIE, written; ENETIRQ when read
    static constexpr uint8_t kInterruptMode = 1u << 6;  // INTMODE: interrupt on change
    static constexpr uint8_t kCpuInterrupt = 1u << 7;   // CPUINT: written 1, clears the 601's interrupt

    // called with what was reached and is not built
    using NotBuilt = std::function<void(const std::string& what)>;
    explicit Amic(NotBuilt notBuilt) : notBuilt_(std::move(notBuilt)) {}

    // the 601's INT input
    void onCpuInterrupt(std::function<void(bool)> out) { cpuInterruptOut_ = std::move(out); }
    bool cpuInterrupt() const { return cpuInterrupt_; }

    // a source's line into the amic (asserted or not)
    void setSource(Source s, bool asserted) {
        const uint8_t before = sources();
        lines_ = asserted ? uint8_t(lines_ | (1u << s)) : uint8_t(lines_ & ~(1u << s));
        if (sources() != before) sourcesChanged();
    }
    uint8_t sources() const {
        uint8_t s = lines_;
        if (!(interruptControl_ & kMaceEnable)) s &= uint8_t(~(1u << kEthernet));
        return s;
    }
    uint8_t interruptControl() const { return interruptControl_; }

    // a channel's engine ends a transfer: its interrupt flag (and an ethernet overrun)
    void raiseChannelFlag(unsigned channel, bool overrun = false) {
        status_[channel] |= kDmaInterruptFlag;
        if (overrun && channel == kEthernetReceive) status_[channel] |= kDmaOverrun;
        updateDmaSource();
    }
    // sound output's request: a buffer played, with an enable set (derived)
    bool soundOutputInterrupt() const {
        return (soundStatus_ & kSoundPlayedBits) && (soundStatus_ & kSoundStatusEnables);
    }
    // sound input's request: a flag with its enable
    bool soundInputInterrupt() const {
        return soundInputStatus_ & kSoundInputFlags & uint8_t(soundInputStatus_ << kSoundInputEnableShift);
    }
    // ISR1:ISR0: each channel's interrupt flag at its bit, sound output at hwAmicSOUT
    uint16_t interruptStatus() const {
        uint16_t s = soundOutputInterrupt() ? uint16_t(1u << kSoundOutputInterruptBit) : 0;
        if (soundInputInterrupt()) s |= uint16_t(1u << kSoundInputInterruptBit);
        for (unsigned i = 0; i < kChannels; ++i)
            if (kChannelInterruptBit[i] >= 0 && (status_[i] & kDmaInterruptFlag)) s |= uint16_t(1u << kChannelInterruptBit[i]);
        return s;
    }
    // a register software wrote for an engine, as written
    uint8_t dmaRegister(uint32_t offset) const {
        for (unsigned i = 0; i < kDataRegisters; ++i)
            if (kDataRegisterOffsets[i] == offset) return data_[i];
        return 0;
    }
    void setDataRegister(uint32_t offset, uint8_t v) {
        for (unsigned i = 0; i < kDataRegisters; ++i)
            if (kDataRegisterOffsets[i] == offset) data_[i] = v;
    }

    // --- the sound output engine ---
    // the board: time, the oscillator's cycle, and its memory as dma reads it
    using DmaRead = std::function<uint32_t(uint32_t physical)>;
    void attachSound(Scheduler& scheduler, Tick oscillatorCycle, DmaRead read) {
        scheduler_ = &scheduler;
        oscillatorCycle_ = oscillatorCycle;
        dmaRead_ = std::move(read);
    }
    // each frame as the engine fetches it (left in the high half)
    void onSoundFrame(std::function<void(uint32_t)> f) { frameOut_ = std::move(f); }
    // sound input: the codec's frame over [from, to) (left in the high half), and
    // memory as dma writes a frame to it
    using DmaWrite = std::function<void(uint32_t physical, uint32_t frame)>;
    void attachSoundInput(std::function<uint32_t(Tick from, Tick to)> codec, DmaWrite write) {
        codecIn_ = std::move(codec);
        dmaWrite_ = std::move(write);
    }
    bool soundInputRunning() const { return soundInEvent_ != 0; }
    uint8_t soundInputStatus() const { return soundInputStatus_; }
    unsigned long long soundFramesRecorded() const { return framesRecorded_; }
    // the codec's serial frame, one sample period; 0 for a rate not built
    Tick soundFrameTicks() const {
        if (!rateBuilt()) return 0;
        return oscillatorCycle_ * ((soundOutput_ & kSoundRateBits) == kSoundRate44k ? kSoundCyclesPerFrame44k
                                                                                   : kSoundCyclesPerFrame22k);
    }
    // --- the scsi channel: words between the 53C96's fifo and memory under DREQ ---
    // the board pumps it while it runs (each start, and each DREQ)
    void onScsiRun(std::function<void()> f) { scsiRun_ = std::move(f); }
    bool scsiDmaRunning() const { return control_[kScsi] & kDmaRun; }
    bool scsiDmaSends() const { return control_[kScsi] & kScsiDirection; }
    uint32_t scsiBaseAddress() const {
        return uint32_t(data_[4]) << 24 | uint32_t(data_[5]) << 16 | uint32_t(data_[6]) << 8 | data_[7];
    }
    // --- scc port b's transmit channel: bytes from its buffer to the scc as curio's
    // REQB# asks; the board pumps it while it runs
    void onSccTransmitRun(std::function<void()> f) { sccTransmitRun_ = std::move(f); }
    bool sccTransmitRunning() const { return (control_[kSccBTransmit] & kDmaRun) && sccTransmitLeft_ != 0; }
    uint32_t sccTransmitAddress() const { return sccTransmitAddress_; }
    // one byte moved; the last sets the channel's flag
    void advanceSccTransmit() {
        ++sccTransmitAddress_;
        if (sccTransmitLeft_ && --sccTransmitLeft_ == 0) raiseChannelFlag(kSccBTransmit);
    }
    // --- the ethernet transmit channel: a set's bytes from its buffer to mace's
    // fifo, set 0 then set 1; each set's last byte raises the flag (PDMMace.a) ---
    void onEthernetTransmitRun(std::function<void()> f) { ethernetTransmitRun_ = std::move(f); }
    bool ethernetTransmitReady() {
        if (!(control_[kEthernetTransmit] & kDmaRun)) return false;
        if (!transmitStarted_) {
            if (!transmitLoaded_[transmitSet_]) return false;
            beginTransmitSet();
            if (transmitLeft_ == 0) { endTransmitSet(); return false; }
        }
        return transmitLeft_ != 0;
    }
    uint32_t ethernetTransmitAddress() const { return transmitAddress_; }
    uint16_t ethernetTransmitLeft() const { return transmitLeft_; }
    void advanceEthernetTransmit() {
        ++transmitAddress_;
        if (transmitLeft_ && --transmitLeft_ == 0) endTransmitSet();
    }
    // --- the ethernet receive channel: whole frames into the page ring ---
    bool ethernetReceiveRunning() const { return control_[kEthernetReceive] & kDmaRun; }
    static unsigned receivePagesFor(size_t frameBytes) {
        return unsigned((frameBytes + kReceiveStatusBytes + kReceivePageBytes - 1) / kReceivePageBytes);
    }
    uint32_t receivePageAddress(unsigned page) const {
        return (dmaBase() & ~(kDmaAlignment - 1)) + (page % kReceivePages) * kReceivePageBytes;
    }
    uint8_t receiveHead() const { return receiveHead_; }
    uint8_t receiveTail() const { return dmaRegister(kReceiveTail); }
    // the head may not reach the tail, which would read as an empty ring
    bool receiveRoom(unsigned pages) const {
        const unsigned used = (receiveHead_ + kReceivePages - receiveTail() % kReceivePages) % kReceivePages;
        return pages <= kReceivePages - 1 - used;
    }
    // a frame that did not fit: OVRRUN and the flag, and the channel stops
    void receiveOverrun() {
        control_[kEthernetReceive] = uint8_t(control_[kEthernetReceive] & ~kDmaRun);
        raiseChannelFlag(kEthernetReceive, true);
    }
    // a frame in the ring: the head moves past it and the flag is raised
    void receiveEnded(unsigned pages) {
        receiveHead_ = uint8_t((receiveHead_ + pages) % kReceivePages);
        raiseChannelFlag(kEthernetReceive);
    }

    // --- the floppy channel: bytes between swim iii and its buffer, a count's worth
    // from each start; direction 1 is memory to the chip (AMICEqu.a DMADIR) ---
    static constexpr uint8_t kFloppyDirection = 1u << 6;
    bool floppyDmaReady(bool toChip) const {
        return (control_[kFloppy] & kDmaRun) && floppyLeft_ != 0 &&
               ((control_[kFloppy] & kFloppyDirection) != 0) == toChip;
    }
    uint32_t floppyDmaAddress() const { return floppyAddress_; }
    // one byte moved; the last sets the channel's flag (derived)
    void advanceFloppyDma() {
        ++floppyAddress_;
        if (floppyLeft_ && --floppyLeft_ == 0) raiseChannelFlag(kFloppy);
    }
    // the next physical address the engine moves, from the base at each start
    uint32_t scsiDmaAddress() const { return scsiAddress_; }
    void advanceScsiDma(uint32_t bytes) { scsiAddress_ += bytes; }
    uint32_t dmaBase() const {
        return uint32_t(data_[0]) << 24 | uint32_t(data_[1]) << 16 | uint32_t(data_[2]) << 8 | data_[3];
    }
    uint16_t soundFrames() const { return uint16_t(soundFramesHigh_ << 8 | soundFramesLow_); }
    uint8_t soundOutputStatus() const { return soundStatus_; }
    bool soundRunning() const { return soundEvent_ != 0; }
    // the next frame's byte offset in its buffer, in bits 17-6; 0 when stopped
    uint32_t soundPosition() const {
        return soundRunning() ? (frameIndex_ * kSoundFrameBytes) << kSoundPositionShift : 0;
    }
    // EMMO, the factory tester's pin, active low; bit 0 of the diagnostic register
    void setEmmo(bool level) { emmo_ = level; }
    unsigned long long soundFramesPlayed() const { return framesPlayed_; }

    Device& pseudoVia2() { return pseudoVia2_; }
    Device& interrupts() { return interrupts_; }
    Device& dma() { return dma_; }
    Device& sound() { return sound_; }
    Device& soundLow() { return soundLow_; }
    Device& video() { return video_; }
    Device& diagnostic() { return diagnostic_; }

    void reset() {
        for (auto& v : control_) v = 0;
        for (auto& v : status_) v = 0;
        for (auto& v : data_) v = 0;
        slotEnable_ = enable_ = dataB_ = monitorParameters_ = 0;
        transmitLoaded_[0] = transmitLoaded_[1] = false;
        transmitSet_ = 0;
        transmitStarted_ = false;
        transmitLeft_ = 0;
        receiveHead_ = 0;
        floppyOffset_ = floppyAddress_ = 0;
        floppyLeft_ = 0;
        stopSound();
        stopSoundInput();
        soundOutput_ = soundInput_ = soundStatus_ = soundInputStatus_ = soundFramesHigh_ = soundFramesLow_ = 0;
        framesPlayed_ = framesRecorded_ = 0;
        videoMode_ = videoDepth_ = 0;
        videoSense_ = kSenseDriveMask;  // lines released
        interruptControl_ = 0;
        setCpuInterrupt(false);
        vblCarry_ = false;
        vblCleared_ = 0;
        videoOrigin_ = scheduler_ ? scheduler_->now() : 0;
        updateVia2();
    }

    // a channel's control register as last written (channels as in kChannelControls)
    uint8_t channelControl(unsigned channel) const { return control_[channel]; }
    uint8_t ethernetReceiveControl() const { return control_[2]; }
    uint8_t slotInterruptEnable() const { return slotEnable_; }
    uint8_t interruptEnable() const { return enable_; }
    uint8_t pseudoVia2DataB() const { return dataB_; }
    uint8_t pseudoVia2MonitorParameters() const { return monitorParameters_; }
    uint8_t soundOutputControl() const { return soundOutput_; }
    uint8_t soundInputControl() const { return soundInput_; }
    uint8_t videoMode() const { return videoMode_; }
    uint8_t videoDepth() const { return videoDepth_; }
    uint8_t videoSense() const { return videoSense_; }
    // the timing the monitor code selects; null for a code not built
    const VideoTiming* monitorTiming() const { return videoTiming(); }
    // when the current monitor code's first frame began
    Tick videoStartedAt() const { return videoOrigin_; }
    // the monitor on the video connector
    void connectMonitor(const Monitor& m) { monitor_ = &m; }
    const Monitor& monitor() const { return *monitor_; }

    // --- the pseudo via2's flags (DN figure 2-2) ---
    // the lines into its interrupt flag register; the others are the slot register's
    enum Via2Input : unsigned { kVia2ScsiDrq = 0, kVia2ScsiIrq = 3, kVia2Floppy = 5 };
    void setVia2Input(Via2Input input, bool asserted) {
        via2Inputs_ = asserted ? uint8_t(via2Inputs_ | (1u << input)) : uint8_t(via2Inputs_ & ~(1u << input));
        updateVia2();
    }
    // the board's time, for the video timing
    void attachVideo(Scheduler& scheduler, Hertz masterRate) {
        scheduler_ = &scheduler;
        masterRate_ = masterRate;
        restartVideoTiming();
    }
    // slots $B-$E as bits 2-5; the pds is slot $E (DN figure 2-2)
    static constexpr unsigned kFirstSlot = 0xB, kLastSlot = 0xE, kFirstSlotBit = 2;
    void setSlotInterrupt(unsigned slot, bool asserted) {
        if (slot < kFirstSlot || slot > kLastSlot) return;
        const uint8_t bit = uint8_t(1u << (slot - kFirstSlot + kFirstSlotBit));
        slotAsserted_ = asserted ? uint8_t(slotAsserted_ | bit) : uint8_t(slotAsserted_ & ~bit);
        updateVia2();
    }
    // slot register: bit 6 vbl, low while pending (SonoraDriver.a WaitVSync)
    uint8_t slotInterrupts() const {
        uint8_t v = uint8_t(kSlotFixedOnes | (kSlotLines & ~kSlotVbl & ~slotAsserted_));
        if (!vblPending()) v |= kSlotVbl;
        return v;
    }
    // interrupt flag register: the inputs, any enabled slot, and bit 7 any enabled flag
    uint8_t via2Flags() const {
        uint8_t f = via2Inputs_;
        if (uint8_t(~slotInterrupts()) & slotEnable_ & kSlotLines) f |= kVia2AnySlot;
        if (f & enable_ & uint8_t(~kEnableSet)) f |= kVia2Irq;
        return f;
    }
    bool vblPending() const { return vblCarry_ || vblEdges() > vblCleared_; }
    // the vbl edge count when the vbl was last cleared (instruments)
    uint64_t vblClearedAt() const { return vblCleared_; }
    // vbls since the video timing last started, for a frontend's frame count
    uint64_t verticalBlanks() const { return vblEdges(); }

private:
    // the pseudo via2's flag registers and the enables' reads
    bool pseudoVia2Flags(BusCycle& c, uint32_t address, bool write) {
        if (address == kPseudoVia2Base + kSlotInterrupts) {
            if (!videoTiming() && monitorCodeDefined()) {
                char what[64];
                std::snprintf(what, sizeof what, "the AMIC's video timing for monitor code $%02X",
                              unsigned(videoMode_ & kMonitorCodeMask));
                if (notBuilt_) notBuilt_(what);
            }
            if (write) {
                // a 1 clears its flag ("Clear this interrupt", SonoraDriver.a)
                if (c.data & kSlotVbl) clearVbl();
                updateVia2();
                c.completeWrite();
            } else {
                c.completeRead(slotInterrupts());
            }
            return true;
        }
        // the flags follow their lines; writes change nothing (DN: read only)
        if (write && address == kPseudoVia2Base + kInterruptFlags) {
            c.completeWrite();
            return true;
        }
        if (write) return false;
        // reads: the flags; the enables with bit 7 as the rbv's (0 slot, 1 flags)
        if (address == kPseudoVia2Base + kInterruptFlags) c.completeRead(via2Flags());
        else if (address == kPseudoVia2Base + kSlotInterruptEnable) c.completeRead(slotEnable_ & uint8_t(~kEnableSet));
        else if (address == kPseudoVia2Base + kInterruptEnable) c.completeRead(enable_ | kEnableSet);
        else return false;
        return true;
    }

    // --- video timing: vbl begins as the last image line ends ---
    bool monitorCodeDefined() const {
        for (uint8_t code : kDefinedMonitorCodes)
            if (code == (videoMode_ & kMonitorCodeMask)) return true;
        return false;
    }
    const VideoTiming* videoTiming() const {
        for (const auto& t : kVideoTimings)
            if (t.code == (videoMode_ & kMonitorCodeMask)) return &t;
        return nullptr;
    }
    // vbl edges since the timing started
    uint64_t vblEdges() const {
        const VideoTiming* t = videoTiming();
        if (!t || !scheduler_ || !masterRate_) return 0;
        const Tick now = scheduler_->now();
        if (now < videoOrigin_) return 0;
        const Tick dots = (now - videoOrigin_) * t->dotClock / masterRate_;
        const Tick blank = Tick(t->imageLines) * t->lineDots, frame = Tick(t->frameLines) * t->lineDots;
        return dots < blank ? 0 : uint64_t((dots - blank) / frame) + 1;
    }
    Tick nextVblEdge() const {
        const VideoTiming* t = videoTiming();
        const Tick dot = Tick(t->imageLines) * t->lineDots + Tick(vblEdges()) * t->frameLines * t->lineDots;
        return videoOrigin_ + (dot * masterRate_ + t->dotClock - 1) / t->dotClock;
    }
    // a new monitor code starts a new frame; a pending vbl stays pending
    void restartVideoTiming() {
        vblCarry_ = vblPending();
        videoOrigin_ = scheduler_ ? scheduler_->now() : 0;
        vblCleared_ = 0;
        updateVia2();
    }
    void clearVbl() {
        vblCarry_ = false;
        vblCleared_ = vblEdges();
    }
    // the pseudo via2's irq, the amic's second source
    void updateVia2() {
        setSource(kVia2, (via2Flags() & kVia2Irq) != 0);
        if (vblEvent_ && scheduler_) scheduler_->cancel(vblEvent_);
        vblEvent_ = 0;
        if (scheduler_ && videoTiming() && (slotEnable_ & kSlotVbl) && (enable_ & kVia2AnySlot) && !vblPending())
            vblEvent_ = scheduler_->schedule(nextVblEdge(), [this] {
                vblEvent_ = 0;
                updateVia2();
            }, "AMIC VBL");
    }

    struct Window : Device {
        Amic& amic;
        uint32_t base;
        std::string name_;
        Window(Amic& a, uint32_t b, std::string n) : amic(a), base(b), name_(std::move(n)) {}
        const std::string& name() const override { return name_; }
        void access(BusCycle& c, Address a) override { amic.access(c, base + uint32_t(a)); }
    };

    // a dma register the equates name
    static bool dmaRegisterNamed(uint32_t offset) {
        for (uint32_t r : kChannelControls) if (offset == r) return true;
        for (uint32_t r : kDataRegisterOffsets) if (offset == r) return true;
        return offset == kReceiveHead;
    }

    // a wide access reaches each lane's register; empty lanes read 0
    void dmaLanes(BusCycle& c, uint32_t address, bool write) {
        const uint32_t first = address - kDmaBase;
        if (!dmaRegisterNamed(first)) {
            if (notBuilt_) notBuilt_("an AMIC DMA access whose first byte no register holds");
            if (write) c.completeWrite();
            else c.completeRead(0);
            return;
        }
        uint32_t value = 0;
        for (unsigned i = 0; i < c.size; ++i) {
            const unsigned shift = 8u * (c.size - 1u - i);
            if (!dmaRegisterNamed(first + i)) continue;
            BusCycle lane;
            lane.address = address + i;
            lane.size = 1;
            lane.kind = c.kind;
            lane.data = (uint32_t(c.data) >> shift) & 0xFFu;
            access(lane, address + i);
            if (!write) value |= (uint32_t(lane.data) & 0xFFu) << shift;
        }
        if (write) c.completeWrite();
        else c.completeRead(value);
    }

    // a soft reset reloads the floppy buffer's offset (SonySWIM3.a)
    bool floppyAccess(BusCycle& c, bool write) {
        if (!write) return true;
        const uint8_t v = uint8_t(c.data);
        if (v & kDmaReset) {
            floppyOffset_ = kFloppyBufferOffset;
            floppyLeft_ = 0;
        }
        if ((v & kDmaRun) && !(control_[kFloppy] & kDmaRun)) {
            floppyAddress_ = floppyBufferAddress();
            floppyLeft_ = uint16_t(dmaRegister(kFloppyCount) << 8 | dmaRegister(kFloppyCount + 1));
        }
        return true;
    }
    // the offset over the dma base as it is now (derived)
    uint32_t floppyBufferAddress() const { return (dmaBase() & ~(kDmaAlignment - 1)) | floppyOffset_; }

    // the floppy base's bytes: all four read, the low two written (SonySWIM3AMIC.a)
    bool floppyBaseAccess(BusCycle& c, uint32_t address, bool write) {
        if (c.size != 1 || address < kDmaBase + kFloppyBase || address > kDmaBase + kFloppyBase + 3) return false;
        const unsigned shift = 8u * (3u - (address - kDmaBase - kFloppyBase));
        if (!write) {
            c.completeRead((floppyBufferAddress() >> shift) & 0xFFu);
            return true;
        }
        if (shift >= 16) return false;  // the high bytes are not written by apple's code
        floppyOffset_ = (floppyOffset_ & ~(0xFFu << shift)) | (uint32_t(uint8_t(c.data)) << shift);
        c.completeWrite();
        return true;
    }

    // a soft reset empties both transmit sets
    bool transmitAccess(BusCycle& c, bool write) {
        if (!write) return true;
        const uint8_t v = uint8_t(c.data);
        if (v & kDmaReset) {
            transmitLoaded_[0] = transmitLoaded_[1] = false;
            transmitSet_ = 0;
            transmitStarted_ = false;
        }
        return true;
    }
    // the set under way takes its count and buffer when it starts
    void beginTransmitSet() {
        const uint32_t count = transmitSet_ ? kTransmitCount1 : kTransmitCount0;
        transmitLeft_ = uint16_t(dmaRegister(count) << 8 | dmaRegister(count + 1));
        transmitAddress_ = (dmaBase() & ~(kDmaAlignment - 1)) + kTransmitBufferOffset +
                           transmitSet_ * kTransmitBufferBytes;
        transmitStarted_ = true;
    }
    void endTransmitSet() {
        transmitLoaded_[transmitSet_] = false;
        transmitStarted_ = false;
        transmitSet_ ^= 1u;
        raiseChannelFlag(kEthernetTransmit);
    }

    void setCpuInterrupt(bool on) {
        if (on == cpuInterrupt_) return;
        cpuInterrupt_ = on;
        if (cpuInterruptOut_) cpuInterruptOut_(on);
    }

    // interrupt on change, else the sources or'd (PDM ERS A.3)
    void sourcesChanged() {
        if (interruptControl_ & kInterruptMode) setCpuInterrupt(true);
        else setCpuInterrupt(sources() != 0);
    }

    // DMAIRQ: some channel's flag with its interrupt enabled
    void updateDmaSource() {
        bool any = false;
        for (unsigned i = 0; i < kChannels; ++i)
            if ((status_[i] & kDmaInterruptFlag) && (control_[i] & kDmaInterruptEnable)) any = true;
        if (soundOutputInterrupt() || soundInputInterrupt()) any = true;
        setSource(kDma, any);
    }

    // --- the sound output engine ---
    // buffer 0 then 1, a flag as each empties; run clear stops at once
    void startSound() {
        if (!scheduler_ || !dmaRead_) {
            if (notBuilt_) notBuilt_("the sound DMA on a board that gives it no memory");
            return;
        }
        bufferIndex_ = 0;
        frameIndex_ = 0;
        scheduleFrame();
    }
    void stopSound() {
        if (soundEvent_ && scheduler_) scheduler_->cancel(soundEvent_);
        soundEvent_ = 0;
    }
    bool rateBuilt() const {
        const uint8_t rate = soundOutput_ & kSoundRateBits;
        return rate == kSoundRate44k || rate == kSoundRate22k;
    }
    void scheduleFrame() {
        const unsigned cycles = (soundOutput_ & kSoundRateBits) == kSoundRate44k ? kSoundCyclesPerFrame44k
                                                                                 : kSoundCyclesPerFrame22k;
        soundEvent_ = scheduler_->scheduleAfter(oscillatorCycle_ * cycles, [this] {
            soundEvent_ = 0;
            playFrame();
        }, "sound dma frame");
    }
    void playFrame() {
        const uint16_t frames = soundFrames();
        if (frames == 0 || frames * kSoundFrameBytes > kSoundOutputBuffer[1] - kSoundOutputBuffer[0]) {
            if (notBuilt_) notBuilt_("the sound DMA with a buffer of " + std::to_string(frames) + " frames");
            return;
        }
        const uint32_t frame = dmaRead_(dmaBase() + kSoundOutputBuffer[bufferIndex_] + frameIndex_ * kSoundFrameBytes);
        if (frameOut_) frameOut_(frame);
        ++framesPlayed_;
        if (++frameIndex_ == frames) {
            frameIndex_ = 0;
            soundStatus_ |= kSoundBufferPlayed[bufferIndex_];
            bufferIndex_ ^= 1;
            updateDmaSource();
        }
        scheduleFrame();
    }

    // --- the sound input engine ---
    // buffer 0 then 1 at output's rate; overflow if the other's flag is set
    void startSoundInput() {
        if (!scheduler_ || !codecIn_ || !dmaWrite_) {
            if (notBuilt_) notBuilt_("sound input on a board that gives it no codec or memory");
            return;
        }
        inBufferIndex_ = 0;
        inFrameIndex_ = 0;
        scheduleInputFrame();
    }
    void stopSoundInput() {
        if (soundInEvent_ && scheduler_) scheduler_->cancel(soundInEvent_);
        soundInEvent_ = 0;
    }
    void scheduleInputFrame() {
        const Tick period = soundFrameTicks();
        soundInEvent_ = scheduler_->scheduleAfter(period, [this, period] {
            soundInEvent_ = 0;
            recordFrame(period);
        }, "sound input dma frame");
    }
    void recordFrame(Tick period) {
        const uint16_t frames = soundFrames();
        if (frames == 0 || frames * kSoundFrameBytes > kSoundInputBuffer[1] - kSoundInputBuffer[0]) {
            if (notBuilt_) notBuilt_("sound input with a buffer of " + std::to_string(frames) + " frames");
            return;
        }
        const Tick now = scheduler_->now();
        dmaWrite_(dmaBase() + kSoundInputBuffer[inBufferIndex_] + inFrameIndex_ * kSoundFrameBytes,
                  codecIn_(now - period, now));
        ++framesRecorded_;
        if (++inFrameIndex_ == frames) {
            inFrameIndex_ = 0;
            if (soundInputStatus_ & kSoundInputFilled[inBufferIndex_ ^ 1]) soundInputStatus_ |= kSoundInputOverflow;
            soundInputStatus_ |= kSoundInputFilled[inBufferIndex_];
            inBufferIndex_ ^= 1;
            updateDmaSource();
        }
        scheduleInputFrame();
    }

    // the sound registers; false for one not built
    bool soundAccess(BusCycle& c, uint32_t offset, bool write) {
        const uint8_t v = uint8_t(c.data);
        uint8_t* plain = offset == kSoundFrames ? &soundFramesHigh_
                         : offset == kSoundFrames + 1 ? &soundFramesLow_
                         : offset == kSoundInputControl ? &soundInput_
                                                        : nullptr;
        if (plain) {
            // read back as written (the driver compares them)
            if (!write) {
                c.completeRead(*plain);
                return true;
            }
            if (offset == kSoundInputControl) {
                const bool was = soundInput_ & kSoundInputRun, now = v & kSoundInputRun;
                if (now && !rateBuilt()) return false;
                soundInput_ = v;
                if (now && !was) startSoundInput();
                if (!now && was) stopSoundInput();
                c.completeWrite();
                return true;
            }
            *plain = v;
            c.completeWrite();
            return true;
        }
        if (!write && offset >= kSoundPosition && offset < kSoundPosition + 3) {
            c.completeRead(uint8_t(soundPosition() >> (8 * (kSoundPosition + 2 - offset))));
            return true;
        }
        if (offset == kSoundOutputControl) {
            if (!write) {
                c.completeRead(soundOutput_);
                return true;
            }
            const bool wasRunning = soundOutput_ & kSoundRun;
            soundOutput_ = v;
            if ((v & kSoundRun) && !rateBuilt()) return false;
            if ((v & kSoundRun) && !wasRunning) startSound();
            if (!(v & kSoundRun) && wasRunning) stopSound();
            c.completeWrite();
            return true;
        }
        if (offset == kSoundOutputStatus) {
            if (write) {
                soundStatus_ = uint8_t((soundStatus_ & ~v & kSoundStatusFlags) | (v & ~kSoundStatusFlags));
                updateDmaSource();
                c.completeWrite();
            } else {
                c.completeRead(soundStatus_);
            }
            return true;
        }
        if (offset == kSoundInputStatus) {
            // the four flags cleared by writing 1, the enables as written
            if (write) {
                soundInputStatus_ = uint8_t((soundInputStatus_ & ~v & kSoundInputFlags) | (v & ~kSoundInputFlags));
                updateDmaSource();
                c.completeWrite();
            } else {
                c.completeRead(soundInputStatus_);
            }
            return true;
        }
        return false;
    }

    void access(BusCycle& c, uint32_t address) {
        if (c.kind == AccessKind::InterruptAck) return;
        const bool write = c.kind == AccessKind::Write;
        if (address >= kPseudoVia2Base && address < kPseudoVia2Base + kWindowBytes)
            address = kPseudoVia2Base + (address & kPseudoVia2Select);
        if (c.size > 1 && c.size <= 4 && address >= kDmaBase && address < kDmaBase + kDmaBytes) {
            dmaLanes(c, address, write);
            return;
        }
        if (floppyBaseAccess(c, address, write)) return;
        // the dma and scsi bases read back as written (SonySWIM3.a)
        if (c.size == 1 && !write &&
            ((address >= kDmaBase + kDmaBaseAddress && address <= kDmaBase + kDmaBaseAddress + 3) ||
             (address >= kDmaBase + kScsiBaseAddress && address <= kDmaBase + kScsiBaseAddress + 3))) {
            c.completeRead(dmaRegister(address - kDmaBase));
            return;
        }
        // the ring's head is the engine's; the tail reads back as written (PDMMace.a)
        if (c.size == 1 && !write && (address == kDmaBase + kReceiveHead || address == kDmaBase + kReceiveTail)) {
            c.completeRead(address == kDmaBase + kReceiveHead ? receiveHead_ : receiveTail());
            return;
        }
        if (c.size == 1 && !write && address >= kDmaBase + kScsiCurrentAddress &&
            address <= kDmaBase + kScsiCurrentAddress + 3) {
            c.completeRead((scsiAddress_ >> (8u * (3u - (address - kDmaBase - kScsiCurrentAddress)))) & 0xFFu);
            return;
        }
        if (c.size == 1 && address >= kSoundBase + kSoundLowWindow && address < kSoundBase + kSoundWindow + kSoundBytes &&
            soundAccess(c, address - kSoundBase, write))
            return;
        // control/status: flags are the engine's, cleared by writing 1 (PDMMace.a)
        if (c.size == 1) {
            for (unsigned i = 0; i < kChannels; ++i) {
                if (address != kDmaBase + kChannelControls[i]) continue;
                if (i == kEthernetTransmit && !transmitAccess(c, write)) return;
                if (i == kFloppy && !floppyAccess(c, write)) return;
                if (i == kScsi && write) {
                    // the engine holds no bytes past each word it moves: a flush ends at once
                    const uint8_t v = uint8_t(c.data & ~kScsiFlush);
                    const bool starting = (v & kDmaRun) && !(control_[kScsi] & kDmaRun);
                    control_[kScsi] = v;
                    if (starting) scsiAddress_ = scsiBaseAddress();
                    c.completeWrite();
                    if (v & kDmaRun && scsiRun_) scsiRun_();
                    return;
                }
                if (write && (i == kSccATransmit || i == kSccAReceive || i == kSccBReceive) &&
                    (uint8_t(c.data) & kDmaRun)) {
                    if (notBuilt_)
                        notBuilt_(std::string("the AMIC's SCC port ") +
                                  (i == kSccBReceive ? "B receive" : i == kSccATransmit ? "A transmit" : "A receive") +
                                  " DMA");
                    c.completeWrite();
                    return;
                }
                if (write && i == kSccBTransmit) {
                    // a start takes the count and the buffer; a reset ends the transfer
                    const uint8_t v = uint8_t(c.data);
                    if (v & kDmaReset) sccTransmitLeft_ = 0;
                    if ((v & kDmaRun) && !(control_[i] & kDmaRun)) {
                        sccTransmitAddress_ = (dmaBase() & ~(kDmaAlignment - 1)) + kSccBTransmitBufferOffset;
                        sccTransmitLeft_ = uint16_t(dmaRegister(kSccBTransmitCount) << 8 |
                                                    dmaRegister(kSccBTransmitCount + 1));
                    }
                }
                const uint8_t status = i == kEthernetReceive ? uint8_t(kDmaInterruptFlag | kDmaOverrun)
                                                             : kDmaInterruptFlag;
                if (write) {
                    const uint8_t v = uint8_t(c.data);
                    control_[i] = uint8_t(v & ~status);
                    // the floppy's soft reset reads 0 (SonySWIM3AMIC.a; derived)
                    if (i == kFloppy) control_[i] = uint8_t(control_[i] & ~kDmaReset);
                    status_[i] &= uint8_t(~(v & status));
                    if (v & kDmaReset) status_[i] = 0;
                    // a soft reset puts the ring's head and tail back at page 0 (derived)
                    if (i == kEthernetReceive && (v & kDmaReset)) {
                        receiveHead_ = 0;
                        setDataRegister(kReceiveTail, 0);
                    }
                    updateDmaSource();
                    c.completeWrite();
                    if (i == kSccBTransmit && sccTransmitRunning() && sccTransmitRun_) sccTransmitRun_();
                    if (i == kEthernetTransmit && (v & kDmaRun) && ethernetTransmitRun_) ethernetTransmitRun_();
                } else {
                    uint8_t v = uint8_t(control_[i] | status_[i]);
                    if (i == kEthernetTransmit)
                        for (unsigned s = 0; s < 2; ++s)
                            if (!transmitLoaded_[s]) v = uint8_t(v | kTransmitSetEmpty[s]);
                    c.completeRead(v);
                }
                return;
            }
            if (!write && (address == kInterruptBase + kInterruptStatus0 || address == kInterruptBase + kInterruptStatus1)) {
                const uint16_t s = interruptStatus();
                c.completeRead(address == kInterruptBase + kInterruptStatus0 ? uint8_t(s) : uint8_t(s >> 8));
                return;
            }
        }
        if (c.size == 1 && address == kInterruptBase + kInterruptControl) {
            if (write) {
                const uint8_t before = sources();
                interruptControl_ = uint8_t(c.data) & uint8_t(kMaceEnable | kInterruptMode | kCpuInterrupt);
                if (c.data & kCpuInterrupt) setCpuInterrupt(false);
                if (sources() != before || !(interruptControl_ & kInterruptMode)) sourcesChanged();
                c.completeWrite();
            } else {
                // bit 7 reads the cpu interrupt, bit 6 the mode as written (PDM ERS A.3)
                c.completeRead((interruptControl_ & kInterruptMode) | (cpuInterrupt_ ? kCpuInterrupt : 0u) | sources());
            }
            return;
        }
        if (c.size == 1 && pseudoVia2Flags(c, address, write)) return;
        // the diagnostic register: bit 0 the EMMO pin's level; bits 7-1 unsourced, read 0
        if (c.size == 1 && !write && address == kDiagnosticBase) {
            c.completeRead(emmo_ ? 1u : 0u);
            return;
        }
        // the sense lines as the monitor leaves them, beside the drive bits; bits 7 and 3 read 0
        if (c.size == 1 && !write && address == kVideoBase + kVideoSense) {
            const uint8_t released = uint8_t(videoSense_ & kSenseDriveMask);
            c.completeRead(uint32_t(monitor_->levels(released) << kSenseReadShift) | released);
            return;
        }
        // video mode and depth read back what was written
        if (c.size == 1 && (address == kVideoBase + kVideoMode || address == kVideoBase + kVideoDepth)) {
            uint8_t& r = address == kVideoBase + kVideoMode ? videoMode_ : videoDepth_;
            if (write) {
                const uint8_t code = uint8_t(videoMode_ & kMonitorCodeMask);
                r = uint8_t(c.data);
                if ((videoMode_ & kMonitorCodeMask) != code) restartVideoTiming();
                c.completeWrite();
            } else {
                c.completeRead(r);
            }
            return;
        }
        if (write && c.size == 1) {
            if (address == kVideoBase + kVideoSense) {
                videoSense_ = uint8_t(c.data);
                c.completeWrite();
                return;
            }
            for (unsigned i = 0; i < kDataRegisters; ++i) {
                if (address != kDmaBase + kDataRegisterOffsets[i]) continue;
                data_[i] = uint8_t(c.data);
                // the high count byte, written last (PDMMace.a), loads its set
                if (address == kDmaBase + kTransmitCount0) transmitLoaded_[0] = true;
                if (address == kDmaBase + kTransmitCount1) transmitLoaded_[1] = true;
                c.completeWrite();
                if ((address == kDmaBase + kTransmitCount0 || address == kDmaBase + kTransmitCount1) &&
                    (control_[kEthernetTransmit] & kDmaRun) && ethernetTransmitRun_)
                    ethernetTransmitRun_();
                return;
            }
            // data b, monitor parameters: kept; their effect is unsourced
            if (address == kPseudoVia2Base + kDataB || address == kPseudoVia2Base + kMonitorParameters) {
                (address == kPseudoVia2Base + kDataB ? dataB_ : monitorParameters_) = uint8_t(c.data);
                c.completeWrite();
                return;
            }
            // the enables take a via's set/clear writes; their reads are unsourced
            uint8_t* enable = address == kPseudoVia2Base + kSlotInterruptEnable ? &slotEnable_
                              : address == kPseudoVia2Base + kInterruptEnable   ? &enable_
                                                                                : nullptr;
            if (enable) {
                // only the bits figure 2-2 names hold an enable; the ones it shows as 0 read 0
                const uint8_t held = enable == &slotEnable_ ? kSlotEnableBits : kInterruptEnableBits;
                const uint8_t bits = uint8_t(c.data) & held;
                *enable = (c.data & kEnableSet) ? uint8_t(*enable | bits) : uint8_t(*enable & ~bits);
                updateVia2();
                c.completeWrite();
                return;
            }
        }
        char what[96];
        std::snprintf(what, sizeof what, "AMIC register $%08X (%s of %u byte%s, $%llX)", unsigned(address),
                      write ? "write" : "read", c.size, c.size == 1 ? "" : "s",
                      static_cast<unsigned long long>(c.data));
        if (notBuilt_) notBuilt_(what);
        if (write) c.completeWrite();
        else c.completeRead(0);  // the machine stops after this instruction
    }

    NotBuilt notBuilt_;
    std::function<void(bool)> cpuInterruptOut_;
    bool cpuInterrupt_ = false;
    uint8_t lines_ = 0, interruptControl_ = 0;
    uint8_t control_[kChannels] = {}, status_[kChannels] = {};
    uint8_t data_[kDataRegisters] = {};
    uint8_t slotEnable_ = 0, enable_ = 0, dataB_ = 0, monitorParameters_ = 0;
    bool transmitLoaded_[2] = {};
    unsigned transmitSet_ = 0;       // the set the engine takes next
    bool transmitStarted_ = false;   // its count and address taken
    uint32_t transmitAddress_ = 0;
    uint16_t transmitLeft_ = 0;
    std::function<void()> ethernetTransmitRun_;
    uint8_t receiveHead_ = 0;        // the next page the engine fills
    uint32_t floppyOffset_ = 0, floppyAddress_ = 0;
    uint16_t floppyLeft_ = 0;
    uint8_t soundOutput_ = 0, soundInput_ = 0, soundStatus_ = 0, soundInputStatus_ = 0;
    uint8_t soundFramesHigh_ = 0, soundFramesLow_ = 0;
    Scheduler* scheduler_ = nullptr;
    Tick oscillatorCycle_ = 0;
    DmaRead dmaRead_;
    std::function<void(uint32_t)> frameOut_;
    std::function<void()> scsiRun_, sccTransmitRun_;
    uint32_t sccTransmitAddress_ = 0;
    uint16_t sccTransmitLeft_ = 0;
    uint32_t scsiAddress_ = 0;
    Scheduler::Handle soundEvent_ = 0;
    unsigned bufferIndex_ = 0, frameIndex_ = 0;
    unsigned long long framesPlayed_ = 0;
    std::function<uint32_t(Tick, Tick)> codecIn_;
    DmaWrite dmaWrite_;
    Scheduler::Handle soundInEvent_ = 0;
    unsigned inBufferIndex_ = 0, inFrameIndex_ = 0;
    unsigned long long framesRecorded_ = 0;
    uint8_t videoMode_ = 0, videoDepth_ = 0, videoSense_ = kSenseDriveMask;
    const Monitor* monitor_ = &kMonitorNone;
    uint8_t via2Inputs_ = 0;
    uint8_t slotAsserted_ = 0;  // slot pins asserted, as slot register bits
    Hertz masterRate_ = 0;
    Tick videoOrigin_ = 0;
    uint64_t vblCleared_ = 0;
    bool vblCarry_ = false;
    Scheduler::Handle vblEvent_ = 0;
    Window pseudoVia2_{*this, kPseudoVia2Base, "AMIC (pseudo VIA2)"};
    Window interrupts_{*this, kInterruptBase, "AMIC (interrupts)"};
    Window dma_{*this, kDmaBase, "AMIC (DMA)"};
    Window soundLow_{*this, kSoundBase + kSoundLowWindow, "AMIC (sound)"};
    Window sound_{*this, kSoundBase + kSoundWindow, "AMIC (sound)"};
    Window video_{*this, kVideoBase, "AMIC (video)"};
    Window diagnostic_{*this, kDiagnosticBase, "AMIC (diagnostic)"};
    bool emmo_ = true;
};

}  // namespace happymac
