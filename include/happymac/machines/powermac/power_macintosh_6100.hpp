// power_macintosh_6100.hpp - the power macintosh 6100 (pdm)
// references: Power Macintosh Computers Developer Note (1994, "DN") ch. 2; PowerPC 601 User's Manual; Apple's ROM source (UniversalTables.a InfoPDM, HMCDecoderTable, VIA1InitPDM; UniversalEqu.a; AMICEqu.a)

#pragma once

#include <algorithm>
#include <cstring>
#include <array>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "happymac/core/log.hpp"
#include "happymac/core/memory.hpp"
#include "happymac/core/rom_image.hpp"
#include "happymac/core/scheduler.hpp"
#include "happymac/cpu/ppc/ppc601.hpp"
#include "happymac/devices/adb/adb.hpp"
#include "happymac/devices/adb/adb_wire.hpp"
#include "happymac/devices/adb/egret.hpp"
#include "happymac/devices/controllers/amic.hpp"
#include "happymac/devices/controllers/hmc.hpp"
#include "happymac/devices/expansion/bart.hpp"
#include "happymac/devices/expansion/nubus_slots.hpp"
#include "happymac/devices/floppy/floppy_drive.hpp"
#include "happymac/devices/floppy/swim3.hpp"
#include "happymac/devices/network/mace.hpp"
#include "happymac/devices/power/power_supply.hpp"
#include "happymac/devices/scsi/ncr53c96.hpp"
#include "happymac/devices/scsi/scsi_bus.hpp"
#include "happymac/devices/serial/scc.hpp"
#include "happymac/devices/video/ariel.hpp"
#include "happymac/devices/sound/awacs.hpp"
#include "happymac/devices/system/via.hpp"
#include "happymac/machines/machine.hpp"

namespace happymac {

// a 601 at 60 MHz on a 30 MHz bus, with the hmc, amic, curio, swim iii,
// awacs, ariel ii, bart and cuda (DN ch. 2)
class PowerMacintosh6100 {
public:
    // --- the physical map (DN table 2-5) ---
    static constexpr uint32_t kRomBase = 0x40000000;
    static constexpr uint32_t kRomAlias = 0xFF000000;
    static constexpr size_t kRomBytes = 4u * 1024u * 1024u;
    // the first 8 MB are soldered to the board (DN ch. 2)
    static constexpr size_t kSolderedRamBytes = 8u * 1024u * 1024u;
    // a pair of 72-pin simms, banked side by side (DN ch. 4)
    struct Simms {
        size_t simmBytes = 0;  // 0: no simms
        bool twoBanks = false;  // a double-sided simm
    };

    // --- i/o, from the rom source's HMCDecoderTable ---
    static constexpr uint32_t kVia1Base = 0x50F00000;
    static constexpr uint32_t kVia1Bytes = 0x2000;
    static constexpr uint32_t kSccBase = 0x50F04000;
    static constexpr uint32_t kSccBData = 0x4;  // bData (HardwareEqu.a)
    static constexpr uint32_t kMaceBase = 0x50F0A000;
    // the ethernet address prom (PDMMaceEqu.a AddrPROM)
    static constexpr uint32_t kEthernetPromBase = 0x50F08000;
    static constexpr uint32_t kScsiBase = 0x50F10000;
    static constexpr uint32_t kAwacsBase = Awacs::kBase;
    // the codec's input pins with both jacks empty (051-0333 sheet 19)
    static constexpr uint8_t kAwacsInputPins = 0b1000;
    // the amic's EMMO pin, pulled up with no tester (051-0333 sheets 12, 21)
    static constexpr bool kEmmoLevel = true;
    // the amic's undecoded-address error: 40 us, 1 / 25,000 s (DN "Memory Management")
    static constexpr Tick kAddressErrorHz = 25'000;
    static constexpr uint32_t kSwim3Base = 0x50F16000;
    static constexpr unsigned kSwim3RegisterShift = 9;  // A9 up
    static constexpr uint32_t kVdacBase = 0x50F24000;
    static constexpr uint32_t kHmcBase = 0x50F40000;
    // the cpu id: $A55A, pdm's $30, model 000 (DN table 1-5)
    static constexpr uint32_t kCpuIdRegister = 0x5FFFFFFC;
    static constexpr uint32_t kCpuId = 0xA55A3010;

    // --- clocks (DN tables 2-2, 2-3) ---
    static constexpr Hertz kCpuClock = 60'000'000;
    static constexpr Hertz kBusClock = 30'000'000;
    static constexpr Hertz kIoClock = 31'334'400;
    // the i/o oscillator halved twice: c16m, then c8m (051-0333 sheet 11)
    static constexpr Hertz kSccClock = kIoClock / 2;
    static constexpr Hertz kRtcClock = kIoClock / 4;
    // the scc's rtxc, as the rom's serial driver divides it
    static constexpr Hertz kSccRtxcClock = rate::kScc;
    // 20MhzClk: mace's xtal and curio's SCSICLK (sheets 11, 13)
    static constexpr Hertz kEthernetClock = 20'000'000;
    // the vias' clock: the i/o clock over 40 (derived, 783.36 kHz as every mac)
    static constexpr Hertz kViaClock = kIoClock / 40;
    static constexpr Hertz kCudaClock = Egret::kFastHz;

    // cuda's link through VIA1 PB3-PB5 (VIA1InitPDM)
    enum Via1PortB : unsigned { kTreq = 3, kByteAck = 4, kTip = 5 };
    // cuda's own pins, as the quadra 840av's
    enum CudaPortA : unsigned {
        kCudaShutdownEnable = 0, kCudaPowerKey = 2, kCudaPa4 = 4, kCudaAdbIn = 6, kCudaAdbOut = 7,
    };
    enum CudaPortB : unsigned {
        kCudaPowerSense = 0, kCudaTreq = 1, kCudaByteAck = 2, kCudaTip = 3,
        kCudaViaClock = 4, kCudaViaData = 5, kCudaIicData = 6, kCudaIicClock = 7,
    };
    // pc2 is CudaNmi*, pc3 the reset (8100 board 051-0333 sheet 16)
    enum CudaPortC : unsigned { kCudaNmi = 2, kCudaReset = 3 };

    PowerMacintosh6100(RomImage rom, std::vector<uint8_t> cudaRom)
        : PowerMacintosh6100(std::move(rom), std::move(cudaRom), Simms{0, false}) {}
    // the simm pair giving ramBytes beside the soldered 8 MB (DN ch. 4)
    static Simms simmsFor(size_t ramBytes) {
        if (ramBytes <= kSolderedRamBytes) return Simms{0, false};
        const size_t simm = (ramBytes - kSolderedRamBytes) / 2;
        return Simms{simm, simm > kLargestBankBytes};
    }
    static constexpr size_t kLargestBankBytes = 16u * 1024u * 1024u;
    PowerMacintosh6100(RomImage rom, std::vector<uint8_t> cudaRom, Simms simms)
        : rom_(std::move(rom)),
          machine_("Power Macintosh 6100", AddressDecoder::Unmapped::BusError),
          romDevice_("ROM", rom_.bytes()),
          cuda_(std::move(cudaRom)) {
        cpuId_.value = kCpuId;
        fitSimms(simms);
        configureClocks();
        configureDecoder();
        configureWiring();
        attachProcessor();
    }

    Machine& machine() { return machine_; }
    Ppc601& cpu() { return cpu_; }
    Ram& ram() { return ram_; }
    Via& via1() { return via1_; }
    Amic& amic() { return amic_; }
    Hmc& hmc() { return hmc_; }
    Awacs& awacs() { return awacs_; }
    Egret& cuda() { return cuda_; }
    AdbWire& adbWire() { return adbWire_; }
    AdbMouse& adbMouse() { return adbMouse_; }
    Scc& scc() { return scc_; }
    Mace& mace() { return mace_; }
    // a unit's own address in its prom
    void setStationAddress(const std::array<uint8_t, 6>& station) {
        ethernetProm_.program(ethernetPromImage(station));
    }
    Ariel& ariel() { return ariel_; }
    ScsiBus& scsiBus() { return scsiBus_; }
    Ncr53c96& scsi() { return scsi_; }

    // --- the nubus adapter card in the pds slot: bart and one short slot, $E (DN ch. 4) ---
    static constexpr unsigned kAdapterSlot = 0xE;
    // cards before power-on; a card brings the adapter with it, an empty adapter is not offered
    void fitSlotCards(const std::vector<NuBusFit>& fits) {
        if (adapterFitted_) {
            for (const NuBusFit& f : fits) cards_.refuse(f.slot);
            return;
        }
        auto& d = machine_.decoder();
        const size_t before = d.rules().size();
        cards_.fit(machine_, fits, kAdapterSlot, 1, [this](unsigned) -> Signal& { return pdsIrqLine_; });
        if (d.rules().size() == before) return;
        adapterFitted_ = true;
        // decoded ahead of the unassigned space: that rule goes back last
        DecodeRule r;
        r.name = "BART (NuBus adapter card)";
        r.significant = ~Address(Bart::kSpan);
        r.match = Bart::kBase;
        r.select = Bart::kSpan;
        r.modes = MapMode::Any;
        r.device = &bart_;
        DecodeRule catchAll = d.rules()[unassignedRule_];
        d.replaceRule(unassignedRule_, r);
        catchAll.name = "unassigned space";
        catchAll.significant = 0;
        catchAll.match = 0;
        catchAll.select = 0xFFFFFFFF;
        catchAll.device = &unassigned_;
        d.addRule(catchAll);
        unassignedRule_ = d.rules().size() - 1;
    }
    NuBusCardSet& slotCards() { return cards_; }
    bool nuBusAdapterFitted() const { return adapterFitted_; }
    Bart& bart() { return bart_; }

    // --- the speaker: awacs's output c, one call a serial frame ---
    void onSpeakerFrame(std::function<void(int16_t, int16_t)> sink) {
        speaker_ = std::move(sink);
        followLoopThrough();
    }
    // the internal cd drive's line out, cabled to awacs's input c (8100 sheet 19, J18)
    void attachCdAudio(Awacs::AnalogInput cd) {
        awacs_.attachCdInput(std::move(cd));
        followLoopThrough();
    }

    // --- the built-in video's picture ---
    // dram from the hmc's video origin, through ariel's clut (VideoInfoPDM)
    static constexpr unsigned kDepthBits[] = {1, 2, 4, 8, 16};
    // $RRGGBB per pixel; false when the monitor code or depth is not built
    bool screen(std::vector<uint32_t>& rgb, unsigned& width, unsigned& height) const {
        const Amic::VideoTiming* t = amic_.monitorTiming();
        const unsigned depthCode = amic_.videoDepth();
        if (!t || depthCode >= std::size(kDepthBits)) return false;
        width = t->imageDots;
        height = t->imageLines;
        rgb.assign(size_t(width) * height, 0);
        if (amic_.videoMode() & Amic::kVideoBlank) return true;
        const unsigned bits = kDepthBits[depthCode];
        const size_t rowBytes = size_t(width) * bits / 8;
        const uint32_t origin = hmc_.videoOrigin();
        const uint8_t* fb = ram_.data() + origin;
        // a monochrome monitor shows the blue gun as grey
        const Monitor& monitor = amic_.monitor();
        if (rowBytes * height > kSolderedRamBytes - origin) return false;
        for (unsigned y = 0; y < height; ++y) {
            const uint8_t* row = fb + y * rowBytes;
            for (unsigned x = 0; x < width; ++x) {
                uint32_t& out = rgb[size_t(y) * width + x];
                if (bits == 16) {
                    const unsigned v = unsigned(row[x * 2]) << 8 | row[x * 2 + 1];
                    out = monitor.shown((ariel_.colour(uint8_t((v >> 10) & 0x1F)) & 0xFF0000) |
                                        (ariel_.colour(uint8_t((v >> 5) & 0x1F)) & 0x00FF00) |
                                        (ariel_.colour(uint8_t(v & 0x1F)) & 0x0000FF));
                    continue;
                }
                const size_t bit = size_t(x) * bits;
                const unsigned p = (row[bit / 8] >> (8 - bits - bit % 8)) & ((1u << bits) - 1);
                out = monitor.shown(ariel_.colour(uint8_t((p << (8 - bits)) | ((1u << (8 - bits)) - 1))));
            }
        }
        return true;
    }
    Swim3& swim3() { return swim3Chip_; }
    FloppyDrive& floppyDrive() { return floppy_; }
    bool supplyOn() const { return supply_.on(); }
    bool heldInReset() const { return heldInReset_; }

    // --- what the user does: the adb keyboard and mouse on cuda's adb ---
    void key(uint8_t transitionCode, bool down) {
        adbKeyboard_.key(static_cast<uint8_t>(transitionCode >> 1), down);
    }
    void moveMouse(int dx, int dy) { adbMouse_.move(dx, dy); }
    void setMouseButton(bool down) { adbMouse_.setButton(down); }
    // the built-in video's frames, by its vbl
    uint64_t frameCount() const { return amic_.verticalBlanks(); }
    // cuda's clock and parameter ram, kept by its battery, put back at reset's release
    void restoreBattery(uint32_t seconds, const uint8_t* pram) {
        pendingSeconds_ = seconds;
        hasPendingSeconds_ = true;
        if (pram) pendingPram_.assign(pram, pram + 256);
    }

    // something not built yet was reached; the machine stops after the instruction
    bool stopped() const { return !stopReason_.empty(); }
    const std::string& stopReason() const { return stopReason_; }

    void powerOn() {
        resetDevices();
        heldInReset_ = true;
        cuda_.reset();
        cuda_.runOn(machine_.scheduler(), machine_.clock().ticksPerCycle(kCudaClock));
        cards_.start();
        keyboardReadyAt_ = machine_.scheduler().now() +
                           Tick(machine_.clock().masterRate() / 1000u * kBatteryBeforeKeyMs);
    }
    // cuda's cold start is long over when the power key is pressed
    static constexpr unsigned kBatteryBeforeKeyMs = 500;

    // the interrupt switch on the rear (S3): it grounds CudaNmi* while held
    void interruptSwitch(bool down) { nmiLine_.driveTristate(nmiSwitchDriver_, false, down); }

    void powerKey(bool down) {
        const Tick now = machine_.scheduler().now();
        const Tick at = std::max(now, keyboardReadyAt_);
        if (at == now) {
            keyboardPowerLine_.driveTristate(keyboardPowerDriver_, false, down);
            return;
        }
        machine_.scheduler().scheduleAfter(at - now, [this, down] {
            keyboardPowerLine_.driveTristate(keyboardPowerDriver_, false, down);
        }, "power key");
    }

    // up to `instructions`, or idle time while reset is held
    uint64_t run(uint64_t instructions) {
        Scheduler& s = machine_.scheduler();
        uint64_t ran = 0;
        while (ran < instructions && !stopped()) {
            if (heldInReset_) {
                s.runUntil(s.now() + idleTicks_);
                clockRtc();  // the pin runs through reset
                if (s.now() >= idleBudgetEnd_) break;
                continue;
            }
            if (cpu_.state() != Ppc601::State::Running) break;
            // a batch runs to the next event; the 601 may trail queued writes
            batchStart_ = s.now() == schedulerAtFinish_ ? cpuAt_ : s.now();
            batchCycles_ = cpu_.cycles();
            machine_.setProcessorActive(true);
            ran += cpu_.run(instructions - ran, batches_ ? batchLimit() : batchCycles_);
            machine_.setProcessorActive(false);
            cpuAt_ = finishInstruction();
            s.runUntil(cpuAt_);
            schedulerAtFinish_ = s.now();
            clockRtc(cpuAt_);
        }
        return ran;
    }
    // one instruction at a time, and every idle pass run, as an instrument to compare against
    void setInstructionBatches(bool on) {
        batches_ = on;
        cpu_.setIdlePasses(on);
        cuda_.setRunAhead(on);
    }
    // the rtc edge before which the dec cannot request an exception
    Tick decrementerHorizon() {
        const uint64_t edge = rtcEdges_ + cpu_.rtcEdgesBeforeDecrementer();
        if (edge != horizonEdge_) {
            const Tick product = Tick(edge) * machine_.clock().masterRate();
            horizonEdge_ = edge;
            horizonAt_ = (product + kRtcClock - 1) / kRtcClock;
        }
        return horizonAt_;
    }
    // a batch's length: past these, one more batch costs nothing
    static constexpr uint64_t kBatchGapLimit = uint64_t(1) << 62, kBatchCycleLimit = uint64_t(1) << 40;
    // the 601 clock where the batch must stop
    uint64_t batchLimit() {
        const Tick horizon = std::min(machine_.scheduler().nextEventTime(), decrementerHorizon());
        if (horizon <= batchStart_) return batchCycles_;  // one instruction
        // in 64 bits when it fits: a 128-bit division costs more than a batch saves
        const Tick gap = horizon - batchStart_;
        const uint64_t ticks = uint64_t(instructionTicks_);
        const uint64_t wait = gap < Tick(kBatchGapLimit) ? (uint64_t(gap) + ticks - 1) / ticks : kBatchCycleLimit;
        return batchCycles_ + std::min(wait, kBatchCycleLimit);
    }
    // an instruction in a batch reached the board: its time, and the rtc, brought to its start
    void batchSync() {
        if (cpu_.stepsThisRun() == 0) return;  // the first is already current
        const Tick start = instructionStart();
        machine_.scheduler().runUntil(start);
        clockRtc(start);
    }
    Tick instructionStart() const {
        return batchStart_ + Tick(cpu_.stepCycles() - batchCycles_) * instructionTicks_;
    }
    // the just-run instruction's end, stalled for the tenures it waited on
    Tick finishInstruction() {
        const Tick start = instructionStart();
        if (heldUntil_ > start) {
            const uint64_t ticks = uint64_t(heldUntil_ - start), clock = uint64_t(instructionTicks_);
            cpu_.stall((ticks + clock - 1) / clock);
        }
        heldUntil_ = 0;
        return start + Tick(cpu_.cycles() - cpu_.stepCycles()) * instructionTicks_;
    }
    // the 601's rtc pin, from machine time: the edges by the 601's own time
    void clockRtc() { clockRtc(machine_.scheduler().now()); }
    void clockRtc(Tick now) {
        // edge k at ceil(k * rate / rtc), stepped without division
        if (now < nextRtcEdgeAt_) return;
        uint64_t edges = rtcEdges_;
        unsigned stepped = 0;
        while (rtcStepQuotient_ != 0 && now >= nextRtcEdgeAt_ && stepped < kRtcEdgesStepped) {
            ++edges;
            ++stepped;
            rtcEdgeRemainder_ += rtcStepRemainder_;
            rtcEdgeQuotient_ += rtcStepQuotient_;
            if (rtcEdgeRemainder_ >= kRtcClock) {
                rtcEdgeRemainder_ -= kRtcClock;
                ++rtcEdgeQuotient_;
            }
            nextRtcEdgeAt_ = rtcEdgeQuotient_ + (rtcEdgeRemainder_ != 0);
        }
        // the first call, or a long jump: found by division
        if (now >= nextRtcEdgeAt_) edges = seekRtcEdge(now);
        if (edges > rtcEdges_) cpu_.clockRtc(uint32_t(edges - rtcEdges_));
        rtcEdges_ = edges;
    }
    // the edges by `now`, floor(now * rtc / rate), and the next edge's time
    uint64_t seekRtcEdge(Tick now) {
        const uint64_t rate = machine_.clock().masterRate();
        const uint64_t edges = uint64_t(now * kRtcClock / rate);
        const Tick product = Tick(edges + 1) * rate;
        rtcEdgeQuotient_ = product / kRtcClock;
        rtcEdgeRemainder_ = uint64_t(product % kRtcClock);
        rtcStepQuotient_ = rate / kRtcClock;
        rtcStepRemainder_ = rate % kRtcClock;
        nextRtcEdgeAt_ = rtcEdgeQuotient_ + (rtcEdgeRemainder_ != 0);
        return edges;
    }
    // how long run() may wait for cuda to release reset
    void setIdleBudget(Tick until) { idleBudgetEnd_ = until; }

private:
    void resetDevices() {
        via1_.reset(true);
        via1_.reset(false);
        amic_.reset();
        scc_.reset(true);  // curio's Reset* (sheet 13)
        scc_.reset(false);
        mace_.reset(true);
        mace_.reset(false);
        scsi_.reset(true);
        scsi_.reset(false);
        ariel_.reset();
        swim3Chip_.reset(true);
        swim3Chip_.reset(false);
        hmc_.clearRegisters();
        awacs_.clearRegisters();
        // the pds connector's /Reset is nubus /RESET through the adapter
        bart_.clearRegisters();
        cards_.reset();
        unassigned_.timing = false;
    }

    void configureClocks() {
        machine_.clock().addDomain(kCpuClock);
        machine_.clock().addDomain(kBusClock);
        machine_.clock().addDomain(kIoClock);
        machine_.clock().addDomain(kCudaClock);
        machine_.clock().addDomain(Amic::kSoundClock);
        machine_.clock().addDomain(kEthernetClock);
        machine_.clock().addDomain(kSccRtxcClock);
        scsiBus_.useScheduler(machine_.scheduler(),
                              Tick(double(machine_.clock().masterRate()) *
                                   double(ScsiBus::kByteTimeNanoseconds) / 1e9));
        scsiBus_.useClock(machine_.clock());
        unassigned_.limit = machine_.clock().masterRate() / kAddressErrorHz;
        machine_.setBusClockTicks(machine_.clock().ticksPerCycle(kBusClock));
        machine_.setBusWatchdog(Machine::kNoWatchdog);
        machine_.setStallLimit(machine_.clock().masterRate() / 100);  // 10 ms
        // the 601 counts its pipeline's clocks; each is this many ticks
        instructionTicks_ = machine_.clock().ticksPerCycle(kCpuClock);
        // a via1 access waits for and takes a whole phase 2 (R6522 datasheet)
        machine_.setWaitStatesWhereTheyFall(true);
        machine_.setDirectMemory(true);
        machine_.setWaitStates([this](const BusCycle& c) {
            if ((c.address & ~Address(kVia1Bytes - 1)) == kVia1Base) {
                const Tick phase2 = machine_.clock().ticksPerCycle(kViaClock);
                const Tick bus = machine_.clock().ticksPerCycle(kBusClock);
                const Tick wait = phase2 - machine_.scheduler().now() % phase2 + phase2;
                return unsigned((wait + bus - 1) / bus);
            }
            return 0u;
        });
        idleTicks_ = machine_.clock().masterRate() / 1'000'000u;  // 1 us
    }

    void configureDecoder() {
        auto& d = machine_.decoder();
        auto rule = [&](const char* name, Address significant, Address match, Address select,
                        Device* device, unsigned portBytes = 0, Address deviceOffset = 0) {
            DecodeRule r;
            r.name = name;
            r.significant = significant;
            r.match = match;
            r.select = select;
            r.deviceOffset = deviceOffset;
            r.modes = MapMode::Any;
            r.device = device;
            r.portBytes = portBytes;
            d.addRule(r);
        };
        // --- memory ---
        rule("RAM (HMC)", ~Address(Hmc::kDramDecodeBytes - 1), 0, Hmc::kDramDecodeBytes - 1, &dram_);
        // the rom repeats through its block: the rom source's 68k rom base is $4080_0000
        rule("ROM", 0xF0000000, kRomBase, kRomBytes - 1, &romDevice_);
        rule("ROM alias", 0xFF000000, kRomAlias, kRomBytes - 1, &romDevice_);
        // --- i/o ---
        rule("CPU ID", 0xFFFFFFFC, kCpuIdRegister, 0x3, &cpuId_);
        // via1: a register every $200 (DN figure 2-2: IER at $50F0_1C00)
        rule("VIA1", ~Address(kVia1Bytes - 1), kVia1Base, 0x1E00, &via1_, 1);
        rule("AMIC (pseudo VIA2)", 0xFFFFE000, Amic::kPseudoVia2Base, 0x1FFF, &amic_.pseudoVia2());
        rule("AMIC (interrupts)", 0xFFFFE000, Amic::kInterruptBase, 0x1FFF, &amic_.interrupts());
        // the dma registers run from $50F3_1000 past $50F3_2000 (AMICEqu.a)
        rule("AMIC (DMA)", 0xFFFFF000, Amic::kDmaBase, 0x0FFF, &amic_.dma());
        rule("AMIC (DMA, second page)", 0xFFFFF000, Amic::kDmaBase + 0x1000, 0x0FFF, &amic_.dma(), 0,
             0x1000);
        rule("SCC (Curio)", 0xFFFFE000, kSccBase, 0x1FFF, &sccWindow_);
        rule("MACE (Curio)", 0xFFFFE000, kMaceBase, 0x1FFF, &maceWindow_);
        // u6's A0-A4 on A4-A8: a byte every $10, 32 of them (051-0333 sheet 12)
        rule("Ethernet address PROM", 0xFFFFE000, kEthernetPromBase, kEthernetPromSpan - 1, &ethernetProm_, 1);
        rule("SCSI (Curio)", 0xFFFFE000, kScsiBase, 0x1FFF, &scsiWindow_);
        rule("AMIC (sound)", ~(Amic::kSoundLowBytes - 1), Amic::kSoundBase + Amic::kSoundLowWindow,
             Amic::kSoundLowBytes - 1, &amic_.soundLow());
        rule("AMIC (sound)", ~(Amic::kSoundBytes - 1), Amic::kSoundBase + Amic::kSoundWindow, Amic::kSoundBytes - 1,
             &amic_.sound());
        rule("AMIC (video)", 0xFFFFE000, Amic::kVideoBase, 0x1FFF, &amic_.video());
        rule("AMIC (diagnostic)", 0xFFFFE000, Amic::kDiagnosticBase, 0x1FFF, &amic_.diagnostic());
        rule("AWACS", 0xFFFFE000, kAwacsBase, 0x1FFF, &awacs_);
        rule("SWIM III", 0xFFFFE000, kSwim3Base, 0x1FFF, &swim3_);
        rule("Ariel II (VDAC)", 0xFFFFE000, kVdacBase, 0x1FFF, &vdac_);
        rule("HMC", 0xFFFF0000, kHmcBase, 0xFFFF, &hmc_);
        rule("I/O space", 0xF0000000, 0x50000000, 0x0FFFFFFF, &io_);
        unassignedRule_ = d.rules().size();
        rule("unassigned space", 0x00000000, 0x00000000, 0xFFFFFFFF, &unassigned_);
    }

    uint8_t cudaPortLevel(unsigned port) const {
        uint8_t v = 0xFF;
        auto put = [&](unsigned bit, bool level) {
            if (!level) v = static_cast<uint8_t>(v & ~(1u << bit));
        };
        switch (port) {
        case 0:
            put(kCudaAdbIn, adbLine_.level());
            put(kCudaShutdownEnable, pfwLine_.level());
            put(kCudaPowerKey, keyboardPowerLine_.level());
            put(kCudaPa4, false);
            break;
        case 1:
            put(kCudaPowerSense, supply_.on());
            put(kCudaByteAck, byteAckLine_.level());
            put(kCudaTip, tipLine_.level());
            put(kCudaViaClock, shiftClockLine_.level());
            put(kCudaViaData, shiftDataLine_.level());
            put(kCudaIicData, iicDataLine_.level());
            put(kCudaIicClock, iicClockLine_.level());
            break;
        case 2:
            put(kCudaNmi, nmiLine_.level());
            put(kCudaReset, resetLine_.level());
            break;
        }
        return v;
    }

    void cudaDriven(unsigned port, uint8_t driven, uint8_t level) {
        auto out = [&](unsigned bit) { return (driven >> bit) & 1u; };
        auto high = [&](unsigned bit) { return (level >> bit) & 1u; };
        switch (port) {
        case 0:
            adbLine_.drive(adbDriver_, !(out(kCudaAdbOut) && high(kCudaAdbOut)));
            pfwLine_.driveTristate(pfwDriver_, high(kCudaShutdownEnable), out(kCudaShutdownEnable));
            break;
        case 1:
            treqLine_.driveTristate(treqDriver_, high(kCudaTreq), out(kCudaTreq));
            shiftClockLine_.driveTristate(shiftClockDriver_, high(kCudaViaClock), out(kCudaViaClock));
            shiftDataLine_.driveTristate(shiftDataDriver_, high(kCudaViaData), out(kCudaViaData));
            iicDataLine_.driveTristate(iicDataDriver_, high(kCudaIicData), out(kCudaIicData));
            iicClockLine_.driveTristate(iicClockDriver_, high(kCudaIicClock), out(kCudaIicClock));
            break;
        case 2:
            nmiLine_.driveTristate(nmiDriver_, high(kCudaNmi), out(kCudaNmi));
            resetLine_.driveTristate(resetDriver_, high(kCudaReset), out(kCudaReset));
            break;
        }
    }

    void configureWiring() {
        awacs_.setInputPins(kAwacsInputPins);
        amic_.setEmmo(kEmmoLevel);
        // a 13-inch rgb on the video connector, as the other machines start; amic().connectMonitor changes it
        amic_.connectMonitor(kMonitor13InchRgb);
        amic_.attachSound(machine_.scheduler(), machine_.clock().ticksPerCycle(Amic::kSoundClock),
                          [this](uint32_t a) { return dmaRead(a); });
        amic_.attachVideo(machine_.scheduler(), machine_.clock().masterRate());
        awacs_.attachFrameClock(machine_.scheduler(), [this] { return amic_.soundFrameTicks(); });
        // the amic's frames go out through awacs to the speaker
        amic_.onSoundFrame([this](uint32_t frame) { speakerFrame(frame); });
        // awacs's adc frames come back over the same serial link into memory
        amic_.attachSoundInput(
            [this](Tick from, Tick to) {
                const Awacs::Frame f = awacs_.adcFrame(from, to);
                return uint32_t(uint16_t(f.left)) << 16 | uint16_t(f.right);
            },
            [this](uint32_t a, uint32_t frame) {
                if (uint8_t* p = dmaBytes(a, Amic::kSoundFrameBytes, "to"))
                    for (unsigned i = 0; i < Amic::kSoundFrameBytes; ++i) p[i] = uint8_t(frame >> (24 - 8 * i));
            });
        awacs_.onRegisterSent([this] { followLoopThrough(); });
        Egret::Pins pins;
        pins.portLevel = [this](unsigned port) { return cudaPortLevel(port); };
        pins.portDriven = [this](unsigned port, uint8_t driven, uint8_t level) {
            cudaDriven(port, driven, level);
        };
        cuda_.setPins(pins);
        adbDriver_ = adbLine_.addDriver();
        adbLine_.drive(adbDriver_, true);
        treqDriver_ = treqLine_.addDriver();
        shiftClockDriver_ = shiftClockLine_.addDriver();
        shiftDataDriver_ = shiftDataLine_.addDriver();
        // amic pin 13 to cuda pb5, unpulled: keeps its last level (051-0333 sheet 16)
        shiftDataLine_.setUnterminated();
        resetDriver_ = resetLine_.addDriver();
        // CudaNmi*: cuda's pc2 and the switch, the amic's nmi (051-0333 sheet 16)
        nmiDriver_ = nmiLine_.addDriver();
        nmiSwitchDriver_ = nmiLine_.addDriver();
        nmiLine_.driveTristate(nmiDriver_, true, false);
        nmiLine_.driveTristate(nmiSwitchDriver_, true, false);
        nmiLine_.observe([this](bool high) { amic_.setSource(Amic::kNmi, !high); });
        keyboardPowerDriver_ = keyboardPowerLine_.addDriver();
        keyboardPowerLine_.driveTristate(keyboardPowerDriver_, true, false);
        pfwDriver_ = pfwLine_.addDriver();
        pfwLine_.driveTristate(pfwDriver_, true, false);
        // the pull-up is on main +5 V: SHUTDOWN_ENABLE high only with the supply on
        pfwLine_.setIdleLevel(supply_.on());
        supply_.observe([this](bool on) {
            cuda_.inputChanged();  // its power sense pin
            pfwLine_.setIdleLevel(on);
        });
        // a pin cuda read changing first rewinds its run-ahead
        for (Signal* line : {&adbLine_, &pfwLine_, &keyboardPowerLine_, &byteAckLine_, &tipLine_,
                             &shiftClockLine_, &shiftDataLine_, &iicDataLine_, &iicClockLine_, &resetLine_, &nmiLine_})
            line->observe([this](bool) { cuda_.inputChanged(); });
        cuda_.setRunAhead(batches_);
        supply_.attachPowerFailWarning(pfwLine_);
        adbWire_.addDevice(adbKeyboard_);
        adbWire_.addDevice(adbMouse_);
        // cuda's reset line is the 601's HRESET
        resetLine_.observe([this](bool high) {
            if (high && heldInReset_) {
                applyBattery();
                resetDevices();
                cpu_.hardReset();
                heldInReset_ = false;
            } else if (!high && !heldInReset_) {
                heldInReset_ = true;
            }
        });

        // slot $E's interrupt, as the amic's SLOTIRQ2 (051-0333 sheet 12), unless bart gates it off
        const auto slotE = [this] {
            amic_.setSlotInterrupt(kAdapterSlot, !pdsIrqLine_.level() && !bart_.slotEInterruptOff());
        };
        pdsIrqLine_.observe([slotE](bool) { slotE(); });
        bart_.onSlotEGate(slotE);
        bart_.onNuBusReset([this] { cards_.reset(); });

        // VIA1 port A: modem sync, head select, scc wait/request; released high
        for (unsigned bit = 0; bit < 8; ++bit) via1_.attachPortA(bit, portALinesReleased_);
        via1_.attachPortB(kTreq, treqLine_);
        via1_.attachPortB(kByteAck, byteAckLine_);
        via1_.attachPortB(kTip, tipLine_);
        via1_.attachCb1(shiftClockLine_);
        via1_.attachCb2(shiftDataLine_);
        // CA1's 60.15 Hz is the amic's own (DN figure 2-2)
        via1_.attachCa1(sixtyHertzLine_);
        tickSixtyHertz();
        // via1 is the amic's first source; the amic drives INT
        via1_.interruptRequest().observe([this](bool asserted) { amic_.setSource(Amic::kVia1, asserted); });
        // curio's SccIntA* and SccIntB* both go to the amic (sheets 12, 13): one source here
        scc_.attachInterrupt(sccInterrupt_);
        sccInterrupt_.observe([this](bool asserted) { amic_.setSource(Amic::kScc, asserted); });
        // the amic's address line above d/c drives curio's E/N#, the ESCC's extended space
        scc_.enableExtendedAddress();
        scc_.onNotBuilt([this](const std::string& what) { stop(what); });
        // curio's REQB# to the amic's port b transmit channel (derived)
        scc_.attachTransmitRequest(Scc::kChannelB, sccTransmitRequest_);
        sccTransmitRequest_.observe([this](bool level) {
            if (!level) schedulePumpSccTransmit();
        });
        amic_.onSccTransmitRun([this] { schedulePumpSccTransmit(); });
        // pclk is c16m; rtxc a and b the 3.672 MHz
        scc_.attachClock(machine_.scheduler(), machine_.clock(), double(kSccClock), double(kSccRtxcClock),
                         double(kSccRtxcClock));
        // mace's INTR is the amic's ethernet source
        // curio's scsi interrupt: the pseudo via2's bit 3 (DN figure 2-2)
        scsi_.attachClock(machine_.scheduler(), machine_.clock());
        scsi_.attachInterrupt(scsiInterrupt_);
        scsi_.setWordDma(true);  // the rom moves rDMA a word at a time
        // DREQ: the pseudo via2's scsi-a drq flag (figure 2-2), and the amic's scsi channel
        scsi_.attachDmaRequest(scsiDmaRequest_);
        scsiDmaRequest_.observe([this](bool level) {
            amic_.setVia2Input(Amic::kVia2ScsiDrq, level);
            if (level) schedulePumpScsiDma();
        });
        amic_.onScsiRun([this] { schedulePumpScsiDma(); });
        scsiInterrupt_.observe([this](bool asserted) {
            amic_.setVia2Input(Amic::kVia2ScsiIrq, asserted);
        });
        mace_.attachClock(machine_.scheduler(), machine_.clock());
        mace_.onInterruptChange([this] { amic_.setSource(Amic::kEthernet, mace_.interruptRequest()); });
        // swim iii's intreq: the pseudo via2's bit 5 (DN figure 2-2)
        swim3Chip_.attachInterrupt(floppyInterrupt_);
        // the superdrive sets its own speed for each zone; no pwm reaches it
        floppy_.setSelfRegulating(true);
        floppyInterrupt_.observe([this](bool asserted) {
            amic_.setVia2Input(Amic::kVia2Floppy, asserted);
        });
        // its dmareq and dmaack go to the amic's floppy channel (DN ch. 2)
        swim3Chip_.attachDma(
            [this](uint8_t b) {
                if (!amic_.floppyDmaReady(false)) return false;
                uint8_t* p = dmaBytes(amic_.floppyDmaAddress(), 1, "to");
                if (!p) return false;
                *p = b;
                amic_.advanceFloppyDma();
                return true;
            },
            [this](uint8_t& b) {
                if (!amic_.floppyDmaReady(true)) return false;
                const uint8_t* p = dmaBytes(amic_.floppyDmaAddress(), 1, "from");
                if (!p) return false;
                b = *p;
                amic_.advanceFloppyDma();
                return true;
            });
        // a received frame into the ring behind its status (PDMMace.a)
        mace_.attachReceive([this](const std::vector<uint8_t>& frame, const std::array<uint8_t, 4>& status) {
            if (!amic_.ethernetReceiveRunning()) return false;
            const unsigned pages = Amic::receivePagesFor(frame.size());
            if (!amic_.receiveRoom(pages)) {
                amic_.receiveOverrun();
                return false;
            }
            std::vector<uint8_t> image(Amic::kReceiveStatusBytes, 0);
            image[0] = status[1];
            image[1] = status[0];
            image[2] = status[3];
            image[3] = status[2];
            image.insert(image.end(), frame.begin(), frame.end());
            const unsigned first = amic_.receiveHead();
            for (unsigned p = 0; p < pages; ++p) {
                const size_t from = size_t(p) * Amic::kReceivePageBytes;
                const size_t n = std::min<size_t>(Amic::kReceivePageBytes, image.size() - from);
                uint8_t* to = dmaBytes(amic_.receivePageAddress(first + p), unsigned(n), "to");
                if (!to) return false;
                std::memcpy(to, image.data() + from, n);
            }
            amic_.receiveEnded(pages);
            return true;
        });
        // the transmit engine feeds mace's fifo from the set under way
        mace_.attachTransmit([this](uint8_t& v, bool& endOfFrame) {
            if (!amic_.ethernetTransmitReady()) return false;
            const uint8_t* p = dmaBytes(amic_.ethernetTransmitAddress(), 1, "from");
            if (!p) return false;
            v = *p;
            endOfFrame = amic_.ethernetTransmitLeft() == 1;
            amic_.advanceEthernetTransmit();
            return true;
        });
        amic_.onEthernetTransmitRun([this] { mace_.pullTransmit(); });
        amic_.onCpuInterrupt([this](bool on) { cpu_.setExternalInterrupt(on); });
    }

    void attachProcessor() {
        Ppc601::Bus bus;
        bus.read = [this](uint32_t a, unsigned bytes, uint64_t& v) {
            Termination how = Termination::Dtack;
            v = machine_.read(a, bytes, &how);
            return how != Termination::Berr && how != Termination::TransferError;
        };
        bus.write = [this](uint32_t a, unsigned bytes, uint64_t v) {
            const Termination how = machine_.write(a, bytes, BusData(v));
            return how != Termination::Berr && how != Termination::TransferError;
        };
        bus.readPage = [this](uint32_t page) { return romReadPage(page); };
        bus.snoopMemory = [this](uint32_t a, unsigned n) { return memoryBytes(a, n); };
        bus.generation = &machine_.decoder().generation();
        bus.begin = [this](Ppc601::Bus::Transfer t, uint32_t a) { timeTransfer(t, a, true); };
        bus.end = [this](Ppc601::Bus::Transfer t, uint32_t a) { timeTransfer(t, a, false); };
        bus.sync = [this] { batchSync(); };
        // an extended transfer times out in TEA after 40 us (PDM ERS 5.0)
        bus.extendedTransfer = [this](uint32_t, uint32_t, unsigned) {
            Scheduler& s = machine_.scheduler();
            s.runUntil(s.now() + unassigned_.limit);
            heldUntil_ = s.now();
            return false;
        };
        cpu_.attachBus(bus);
    }

    // --- the 601's bus tenures ---
    // memory paced by the hmc; devices see the access between TS and TA (601UM 9.3.3)
public:
    using Transfer = Ppc601::Bus::Transfer;
    void timeTransfer(Transfer t, uint32_t a, bool starting) {
        const bool write = t == Transfer::SingleWrite || t == Transfer::BurstWrite;
        if (write && starting) waitForWriteQueueEntry();
        timeTenure(t, a, starting);
        if (starting) return;
        if (write) queueWrite(machine_.scheduler().now());
        else heldUntil_ = machine_.scheduler().now();
    }

    // --- the 601's write queue (601UM 4.10.1, 7.2.2.2) ---
    // two entries hold writes; the 601 stalls only when both are full
    static constexpr unsigned kWriteQueueEntries = 2;
    void waitForWriteQueueEntry() {
        const Tick at = std::max(instructionStart(), heldUntil_);
        const Tick free = *std::min_element(writeQueueDone_.begin(), writeQueueDone_.end());
        if (free > at) heldUntil_ = free;
    }
    void queueWrite(Tick done) {
        *std::min_element(writeQueueDone_.begin(), writeQueueDone_.end()) = done;
    }

    void timeTenure(Transfer t, uint32_t a, bool starting) {
        Scheduler& s = machine_.scheduler();
        const Tick bus = machine_.clock().ticksPerCycle(kBusClock);
        if (t == Transfer::AddressOnly) {
            if (starting) s.runUntil(s.now() + Tick(Hmc::kAddressOnlyClocks) * bus);
            return;
        }
        const bool burst = t == Transfer::BurstRead || t == Transfer::BurstWrite;
        const bool write = t == Transfer::SingleWrite || t == Transfer::BurstWrite;
        const unsigned laterBeats = burst ? kBurstBeats - 1 : 0;
        unsigned clocks = 0;
        if (a < kRomBase) {
            if (!starting) return;
            refreshUntil(s.now(), bus);
            videoRefillAt(s.now(), bus);
            // ras precharge from the bank's last transaction, then the beats
            Tick& ready =a < hmc_.motherboardBankBytes() ? motherboardBankReady_ : simmBankReady_;
            if (s.now() < ready) s.runUntil(ready);
            clocks = write ? hmc_.dramWriteFirstClocks() + laterBeats * hmc_.dramWriteBeatClocks()
                           : hmc_.dramReadFirstClocks() + laterBeats * hmc_.dramReadBeatClocks();
            s.runUntil(s.now() + Tick(clocks) * bus);
            ready = s.now() + Tick(hmc_.rasPrechargeClocks()) * bus;
            return;
        }
        if ((a & 0xF0000000u) == kRomBase || a >= kRomAlias) {
            if (starting && !write) clocks = hmc_.romFirstClocks() + laterBeats * hmc_.romBeatClocks();
            else if (starting) clocks = kTransferClocks;
        } else {
            clocks = 1;  // transfer start before the device's cycle; acknowledge after
        }
        if (clocks) s.runUntil(s.now() + Tick(clocks) * bus);
    }
    static constexpr unsigned kBurstBeats = 4, kTransferClocks = 2;

private:
    Tick motherboardBankReady_ = 0, simmBankReady_ = 0;
    std::array<Tick, kWriteQueueEntries> writeQueueDone_{};  // when each entry's tenure ends
    Tick heldUntil_ = 0;                                      // the instruction waits on the bus to here
    Tick cpuAt_ = 0, schedulerAtFinish_ = 0;                  // the 601's own time, and the board's then
    Tick nextRefresh_ = 0;

    // refreshes due before a dram transaction (PDM ERS A.1 3.3)
    void refreshUntil(Tick now, Tick bus) {
        const Tick period = Tick(hmc_.refreshPeriodClocks()) * bus;
        if (nextRefresh_ + period < now) nextRefresh_ += (now - nextRefresh_) / period * period;
        while (nextRefresh_ <= now) {
            const Tick start = std::max(nextRefresh_, std::max(motherboardBankReady_, simmBankReady_));
            const Tick end = start + Tick(hmc_.refreshClocks() + hmc_.rasPrechargeClocks()) * bus;
            motherboardBankReady_ = std::max(motherboardBankReady_, end);
            simmBankReady_ = std::max(simmBankReady_, end);
            nextRefresh_ += period;
        }
    }

    // the video refill's 64-byte bursts share the dram (PDM ERS 2.5.2, A.1 3.4)
    static constexpr unsigned kVideoBurstBytes = 64, kVideoBurstBeats = 8;
    void videoRefillAt(Tick now, Tick bus) {
        const Amic::VideoTiming* t = amic_.monitorTiming();
        const unsigned depthCode = amic_.videoDepth();
        const Tick origin = amic_.videoStartedAt();
        if (!t || depthCode >= std::size(kDepthBits) || now < origin) return;
        const uint64_t lineBytes = uint64_t(t->imageDots) * kDepthBits[depthCode] / 8;
        const uint64_t bursts = (lineBytes + kVideoBurstBytes - 1) / kVideoBurstBytes;
        const uint64_t spacing = bursts ? t->imageDots / bursts : 0;  // dots between bursts
        if (!spacing) return;
        const Tick rate = machine_.clock().masterRate(), elapsed = now - origin;
        const uint64_t dots = elapsed / rate * t->dotClock + elapsed % rate * t->dotClock / rate;
        const uint64_t line = dots / t->lineDots % t->frameLines, inLine = dots % t->lineDots;
        if (line >= t->imageLines || inLine >= spacing * bursts) return;
        const uint64_t burstDot = dots - inLine % spacing;
        const Tick start = origin + Tick(burstDot / t->dotClock * rate + burstDot % t->dotClock * rate / t->dotClock);
        const Tick end = start + Tick(hmc_.dramReadFirstClocks() + (kVideoBurstBeats - 1) * hmc_.dramReadBeatClocks()) * bus;
        motherboardBankReady_ = std::max(motherboardBankReady_, end + Tick(hmc_.rasPrechargeClocks()) * bus);
        simmBankReady_ = std::max(simmBankReady_, end);
    }

    // rom pages the 601 may read directly; none while watched
    const uint8_t* romReadPage(uint32_t page) {
        constexpr Address kPageBits = 0xFFF;
        const AddressDecoder& d = machine_.decoder();
        if (page < kRomBase || machine_.observed() || machine_.translating() || d.overlayExitArmed())
            return nullptr;
        for (const DecodeRule& r : d.rules()) {
            if (r.acknowledgeOnly || !(r.modes & d.mode())) continue;
            const Address high = r.significant & ~kPageBits;
            if ((page & high) != (r.match & high)) continue;
            // the first rule that could claim any of the page must take all of it, linearly
            if (r.device != &romDevice_ || (r.significant & kPageBits) || (r.select & kPageBits) != kPageBits ||
                r.portBytes != 0 || r.termination != Termination::Dtack)
                return nullptr;
            const Address offset = r.deviceAddress(page);
            if (offset + kPageBits + 1 > romDevice_.size()) return nullptr;
            return romDevice_.data() + offset;
        }
        return nullptr;
    }

    // CA1's 60.15 Hz: 704 x 370 clocks of C16M
    static constexpr Hertz kSixtyHertzClock = kIoClock / 2;
    static constexpr unsigned kSixtyHertzPulseCycles = 704;
    static constexpr unsigned kSixtyHertzPulsesPerPeriod = 370;
    void tickSixtyHertz() {
        const Tick pulse = machine_.clock().ticksPerCycle(kSixtyHertzClock) * kSixtyHertzPulseCycles;
        sixtyHertzLine_.drive(sixtyHertzDriver_, false);
        machine_.scheduler().scheduleAfter(pulse, [this] { sixtyHertzLine_.drive(sixtyHertzDriver_, true); },
                                           "60.15 Hz end");
        machine_.scheduler().scheduleAfter(pulse * kSixtyHertzPulsesPerPeriod, [this] { tickSixtyHertz(); },
                                           "60.15 Hz");
    }

    // cuda's seconds count at $AB-$AE and its parameter ram, as the 840av's cuda
    void applyBattery() {
        if (hasPendingSeconds_) {
            for (unsigned i = 0; i < 4; ++i)
                cuda_.poke(uint16_t(0xAB + i), uint8_t(pendingSeconds_ >> (24 - 8 * i)));
            hasPendingSeconds_ = false;
        }
        for (size_t i = 0; i < pendingPram_.size(); ++i)
            cuda_.setParameterRam(unsigned(i), pendingPram_[i]);
        pendingPram_.clear();
    }

    void stop(const std::string& what) {
        if (stopReason_.empty()) stopReason_ = what + " is not built";
    }

    // a part reached before it is built: the machine stops, never a guess
    struct NotBuilt : Device {
        PowerMacintosh6100& mac;
        std::string name_;
        NotBuilt(PowerMacintosh6100& m, std::string n) : mac(m), name_(std::move(n)) {}
        const std::string& name() const override { return name_; }
        // not memory: an instrument's read is refused, never a stop
        bool isIo() const override { return true; }
        void access(BusCycle& c, Address a) override {
            if (c.kind == AccessKind::InterruptAck) return;
            char where[96];
            std::snprintf(where, sizeof where, " ($%08X, a %s of %u byte%s)", unsigned(c.address),
                          c.kind == AccessKind::Write ? "write" : "read", c.size,
                          c.size == 1 ? "" : "s");
            (void)a;
            mac.stop(name_ + where);
            if (c.kind == AccessKind::Write) c.completeWrite();
            else c.completeRead(0);
        }
    };

    // a curio part's byte registers, every stride up to span
    struct ByteRegisterWindow : Device {
        PowerMacintosh6100& mac;
        Device& part;
        std::string name_;
        Address span, stride;
        ByteRegisterWindow(PowerMacintosh6100& m, Device& p, std::string n, Address sp, Address st)
            : mac(m), part(p), name_(std::move(n)), span(sp), stride(st) {}
        const std::string& name() const override { return name_; }
        bool isIo() const override { return true; }
        void access(BusCycle& c, Address a) override {
            if (c.kind == AccessKind::InterruptAck) return;
            if (c.size == 1 && a <= span && a % stride == 0) {
                part.access(c, a);
                return;
            }
            char where[128];
            std::snprintf(where, sizeof where, "%s offset $%04X ($%08X, a %s of %u byte%s)", name_.c_str(),
                          unsigned(a), unsigned(c.address), c.kind == AccessKind::Write ? "write" : "read",
                          c.size, c.size == 1 ? "" : "s");
            mac.stop(where);
            if (c.kind == AccessKind::Write) c.completeWrite();
            else c.completeRead(0);
        }
    };

    // an undecoded address: the amic's TEA after 40 us (DN "Memory Management")
    struct AddressErrorTimeout : Device {
        Machine& machine;
        Tick limit;
        Tick started = 0;
        bool timing = false;
        std::string name_ = "unassigned space (AMIC timeout)";
        AddressErrorTimeout(Machine& m, Tick t) : machine(m), limit(t) {}
        const std::string& name() const override { return name_; }
        void access(BusCycle& c, Address) override {
            if (c.kind == AccessKind::InterruptAck) return;
            const Tick now = machine.scheduler().now();
            if (!timing) {
                timing = true;
                started = now;
            }
            if (now - started < limit) return;  // held: time passes, other parts run
            timing = false;
            c.termination = Termination::TransferError;
        }
    };

    // a wide read of a byte register repeats it per lane (PDM ERS 4.1.1)
    struct CpuIdRegister : Device {
        std::string name_ = "CPU ID";
        uint32_t value = 0;
        const std::string& name() const override { return name_; }
        void access(BusCycle& c, Address a) override {
            if (c.kind == AccessKind::InterruptAck) return;
            if (c.kind == AccessKind::Write) { c.completeWrite(); return; }
            const uint64_t byte = (value >> (8u * (3u - (a & 3u)))) & 0xFFu;
            uint64_t smeared = 0;
            for (unsigned i = 0; i < c.size && i < 8; ++i) smeared = smeared << 8 | byte;
            c.completeRead(BusData(smeared));
        }
    };

    // an empty chip select: writes vanish, reads float to ones
    struct EmptyByteSelect : Device {
        std::string name_;
        explicit EmptyByteSelect(std::string n) : name_(std::move(n)) {}
        const std::string& name() const override { return name_; }
        bool isIo() const override { return true; }
        void access(BusCycle& c, Address) override {
            if (c.kind == AccessKind::InterruptAck) return;
            if (c.kind == AccessKind::Write) c.completeWrite();
            else c.completeRead(BusData(~uint64_t(0) >> (64u - 8u * std::min(c.size, 8u))));
        }
    };

    // the hmc's dram decode: soldered bank, then simms at SIZE's boundary
    struct Dram : Device {
        PowerMacintosh6100& mac;
        std::string name_ = "RAM";
        explicit Dram(PowerMacintosh6100& m) : mac(m) {}
        const std::string& name() const override { return name_; }
        // the bank and offset that hold physical address a, or nullptr for an empty bank
        Ram* bankFor(uint32_t a, uint32_t& offset) const {
            if (a < mac.hmc_.motherboardBankBytes()) {
                offset = a;
                return &mac.ram_;
            }
            Ram* bank = mac.simmBank_[mac.hmc_.simmBankFor(a)].get();
            if (bank) offset = uint32_t(a % bank->size());
            return bank;
        }
        bool holdsMemory(Address a, unsigned size) const override {
            uint32_t offset = 0;
            const Ram* bank = bankFor(uint32_t(a), offset);
            return bank && offset + size <= bank->size();
        }
        void access(BusCycle& c, Address a) override {
            if (c.kind == AccessKind::InterruptAck) return;
            uint32_t offset = 0;
            if (Ram* bank = bankFor(uint32_t(a), offset)) bank->access(c, offset);
            else c.termination = Termination::Dtack;
        }
    };

    // a long of memory as a dma engine reads it: no processor wait states
    uint32_t dmaRead(uint32_t a) {
        const uint8_t* p = dmaBytes(a, 4, "from");
        if (!p) return 0;
        return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3];
    }
    // dma's memory, snooped by the 601 first (PDM ERS 4.4.5)
    uint8_t* dmaBytes(uint32_t a, unsigned n, const char* way) {
        uint8_t* p = memoryBytes(a, n);
        if (!p) {
            char what[64];
            std::snprintf(what, sizeof what, "DMA %s $%08X, outside RAM", way, unsigned(a));
            stop(what);
            return nullptr;
        }
        cpu_.snoop(a, n, way[0] == 't');  // "to" memory is a write
        return p;
    }
    // n bytes of memory at a physical address, or nullptr outside ram
    uint8_t* memoryBytes(uint32_t a, unsigned n) {
        if (a >= Hmc::kDramDecodeBytes) return nullptr;
        uint32_t offset = 0;
        Ram* bank = dram_.bankFor(a, offset);
        return bank && offset + n <= bank->size() ? bank->data() + offset : nullptr;
    }

    // the amic's scsi channel: a word per 53C96 request
    bool scsiPumping_ = false, scsiPumpScheduled_ = false;
    // the engine answers DREQ as its own event, never inside the bus's settling
    void schedulePumpScsiDma() {
        if (scsiPumpScheduled_) return;
        scsiPumpScheduled_ = true;
        machine_.scheduler().scheduleAfter(0, [this] {
            scsiPumpScheduled_ = false;
            pumpScsiDma();
        }, "AMIC SCSI DMA");
    }
    void pumpScsiDma() {
        if (scsiPumping_) return;
        scsiPumping_ = true;
        while (amic_.scsiDmaRunning() && scsi_.dmaRequest() && stopReason_.empty()) {
            const uint32_t a = amic_.scsiDmaAddress();
            if (amic_.scsiDmaSends()) {
                const unsigned n = scsi_.transferCount() == 1 ? 1u : 2u;
                const uint8_t* p = dmaBytes(a, n, "from");
                if (!p) break;
                if (n == 2) scsi_.dmaWriteWord(uint16_t(p[0] << 8 | p[1]));
                else scsi_.dmaWrite(p[0]);
                amic_.advanceScsiDma(n);
            } else {
                const unsigned n = scsi_.fifoCount() >= 2 ? 2u : 1u;
                uint8_t* p = dmaBytes(a, n, "to");
                if (!p) break;
                if (n == 2) {
                    const uint16_t w = scsi_.dmaReadWord();
                    p[0] = uint8_t(w >> 8);
                    p[1] = uint8_t(w);
                } else {
                    p[0] = scsi_.dmaRead();
                }
                amic_.advanceScsiDma(n);
            }
        }
        scsiPumping_ = false;
    }

    // the amic's scc port b transmit channel: a byte each time REQB# asks
    bool sccPumpScheduled_ = false;
    void schedulePumpSccTransmit() {
        if (sccPumpScheduled_) return;
        sccPumpScheduled_ = true;
        machine_.scheduler().scheduleAfter(0, [this] {
            sccPumpScheduled_ = false;
            while (amic_.sccTransmitRunning() && !sccTransmitRequest_.level() && stopReason_.empty()) {
                const uint8_t* p = dmaBytes(amic_.sccTransmitAddress(), 1, "from");
                if (!p) break;
                BusCycle c;
                c.address = kSccBase + kSccBData;
                c.size = 1;
                c.kind = AccessKind::Write;
                c.data = *p;
                scc_.access(c, kSccBData);
                amic_.advanceSccTransmit();
            }
        }, "AMIC SCC DMA");
    }

    void fitSimms(const Simms& s) {
        if (!s.simmBytes) return;
        const size_t bankBytes = 2 * (s.twoBanks ? s.simmBytes / 2 : s.simmBytes);  // two simms wide
        for (unsigned b = 0; b < (s.twoBanks ? 2u : 1u); ++b)
            simmBank_[b] = std::make_unique<Ram>(b ? "RAM (SIMM bank 1)" : "RAM (SIMM bank 0)", bankBytes);
    }

    RomImage rom_;
    Machine machine_;
    Rom romDevice_;
    Ram ram_{"RAM (logic board)", kSolderedRamBytes};
    std::unique_ptr<Ram> simmBank_[2];  // bank a, bank b (RASA, RASB)
    CpuIdRegister cpuId_;
    std::string stopReason_;
    Amic amic_{[this](const std::string& what) { stop(what); }};
    Hmc hmc_{[this](const std::string& what) { stop(what); }};
    Dram dram_{*this};
    Scc scc_{"SCC (Curio)", 1u};
    // bCtl 0, aCtl 2, bData 4, aData 6 (HardwareEqu.a)
    ByteRegisterWindow sccWindow_{*this, scc_, "SCC (Curio)", 0xA, 0x2};
    // 32 registers 16 bytes apart (PDMMaceEqu.a)
    Mace mace_{"MACE (Curio)"};
    ByteRegisterWindow maceWindow_{*this, mace_, "MACE (Curio)", 0x1F0, 0x10};
    // u6's address prom, bit-reversed, xor $ff (PDMMaceEnet.a); bytes 8-31 read 0
    static constexpr unsigned kEthernetPromBytes = 32;
    static constexpr Address kEthernetPromSpan = kEthernetPromBytes * 0x10;
    static constexpr std::array<uint8_t, 6> kStationAddress = {0x08, 0x00, 0x07, 0x00, 0x00, 0x01};
    static std::vector<uint8_t> ethernetPromImage(const std::array<uint8_t, 6>& station) {
        auto reverse = [](uint8_t b) {
            uint8_t r = 0;
            for (unsigned i = 0; i < 8; ++i) r = uint8_t((r << 1) | ((b >> i) & 1u));
            return r;
        };
        std::array<uint8_t, kEthernetPromBytes> prom{};
        uint8_t sum = 0;
        for (unsigned i = 0; i < 6; ++i) sum ^= (prom[i] = reverse(station[i]));
        prom[7] = uint8_t(0xFF ^ sum);
        std::vector<uint8_t> image(kEthernetPromSpan);
        for (unsigned k = 0; k < image.size(); ++k) image[k] = prom[k >> 4];
        return image;
    }
    Rom ethernetProm_{"Ethernet address PROM", ethernetPromImage(kStationAddress)};
    Signal& sccInterrupt_ = machine_.addSignal("SCC interrupt", Combine::WiredOr);
    ScsiBus scsiBus_;
    // registers 16 bytes apart (SCSIEqu53c96.a); CLK is 20MhzClk
    Ncr53c96 scsi_{"SCSI (Curio)", scsiBus_, kEthernetClock, 4};
    ByteRegisterWindow scsiRegisters_{*this, scsi_, "SCSI (Curio)", 0xF0, 0x10};
    // +$100 is the 53C96's dma port (SCSIEqu53c96.a rDMA)
    static constexpr Address kScsiDmaPort = 0x100;
    // +$1000 selects a 53CF94 the 6100 lacks (051-0333 sheet 26)
    static constexpr Address kScsi96Offset = 0x1000;
    EmptyByteSelect scsi96Select_{"SCSI 53CF94 select (no chip on the 6100)"};
    struct CurioScsi : Device {
        PowerMacintosh6100& mac;
        std::string name_ = "SCSI (Curio)";
        explicit CurioScsi(PowerMacintosh6100& m) : mac(m) {}
        const std::string& name() const override { return name_; }
        void access(BusCycle& c, Address a) override {
            if (c.kind == AccessKind::InterruptAck) return;
            if (a >= kScsi96Offset) {
                mac.scsi96Select_.access(c, a - kScsi96Offset);
                return;
            }
            if (a != kScsiDmaPort) {
                mac.scsiRegisters_.access(c, a);
                return;
            }
            Ncr53c96& chip = mac.scsi_;
            const bool write = c.kind == AccessKind::Write;
            // what curio does with a dma cycle the chip cannot take is not described
            if (chip.dmaAwaitingTarget() || c.size > 2) {
                char what[96];
                std::snprintf(what, sizeof what, "SCSI (Curio) DMA port, a %s of %u bytes %s",
                              write ? "write" : "read", c.size,
                              c.size > 2 ? "" : "with the target behind");
                mac.stop(what);
                if (write) c.completeWrite();
                else c.completeRead(0);
                return;
            }
            if (write) {
                if (c.size == 2) chip.dmaWriteWord(uint16_t(c.data));
                else chip.dmaWrite(uint8_t(c.data));
                c.completeWrite();
                return;
            }
            c.completeRead(static_cast<BusData>(c.size == 2 ? chip.dmaReadWord() : chip.dmaRead()));
        }
    } scsiWindow_{*this};
    Signal& scsiInterrupt_ = machine_.addSignal("SCSI interrupt", Combine::WiredOr);
    Signal& scsiDmaRequest_ = machine_.addSignal("SCSI DREQ", Combine::Exclusive, false);
    Signal& sccTransmitRequest_ = machine_.addSignal("SCC REQB*", Combine::Exclusive, true);
    Awacs awacs_{[this](const std::string& what) { stop(what); }};
    std::function<void(int16_t, int16_t)> speaker_;
    Tick lastSpeakerFrame_ = 0;
    Scheduler::Handle idleFrame_ = 0;
    void speakerFrame(uint32_t dac) {
        const Tick now = machine_.scheduler().now();
        const Awacs::Frame f = awacs_.speakerFrame(dac, lastSpeakerFrame_, now);
        lastSpeakerFrame_ = now;
        // one speaker, its amplifier fed both channels summed (8100 schematic sheet 19)
        const auto mono = int16_t((int(f.left) + int(f.right)) / 2);
        if (speaker_) speaker_(mono, mono);
    }
    // between dma frames the codec still plays the looped input
    void followLoopThrough() {
        if (idleFrame_ || !speaker_ || !awacs_.loopsThrough() || !awacs_.hasCdInput()) return;
        const Tick period = amic_.soundFrameTicks();
        if (period == 0) return;
        idleFrame_ = machine_.scheduler().scheduleAfter(period, [this] {
            idleFrame_ = 0;
            if (!awacs_.loopsThrough()) return;
            if (!amic_.soundRunning()) speakerFrame(0);
            followLoopThrough();
        }, "AWACS frame");
    }
    // one manual-inject superdrive with one /ENBL (DN table 3-7); enable2 reaches nothing
    FloppyDrive floppy_{"internal floppy drive", true, true, true};
    FloppyDrive noSecondFloppy_{"no second floppy drive", false, true};
    // sixteen registers $200 apart ("register spacing $200", SonySWIM3.a)
    Swim3 swim3Chip_{"SWIM III", machine_, kSwim3RegisterShift, floppy_, noSecondFloppy_,
                     [this](const std::string& what) { stop(what); }};
    ByteRegisterWindow swim3_{*this, swim3Chip_, "SWIM III", Address(Swim3::kInterruptMask) << kSwim3RegisterShift,
                              Address(1) << kSwim3RegisterShift};
    Signal& floppyInterrupt_ = machine_.addSignal("SWIM III interrupt", Combine::WiredOr);
    Ariel ariel_{"Ariel II", [this](const std::string& what) { stop(what); }};
    // four byte registers (HardwarePrivateEqu.a)
    ByteRegisterWindow vdac_{*this, ariel_, "Ariel II", Ariel::kKey, 1};
    NotBuilt io_{*this, "an I/O address the decoder table does not name"};
    AddressErrorTimeout unassigned_{machine_, 0};  // its limit set with the clocks
    size_t unassignedRule_ = 0;
    // the nubus adapter card: bart, and slot $E's /NMRQ on the pds connector's PdsIrq*
    Bart bart_{[this](const std::string& what) { stop(what); }};
    NuBusCardSet cards_;
    bool adapterFitted_ = false;
    Signal& pdsIrqLine_ = machine_.addSignal("PdsIrq*", Combine::WiredAnd, true);
    Via via1_{"VIA1", machine_, kViaClock, 9};
    Egret cuda_;
    Signal& iicDataLine_ = machine_.addSignal("IIC_Data", Combine::WiredAnd, true);
    int iicDataDriver_ = iicDataLine_.addDriver();
    Signal& iicClockLine_ = machine_.addSignal("IIC_Clk", Combine::WiredAnd, true);
    int iicClockDriver_ = iicClockLine_.addDriver();
    AdbKeyboard adbKeyboard_;
    AdbMouse adbMouse_;
    Signal& adbLine_ = machine_.addSignal("ADB", Combine::WiredAnd, true);
    int adbDriver_ = 0;
    AdbWire adbWire_{machine_, adbLine_};
    Signal& treqLine_ = machine_.addSignal("TREQ*", Combine::WiredAnd, true);
    int treqDriver_ = 0;
    Signal& byteAckLine_ = machine_.addSignal("BYTEACK*", Combine::Exclusive, true);
    Signal& tipLine_ = machine_.addSignal("TIP*", Combine::Exclusive, true);
    Signal& shiftClockLine_ = machine_.addSignal("VIA_CLK", Combine::WiredAnd, true);
    int shiftClockDriver_ = 0;
    Signal& shiftDataLine_ = machine_.addSignal("VIA_DATA", Combine::WiredAnd, true);
    int shiftDataDriver_ = 0;
    Signal& resetLine_ = machine_.addSignal("Reset*", Combine::WiredAnd, true);
    int resetDriver_ = 0;
    Signal& nmiLine_ = machine_.addSignal("CudaNmi*", Combine::WiredAnd, true);
    int nmiDriver_ = 0, nmiSwitchDriver_ = 0;
    Signal& keyboardPowerLine_ = machine_.addSignal("PwrOn*", Combine::WiredAnd, true);
    int keyboardPowerDriver_ = 0;
    Tick keyboardReadyAt_ = 0;
    uint32_t pendingSeconds_ = 0;
    bool hasPendingSeconds_ = false;
    std::vector<uint8_t> pendingPram_;
    Signal& portALinesReleased_ = machine_.addSignal("VIA1 port A (released)", Combine::WiredAnd, true);
    Signal& sixtyHertzLine_ = machine_.addSignal("60.15 Hz", Combine::Exclusive, true);
    int sixtyHertzDriver_ = sixtyHertzLine_.addDriver();
    Signal& pfwLine_ = machine_.addSignal("SHUTDOWN_ENABLE", Combine::Exclusive, true);
    int pfwDriver_ = 0;
    PowerSupply supply_{machine_, false};
    Ppc601 cpu_;
    bool heldInReset_ = true;
    Tick instructionTicks_ = 1, idleTicks_ = 1;
    uint64_t rtcEdges_ = 0;
    // the batch running: its start in machine time and in the 601's clocks
    Tick batchStart_ = 0;
    uint64_t batchCycles_ = 0;
    bool batches_ = true;
    uint64_t horizonEdge_ = ~uint64_t(0);
    Tick horizonAt_ = 0;
    Tick nextRtcEdgeAt_ = 0;
    // edge k + 1 at ceil(k * rate / rtc), as quotient and remainder; the step per edge
    Tick rtcEdgeQuotient_ = 0;
    uint64_t rtcEdgeRemainder_ = 0, rtcStepQuotient_ = 0, rtcStepRemainder_ = 0;
    // past this many edges in one call the next is found by division
    static constexpr unsigned kRtcEdgesStepped = 64;
    Tick idleBudgetEnd_ = ~Tick(0);
};

}  // namespace happymac
