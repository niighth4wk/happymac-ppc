// machine_host.hpp - any machine behind one interface, for the frontend
// references: none (an interface, not hardware)

#pragma once

#include <array>
#include <cstdio>
#include <memory>
#include <concepts>
#include <string>
#include <type_traits>
#include <vector>

#include "happymac/cpu/m68k/idle_passes.hpp"
#include "happymac/cpu/m68k/m68000.hpp"
#include "happymac/devices/sound/apple_sound_chip.hpp"
#include "happymac/devices/sound/classic_sound.hpp"
#include "happymac/devices/ide/ata_disk.hpp"
#include "happymac/devices/video/classic_video.hpp"
#include "happymac/devices/sound/dfac2.hpp"
#include "happymac/devices/floppy/floppy_drive.hpp"
#include "happymac/devices/system/real_time_clock.hpp"
#include "happymac/devices/scsi/scsi_bus.hpp"
#include "happymac/devices/scsi/scsi_disk.hpp"
#include "happymac/devices/scsi/scsi_cdrom.hpp"
#include "happymac/devices/serial/scc.hpp"
#include "happymac/devices/expansion/nubus_slots.hpp"
#include "happymac/devices/network/sonic.hpp"
#include "happymac/devices/system/via.hpp"
#include "happymac/devices/video/toby_frame_buffer.hpp"
#include "happymac/machines/machine.hpp"
#include "happymac/machines/machine_profile.hpp"
#include "happymac/machines/processor_pace.hpp"
#include "happymac/machines/floppy_bays.hpp"
#include "happymac/core/rom_image.hpp"

namespace happymac {

// what a machine puts on a screen; null pixels when nothing shows
struct DisplayFrame {
    const uint8_t* pixels = nullptr;
    unsigned width = 0;
    unsigned height = 0;
    // the stride, not the visible width
    unsigned bytesPerLine = 0;
    // 1 monochrome; 32 is resolved 0xFFRRGGBB with no palette
    unsigned bitsPerPixel = 0;

    // each pixel value's colour, or null if not indexed
    const uint8_t* palette = nullptr;

    bool valid() const {
        return pixels != nullptr && width != 0 && height != 0 &&
               bytesPerLine != 0 && bitsPerPixel != 0;
    }
};

// one machine behind a virtual interface, for the window
// operations rather than devices: key(), moveMouse()
class MachineHost {
public:
    virtual ~MachineHost() = default;

    virtual const MachineProfile& profile() const = 0;

    virtual Machine& machine() = 0;
    // the 68000-family processor; null on a powerpc machine
    virtual M68000* m68k() { return nullptr; }
    // for 68k tools only: a powerpc machine has none
    M68000& cpu() { return *m68k(); }
    // the processor's state, whichever processor it is
    virtual bool processorHalted() = 0;
    virtual uint32_t processorPc() = 0;
    // why a halted machine stopped, when not a double bus fault
    virtual std::string stopReason() { return {}; }
    // a logical address as the processor would read it, touching nothing; false where unmapped
    virtual bool peekLogical(uint32_t, unsigned, uint32_t&) { return false; }

    // --- running ---
    // called after each instruction with the supply's state; true stops the run
    using AfterStep = bool (*)(void* context, bool supplyOn);
    // instructions until a frame ends, the processor halts, afterStep says
    // stop or machine time reaches until; a stopped processor lets idleTicks go by
    virtual unsigned long long runFrame(ProcessorPace& pace, Tick idleTicks, Tick until,
                                        AfterStep afterStep, void* context) = 0;
    virtual Ram& ram() = 0;
    // the logic board's video generator; null on a ii
    virtual ClassicVideo* video() = 0;
    // the classic sound generator; null on a machine without one
    virtual ClassicSound* sound() = 0;
    // the apple sound chip, or null
    virtual AppleSoundChip* soundChip() { return nullptr; }
    // a 16-bit stereo codec's rate, or 0, and where its samples go
    virtual double codecSampleRate() { return 0; }
    virtual void onCodecSample(std::function<void(int16_t, int16_t)>) {}
    // a board whose codec takes the internal cd drive's line out; false if none
    virtual bool attachCdAudio(const ScsiCdRom&) { return false; }
    // the second via, for bring-up counters
    virtual Via* secondVia() { return nullptr; }
    // the scc whose channel a is the modem port, or null
    virtual Scc* serialController() { return nullptr; }
    // adb commands issued, or 0 without adb
    virtual unsigned adbCommands() { return 0; }
    // how often each adb command byte was issued
    virtual const unsigned* adbHistogram() { return nullptr; }
    // the last command, the one autopoll repeats
    virtual unsigned adbLastCommand() { return 0x100u; }
    // the transceiver's recent commands and state
    virtual std::string adbTrail() { return {}; }
    // the adb mouse's unreported travel and its report count
    virtual bool mouseTravel(int&, int&, unsigned long long&) { return false; }
    // every iic transfer to the dfac ii, or null
    virtual const std::vector<Dfac2::Transfer>* iicTransfers() { return nullptr; }
    // where the codec sends cd sound now; false where not known
    virtual bool cdThroughCodec(CodecCdPath&) { return false; }

    // what is on the screen now
    virtual DisplayFrame display() = 0;
    // frames the video timing has completed; the frontend paces by it
    virtual unsigned long long frameCount() = 0;

    // cards in the nubus slots, before power-on; returns the slots refused
    virtual std::vector<unsigned> fitSlotCards(const std::vector<NuBusFit>& fits) {
        std::vector<unsigned> refused;
        for (const NuBusFit& f : fits) refused.push_back(f.slot);
        return refused;
    }
    // cards fitted: slot, display, frame count
    virtual size_t slotCardCount() { return 0; }
    virtual unsigned slotCardSlot(size_t) { return 0; }
    // whether the i-th is the happymac display card (experimental)
    virtual bool slotCardIsDisplayCard(size_t) { return false; }
    // the i-th card's display card, for an instrument; null otherwise
    virtual HappyMacDisplayCard* slotDisplayCard(size_t) { return nullptr; }
    virtual DisplayFrame slotCardDisplay(size_t) { return DisplayFrame{}; }
    virtual unsigned long long slotCardFrameCount(size_t) { return 0; }
    // the rtc chip, or null where the clock is a power manager's
    virtual RealTimeClock* clockChip() = 0;
    // a microcontroller's clock and parameter ram, kept by battery
    virtual bool hasBatteryController() { return false; }
    virtual uint8_t batteryParameterRam(unsigned) { return 0; }
    // restore what the battery kept, at the next reset release
    virtual void restoreBattery(uint32_t, const uint8_t*) {}
    // fit or remove the fpu card where the profile offers one
    virtual void fitFpuCard(bool) {}
    // the parity option, where the profile offers it; before power-on
    virtual void fitParityOption(bool) {}
    // an MC68851 pmmu, where the profile offers it; before power-on
    virtual void fitPagedMmu(bool) {}
    // an MC68LC040 in place of the MC68040, where offered
    virtual void fitMc68Lc040(bool) {}
    // build with or without ethernet, where optional; before power-on
    virtual void fitEthernet(bool) {}
    // an optional external video card; before power-on
    virtual void fitVideoCard(bool) {}
    // a backlit panel's brightness slider, $00-$FF
    virtual void setBrightnessSlider(uint8_t) {}
    // plug the power adapter in or out
    virtual void setPowerAdapter(bool) {}
    // a main battery pack: fitted, and its charge (negative: as is)
    virtual void setBatteryPack(bool, double) {}
    // the pack's state as text; empty where none
    virtual std::string batteryReport() { return {}; }
    // an expansion bay's modules, the first "empty"; swapped while running
    virtual std::vector<std::string> expansionBayModules() { return {}; }
    virtual size_t expansionBayModule() { return 0; }
    virtual void setExpansionBayModule(size_t) {}
    // the disk in the bay's ide module
    virtual bool fitBayIdeDisk(std::vector<uint8_t>) { return false; }
    virtual AtaDisk* bayIdeDisk() { return nullptr; }
    // fit or remove the hdi-30 scsi disk adapter; counts at start-up
    virtual void connectScsiDiskAdapter(bool) {}
    // connect one of the profile's monitors
    virtual void connectMonitor(const Monitor&) {}
    // the scsi bus, or null for a machine with none
    virtual ScsiBus* scsiBus() = 0;
    // the external scsi bus, where the profile has one
    virtual ScsiBus* scsiBusExternal() { return nullptr; }
    // a disk was attached; a powerbook powers its internal drive
    virtual void scsiDiskAttached(ScsiDisk&) {}
    // the internal drive the machine powers itself, or null
    virtual const ScsiDisk* internalDisk() const { return nullptr; }
    // fit the internal ide drive before power-on
    virtual bool fitIdeDisk(std::vector<uint8_t>) { return false; }
    // that drive, for saving its image
    virtual AtaDisk* ideDisk() { return nullptr; }
    // the boot drive: the plus's only one, the se's lower
    virtual FloppyDrive& internalDrive() = 0;
    // the drive the floppy menu serves; external on the powerbook 100
    virtual FloppyDrive& floppyDrive() = 0;
    // the drive in an extra position, or null
    virtual FloppyDrive* extraFloppyDrive(unsigned) { return nullptr; }
    // fit kind in extra position i, before power-on
    void fitFloppyBay(unsigned i, FloppyKind kind) {
        if (FloppyDrive* d = extraFloppyDrive(i)) fitFloppyDrive(*d, kind);
    }

    virtual void powerOn() = 0;
    // false once the machine has switched its supply off
    virtual bool supplyOn() { return true; }
    // the power key, for a supply that waits for it
    virtual void powerKey(bool) {}
    // how long a person holds it, at most
    // the iisi starts while it is down, the powerbook 140 when let go
    static constexpr double kPowerKeyHoldSeconds = 1.0;
    // asleep, not off: the caller keeps it running
    virtual bool asleep() { return false; }
    // whether there is a power key the interface can press
    virtual bool hasPowerKey() { return false; }
    // the case's buttons, by the machine's names
    virtual std::vector<std::string> frontPanelButtons() { return {}; }
    // press or release button i
    virtual void frontPanelButton(unsigned, bool) {}
    // fit the pds card: the lc ethernet card; false if none or taken
    virtual bool fitPdsCard(const std::vector<uint8_t>&, const std::array<uint8_t, 6>&) {
        return false;
    }
    // fit the colour panel's declaration rom, before power-on
    virtual bool fitPanelDeclarationRom(const std::vector<uint8_t>&) { return false; }
    // dock in a duo dock with its rom, vram simm and 68882
    virtual bool fitDock(const std::vector<uint8_t>&, bool, bool) { return false; }
    // the card's sonic, or null
    virtual Sonic* pdsSonic() { return nullptr; }
    // the built-in ethernet's station address, before power-on
    virtual void setEthernetAddress(const std::array<uint8_t, 6>&) {}
    // the first etherTalk nb card, or null
    virtual EtherTalkNbCard* slotEthernetCard() { return nullptr; }
    // the ethernet controller, wherever it is, or null
    virtual EthernetPort* ethernet() {
        if (Sonic* s = pdsSonic()) return s;
        if (EtherTalkNbCard* c = slotEthernetCard()) return &c->nic();
        return nullptr;
    }
    // a press the interface makes: 0.3 s clears the pb140's eight ticks
    static constexpr double kPowerKeyPressSeconds = 0.3;
    // the processor's rate; the frontend paces against it
    virtual Hertz cpuClock() const = 0;

    // --- what the user does to it ---

    // a key by transition code; each machine converts it
    virtual void key(uint8_t transitionCode, bool down) = 0;

    // mouse motion and its button
    virtual void moveMouse(int dx, int dy) = 0;
    virtual void setMouseButton(bool down) = 0;

    // show the card in slot as the display; 0 for the machine's own
    void showSlotCardAsDisplay(unsigned slot) { displaySlot_ = slot; }
    unsigned displaySlotCard() const { return displaySlot_; }

protected:
    // the index of the card shown as the display, or -1
    long displayCardIndex() {
        if (displaySlot_ == 0) return -1;
        for (size_t i = 0; i < slotCardCount(); ++i)
            if (slotCardSlot(i) == displaySlot_) return long(i);
        return -1;
    }

private:
    unsigned displaySlot_ = 0;
};

// build the machine a profile names; nothing if not implemented
// card is a declaration rom for cardSlot; ignored without slots
std::unique_ptr<MachineHost> createMachine(MachineKind kind, RomImage rom, size_t ramBytes,
                                           std::vector<uint8_t> card = {},
                                           unsigned cardSlot = 0x9,
                                           size_t videoRamBytes = 0);

}  // namespace happymac
