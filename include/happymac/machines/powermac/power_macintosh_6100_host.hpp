// power_macintosh_6100_host.hpp - the power macintosh 6100 behind MachineHost
// references: none; the machine's own header names its sources

#pragma once

#include <algorithm>
#include <string>
#include <vector>

#include "happymac/machines/machine_host.hpp"
#include "happymac/machines/powermac/power_macintosh_6100.hpp"

namespace happymac {

// a powerpc machine, outside the 68k adapter
class PowerMacintosh6100Host : public MachineHost {
public:
    // cuda's firmware is the card image, as the 68k cuda machines take theirs
    PowerMacintosh6100Host(RomImage rom, size_t ramBytes, std::vector<uint8_t> cudaRom)
        : mac_(std::move(rom), std::move(cudaRom), PowerMacintosh6100::simmsFor(ramBytes)) {}

    const MachineProfile& profile() const override { return profileFor(MachineKind::PowerMacintosh6100); }
    Machine& machine() override { return mac_.machine(); }
    bool processorHalted() override {
        return mac_.stopped() || mac_.cpu().state() != Ppc601::State::Running;
    }
    uint32_t processorPc() override { return mac_.cpu().pc(); }
    std::string stopReason() override {
        if (mac_.stopped()) return mac_.stopReason();
        if (mac_.cpu().state() == Ppc601::State::Checkstop) return "the processor's checkstop";
        if (mac_.cpu().state() == Ppc601::State::NotBuilt) return "an instruction that is not built";
        if (mac_.cpu().state() == Ppc601::State::DebugStop) return "a stop the processor's debug mode asked for";
        return {};
    }

    // instructions a run between looks at the frame and the caller
    static constexpr uint64_t kInstructionsPerLook = 64;

    // the 601 runs at its own rate: a faster processor (experimental) is not offered
    unsigned long long runFrame(ProcessorPace&, Tick, Tick until, AfterStep afterStep,
                                void* context) override {
        Scheduler& s = mac_.machine().scheduler();
        // the screen's frames: the display card's when it is the screen, since the
        // built-in video with no monitor has none
        const unsigned long long startFrame = frameCount();
        unsigned long long steps = 0;
        // time held in reset passes a millisecond a look, so a frame still ends the run
        const Tick idleLook = mac_.machine().clock().masterRate() / 1000;
        while (s.now() < until && frameCount() == startFrame) {
            if (processorHalted()) break;
            mac_.setIdleBudget(std::min(until, s.now() + idleLook));
            const uint64_t ran = mac_.run(kInstructionsPerLook);
            steps += ran;
            if (afterStep(context, mac_.supplyOn())) break;
            if (ran == 0 && !mac_.heldInReset()) break;
        }
        return steps;
    }
    Ram& ram() override { return mac_.ram(); }
    ClassicVideo* video() override { return nullptr; }
    ClassicSound* sound() override { return nullptr; }
    // the adb bus, as cuda's pin drives it (instruments)
    unsigned adbCommands() override { return unsigned(mac_.adbWire().commands()); }
    unsigned adbLastCommand() override { return mac_.adbWire().lastCommand(); }
    const unsigned* adbHistogram() override { return mac_.adbWire().commandHistogram(); }
    bool mouseTravel(int& x, int& y, unsigned long long& reports) override {
        x = mac_.adbMouse().pendingX();
        y = mac_.adbMouse().pendingY();
        reports = mac_.adbMouse().reportsSent();
        return true;
    }

    // the amic's sound output: a frame each codec period, left in the high half
    double codecSampleRate() override {
        const Tick period = mac_.amic().soundFrameTicks();
        return period ? double(mac_.machine().clock().masterRate()) / double(period) : 0;
    }
    // the speaker: awacs's output c
    void onCodecSample(std::function<void(int16_t, int16_t)> sink) override {
        mac_.onSpeakerFrame(std::move(sink));
    }
    bool attachCdAudio(const ScsiCdRom& drive) override {
        mac_.attachCdAudio([&drive](Tick from, Tick to) {
            const ScsiCdRom::AudioFrame f = drive.audioOutput(from, to);
            return Awacs::Analog{f.left, f.right};
        });
        return true;
    }
    Via* secondVia() override { return nullptr; }
    Scc* serialController() override { return &mac_.scc(); }

    // the monitor on the built-in video's connector: its sense lines
    void connectMonitor(const Monitor& m) override { mac_.amic().connectMonitor(m); }

    // the card in the nubus adapter card's slot
    std::vector<unsigned> fitSlotCards(const std::vector<NuBusFit>& fits) override {
        mac_.fitSlotCards(fits);
        return mac_.slotCards().refused();
    }
    size_t slotCardCount() override { return mac_.slotCards().screens(); }
    unsigned slotCardSlot(size_t i) override {
        return i < mac_.slotCards().screens() ? mac_.slotCards().screenSlot(i) : 0;
    }
    bool slotCardIsDisplayCard(size_t i) override {
        return i < mac_.slotCards().screens() && mac_.slotCards().displayCard(i) != nullptr;
    }
    HappyMacDisplayCard* slotDisplayCard(size_t i) override {
        return i < mac_.slotCards().screens() ? mac_.slotCards().displayCard(i) : nullptr;
    }
    DisplayFrame slotCardDisplay(size_t i) override {
        if (i >= mac_.slotCards().screens()) return DisplayFrame{};
        const NuBusCardFrame f = frameOfCard(&mac_.slotCards().card(i));
        return DisplayFrame{f.pixels, f.width, f.height, f.bytesPerLine, f.bitsPerPixel, f.palette};
    }
    unsigned long long slotCardFrameCount(size_t i) override {
        return i < mac_.slotCards().screens() ? mac_.slotCards().screenFrameCount(i) : 0;
    }
    EtherTalkNbCard* slotEthernetCard() override { return mac_.slotCards().ethernetCard(); }

    // the built-in video, resolved to 32-bit words; or the card shown in its place
    DisplayFrame display() override {
        if (const long card = displayCardIndex(); card >= 0) return slotCardDisplay(size_t(card));
        unsigned w = 0, h = 0;
        if (!mac_.screen(rgb_, w, h)) return DisplayFrame{};
        for (uint32_t& p : rgb_) p |= 0xFF000000u;
        return DisplayFrame{reinterpret_cast<const uint8_t*>(rgb_.data()), w, h, w * 4u, 32u, nullptr};
    }
    unsigned long long frameCount() override {
        if (const long card = displayCardIndex(); card >= 0) return slotCardFrameCount(size_t(card));
        return mac_.frameCount();
    }

    // the clock is cuda's
    RealTimeClock* clockChip() override { return nullptr; }
    bool hasBatteryController() override { return true; }
    uint8_t batteryParameterRam(unsigned i) override { return mac_.cuda().parameterRam(i); }
    void restoreBattery(uint32_t seconds, const uint8_t* pram) override {
        mac_.restoreBattery(seconds, pram);
    }

    ScsiBus* scsiBus() override { return &mac_.scsiBus(); }
    FloppyDrive& internalDrive() override { return mac_.floppyDrive(); }
    FloppyDrive& floppyDrive() override { return mac_.floppyDrive(); }

    void setEthernetAddress(const std::array<uint8_t, 6>& address) override {
        mac_.setStationAddress(address);
    }
    EthernetPort* ethernet() override { return &mac_.mace(); }

    void powerOn() override { mac_.powerOn(); }
    bool supplyOn() override { return mac_.supplyOn(); }
    void powerKey(bool down) override { mac_.powerKey(down); }
    bool hasPowerKey() override { return true; }
    std::vector<std::string> frontPanelButtons() override { return {"Interrupt Button (rear panel)"}; }
    void frontPanelButton(unsigned i, bool down) override {
        if (i == 0) mac_.interruptSwitch(down);
    }
    Hertz cpuClock() const override { return PowerMacintosh6100::kCpuClock; }

    void key(uint8_t transitionCode, bool down) override { mac_.key(transitionCode, down); }
    void moveMouse(int dx, int dy) override { mac_.moveMouse(dx, dy); }
    void setMouseButton(bool down) override { mac_.setMouseButton(down); }

    bool peekLogical(uint32_t address, unsigned bytes, uint32_t& value) override {
        uint32_t physical = 0;
        // the system's own mapping, even while the processor runs untranslated
        // (before the system maps it, as the processor sees it now)
        if (!mac_.cpu().lookUp(address, physical, true) && !mac_.cpu().lookUp(address, physical)) return false;
        BusData d = 0;
        if (!mac_.machine().inspect(physical, bytes, d)) return false;
        // what the processor sees: its cache's copy over memory
        uint8_t b[4];
        for (unsigned i = 0; i < bytes && i < 4; ++i) b[i] = uint8_t(d >> (8 * (bytes - 1 - i)));
        mac_.cpu().overlayCache(physical, bytes < 4 ? bytes : 4, b);
        value = 0;
        for (unsigned i = 0; i < bytes && i < 4; ++i) value = value << 8 | b[i];
        return true;
    }

    PowerMacintosh6100& get() { return mac_; }

private:
    PowerMacintosh6100 mac_;
    std::vector<uint32_t> rgb_;
};

}  // namespace happymac
