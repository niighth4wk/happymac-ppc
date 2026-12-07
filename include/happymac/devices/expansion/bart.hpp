// bart.hpp - bart, the nubus controller on the power macintosh 6100's nubus adapter card
// references: Power Macintosh 6100/7100/8100 Developer Note ch. 2, 4; Apple's rom source
//             (HardwarePrivateEqu.a, USTStartUp.a NuBusReset, Universal.a TestForBart,
//             HwPriv.a, SlotMgrInit.a EnableBlockXfer)

#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/device.hpp"

namespace happymac {

// bart's registers, in slot 0's space; the rom finds bart by reading its
// first register and taking a bus error as none (TestForBart)
class Bart : public Device {
public:
    static constexpr uint32_t kBase = 0xF0000000;
    static constexpr uint32_t kSpan = 0x00FFFFFF;
    // --- registers, offsets from kBase (HardwarePrivateEqu.a) ---
    // a write with bit 7 set pulses nubus /RESET (NuBusReset writes $80)
    static constexpr uint32_t kReset = 0x00;
    static constexpr uint8_t kResetPulse = 0x80;
    // wait states; not modelled beyond keeping the value
    static constexpr uint32_t kSlow = 0x01;
    // the version register, first revision (SlotInterrupts.a)
    static constexpr uint32_t kId = 0x08;
    static constexpr uint32_t kIdBytes = 4;
    static constexpr uint32_t kFirstRevisionId = 0x43184000;
    // bit 7 stops slot $E's interrupt through bart (NuBusReset writes $80)
    static constexpr uint32_t kSlotEOff = 0x11;
    static constexpr uint8_t kSlotEOffBit = 0x80;
    // a block-transfer register a slot: slot 0 at $80 down to slot $E at $10
    static constexpr uint32_t kBurstSlot0 = 0x80, kBurstStep = 0x08, kBurstSlots = 15;

    using NotBuilt = std::function<void(const std::string& what)>;
    explicit Bart(NotBuilt notBuilt) : notBuilt_(std::move(notBuilt)) {}

    const std::string& name() const override { return name_; }
    bool isIo() const override { return true; }

    // nubus /RESET, pulsed by a write to the reset register
    void onNuBusReset(std::function<void()> f) { nuBusReset_ = std::move(f); }
    // the slot $E interrupt gate changed
    void onSlotEGate(std::function<void()> f) { slotEGate_ = std::move(f); }
    bool slotEInterruptOff() const { return registers_[kSlotEOff] & kSlotEOffBit; }

    // the board's reset; the values bart resets to are not known: taken as 0
    void clearRegisters() {
        registers_.fill(0);
        if (slotEGate_) slotEGate_();
    }

    void access(BusCycle& c, Address a) override {
        if (c.kind == AccessKind::InterruptAck) return;
        const bool write = c.kind == AccessKind::Write;
        // the version: a long, or any byte or word of it
        if (!write && a >= kId && a + c.size <= kId + kIdBytes && (c.size == 1 || c.size == 2 || c.size == 4)) {
            const unsigned shift = 8u * (kId + kIdBytes - a - c.size);
            c.completeRead(BusData((uint64_t(kFirstRevisionId) >> shift) & ((uint64_t(1) << (8u * c.size)) - 1u)));
            return;
        }
        if (c.size == 1 && known(a)) {
            if (!write) {
                c.completeRead(registers_[a]);
                return;
            }
            registers_[a] = uint8_t(c.data);
            if (a == kReset && (c.data & kResetPulse) && nuBusReset_) nuBusReset_();
            if (a == kSlotEOff && slotEGate_) slotEGate_();
            c.completeWrite();
            return;
        }
        char what[128];
        std::snprintf(what, sizeof what, "BART offset $%06X (a %s of %u byte%s)", unsigned(a),
                      write ? "write" : "read", c.size, c.size == 1 ? "" : "s");
        if (notBuilt_) notBuilt_(what);
        if (write) c.completeWrite();
        else c.completeRead(0);
    }

private:
    // the registers apple's code names, bytes only
    static bool known(Address a) {
        if (a == kReset || a == kSlow || a == kSlotEOff) return true;
        return a >= kBurstSlot0 - kBurstStep * (kBurstSlots - 1) && a <= kBurstSlot0 &&
               (kBurstSlot0 - a) % kBurstStep == 0;
    }

    std::string name_ = "BART (NuBus adapter card)";
    NotBuilt notBuilt_;
    std::function<void()> nuBusReset_, slotEGate_;
    std::array<uint8_t, kBurstSlot0 + 1> registers_{};
};

}  // namespace happymac
