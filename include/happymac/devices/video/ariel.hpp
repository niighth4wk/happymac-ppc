// ariel.hpp - ariel ii, the power macintosh 6100's clut and dac
// references: Power Macintosh Computers Developer Note (1994) ch. 2; Apple's ROM source
// (HardwarePrivateEqu.a Ariel registers; SonoraDriver.a, SonoraPrimaryInit.a)

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "happymac/core/device.hpp"

namespace happymac {

// a 256-entry palette behind one address register; derived from apple's driver,
// which writes the address and then writes or reads red, green, blue in turn
class Ariel : public Device {
public:
    // offsets from the vdac's base (HardwarePrivateEqu.a)
    static constexpr Address kAddress = 0, kData = 1, kConfig = 2, kKey = 3;
    // config bits 2-0: the depth (DepVideoEqu.a ClrDepthBitsMask $F8)
    static constexpr uint8_t kDepthMask = 0x07;

    using NotBuilt = std::function<void(const std::string&)>;
    Ariel(std::string name, NotBuilt notBuilt) : name_(std::move(name)), notBuilt_(std::move(notBuilt)) {
        palette_.fill({0, 0, 0});
    }

    const std::string& name() const override { return name_; }

    void reset() {
        address_ = 0;
        component_ = 0;
        config_ = 0;
        key_ = 0;
    }

    void access(BusCycle& c, Address a) override {
        if (c.kind == AccessKind::InterruptAck) return;
        const bool write = c.kind == AccessKind::Write;
        const uint8_t v = uint8_t(c.data);
        switch (a) {
        case kAddress:
            if (write) {
                address_ = v;
                component_ = 0;  // a new address starts a new entry
                c.completeWrite();
                return;
            }
            break;
        case kData:
            if (write) {
                rgb_[component_] = v;
                if (++component_ == 3) {
                    component_ = 0;
                    palette_[address_++] = rgb_;  // wraps after $FF
                }
                c.completeWrite();
            } else {
                const uint8_t out = palette_[address_][component_];
                if (++component_ == 3) {
                    component_ = 0;
                    ++address_;
                }
                c.completeRead(out);
            }
            return;
        case kConfig:
            // the driver reads it back to change only the depth
            if (write) {
                config_ = v;
                c.completeWrite();
            } else {
                c.completeRead(config_);
            }
            return;
        case kKey:
            if (write) {
                key_ = v;
                c.completeWrite();
                return;
            }
            break;
        default:
            break;
        }
        if (notBuilt_) notBuilt_(name_ + (write ? " (a write the sources do not describe)"
                                                : " (a read the sources do not describe)"));
        if (write) c.completeWrite();
        else c.completeRead(0);
    }

    // the colour an index shows, $RRGGBB
    uint32_t colour(uint8_t index) const {
        const auto& e = palette_[index];
        return (uint32_t(e[0]) << 16) | (uint32_t(e[1]) << 8) | e[2];
    }
    uint8_t config() const { return config_; }
    unsigned depthCode() const { return config_ & kDepthMask; }
    uint8_t key() const { return key_; }

private:
    std::string name_;
    NotBuilt notBuilt_;
    std::array<std::array<uint8_t, 3>, 256> palette_;
    std::array<uint8_t, 3> rgb_{};
    uint8_t address_ = 0;
    unsigned component_ = 0;
    uint8_t config_ = 0, key_ = 0;
};

}  // namespace happymac
