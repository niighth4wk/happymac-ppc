// toby_frame_buffer.hpp - the macintosh ii video card, the toby frame buffer
// references: NuBus Graphics Card Theory of Operations (Farrand, 1986); TFB Specification (Nov 1986); Bt453 data sheet; GMFH tables 12-5, 12-6

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "happymac/machines/machine.hpp"
#include "happymac/devices/expansion/nubus_card.hpp"

namespace happymac {

// the toby card: 1 MB of its slot, decoded by A19-A16
// A19 0 frame buffer; then control, clut, clear vbl, interlace, status, rom
// the nubus is inverted: the tfb holds the complement
class TobyFrameBuffer : public NuBusCard {
public:
    // region bases within the card's megabyte
    static constexpr uint32_t kRamSpace = 0x00000;
    static constexpr uint32_t kTfbControl = 0x80000;
    static constexpr uint32_t kColourTable = 0x90000;
    static constexpr uint32_t kClearVerticalInterrupt = 0xA0000;
    static constexpr uint32_t kSetInterlace = 0xB0000;
    static constexpr uint32_t kClearInterlace = 0xC0000;
    static constexpr uint32_t kStatusReads = 0xD0000;
    static constexpr uint32_t kUnused = 0xE0000;
    static constexpr uint32_t kRomSpace = 0xF0000;

    // first 256 or 512 KB of ram space used
    static constexpr size_t kFrameBufferBytes = 512u * 1024u;
    // 16 tfb registers, every fourth address
    static constexpr unsigned kTfbRegisters = 16;

    // 30.24 MHz: 864 x 525 at 66.67 Hz
    static constexpr unsigned kPixelClock = 30'240'000;
    static constexpr unsigned kDotsPerLine = 864;
    static constexpr unsigned kLinesPerFrame = 525;
    static constexpr unsigned kVisibleLines = 480;
    static constexpr unsigned kVerticalFrontPorch = 3;
    static constexpr unsigned kVerticalSyncLines = 3;

    TobyFrameBuffer(std::string name, unsigned slot,
                    std::vector<uint8_t> declarationRom)
        : NuBusCard(std::move(name), slot, std::move(declarationRom)) {
        // power-on is a system reset
        reset();
    }

    // the chip's value, the complement of the bus's
    uint8_t tfbRegister(unsigned index) const {
        return static_cast<uint8_t>(~tfb_[index & (kTfbRegisters - 1)]);
    }
    // as written on the bus
    uint8_t tfbRegisterAsWritten(unsigned index) const {
        return tfb_[index & (kTfbRegisters - 1)];
    }

    // interlace bit, cleared by reset
    bool interlaced() const { return interlaced_; }

    // DEPTH $3C:6-4; 16 bpp gives 0 (the card cannot)
    unsigned bitsPerPixel() const {
        switch ((tfbRegister(kDepthRegister) >> 4) & 0x7u) {
            case 0x4u: return 1;
            case 0x5u: return 2;
            case 0x6u: return 4;
            case 0x7u: return 8;
            default: return 0;  // 000 is 16 bpp, not on this card
        }
    }

    // SOFTRESET- $3C:7; in reset there is no video or interrupt
    bool inSoftReset() const {
        return (tfbRegister(kDepthRegister) & 0x80u) == 0;
    }

    // depth register $3C
    static constexpr unsigned kDepthRegister = 0x3Cu / 4u;

    // LENGTH: rowbytes / 4
    unsigned rowBytes() const {
        const unsigned length =
            unsigned(tfbRegister(kLengthLowRegister)) |
            (unsigned(tfbRegister(kDepthRegister) & 0x3u) << 8);
        return length * 4u;
    }

    // BASE: a longword address
    unsigned baseByteOffset() const {
        const unsigned base =
            unsigned(tfbRegister(kBaseLowRegister)) |
            (unsigned(tfbRegister(kBaseHighRegister)) << 8) |
            ((unsigned(tfbRegister(kDepthRegister) >> 2) & 0x1u) << 16);
        return base * 4u;
    }

    // LENGTH and BASE registers
    static constexpr unsigned kLengthLowRegister = 0x00u / 4u;
    static constexpr unsigned kBaseHighRegister = 0x08u / 4u;
    static constexpr unsigned kBaseLowRegister = 0x0Cu / 4u;

    static constexpr unsigned kVisiblePixels = 640;

    // frames generated, from the clock
    unsigned long long frameCount() const {
        if (machine_ == nullptr) return 0;
        const Tick rate = machine_->clock().masterRate();
        if (rate == 0) return 0;
        const Tick ticksPerFrame = rate * kDotsPerLine * kLinesPerFrame / kPixelClock;
        if (ticksPerFrame == 0) return 0;
        return static_cast<unsigned long long>(machine_->scheduler().now() / ticksPerFrame);
    }

    const uint8_t* frameBuffer() const { return frameBuffer_.data(); }
    // interrupts raised and cleared
    unsigned long long interruptsRaised() const { return raised_; }
    unsigned long long interruptsCleared() const { return cleared_; }

    unsigned long long frameBufferAccesses() const { return frameBufferHits_; }
    unsigned long long controlAccesses() const { return controlHits_; }

    // the card's clock; none leaves /VSYNC negated
    void attachClock(Machine& machine) { machine_ = &machine; }

    // /NMRQ, active low (Designing Cards and Drivers)
    void attachInterrupt(Signal& line) {
        interruptLine_ = &line;
        interruptDriver_ = line.addDriver();
        driveInterrupt();
    }

    // start timing; the vbl interrupt is a latch
    void start() {
        if (machine_ == nullptr) return;
        scheduleFrame();
    }

    bool verticalInterruptPending() const { return verticalInterrupt_; }
    // still raising vbl interrupts
    bool generatingInterrupts() const { return generating_; }

    // true during the vsync pulse
    bool verticalSync() const {
        // soft reset: nothing to sync to
        if (inSoftReset()) return false;
        if (machine_ == nullptr) return false;
        const Tick rate = machine_->clock().masterRate();
        if (rate == 0) return false;
        // ticks per frame and the position in it
        const Tick ticksPerFrame = rate * kDotsPerLine * kLinesPerFrame / kPixelClock;
        if (ticksPerFrame == 0) return false;
        const Tick into = machine_->scheduler().now() % ticksPerFrame;
        const unsigned long long line =
            static_cast<unsigned long long>(into * kLinesPerFrame / ticksPerFrame);
        const unsigned long long syncFrom = kVisibleLines + kVerticalFrontPorch;
        return line >= syncFrom && line < syncFrom + kVerticalSyncLines;
    }

    using Device::reset;  // the base reset(bool) stays visible
    void reset() {
        interlaced_ = false;  // cleared by any reset
        verticalInterrupt_ = false;
        // reset clears SOFTRESET-; others unknown and kept
        tfb_[kDepthRegister] = static_cast<uint8_t>(tfb_[kDepthRegister] |
                                                    0x80u);
        driveInterrupt();
    }

    void access(BusCycle& c, Address slotOffset) override {
        const uint32_t within = slotOffset & 0x000FFFFFu;

        // A19 0: the frame buffer
        if ((within & 0x80000u) == 0) {
            ++frameBufferHits_;
            serveMemory(c, frameBuffer_.data(), kFrameBufferBytes,
                        within % kFrameBufferBytes);
            return;
        }

        switch (within & 0xF0000u) {
            case kTfbControl: {
                // sixteen registers, every fourth address
                ++controlHits_;
                const unsigned index = (within >> 2) & (kTfbRegisters - 1);
                if (c.kind == AccessKind::Write)
                    tfb_[index] = static_cast<uint8_t>(c.data & 0xFFu);
                else
                    c.data = tfb_[index];
                break;
            }
            case kColourTable:
                ++controlHits_;
                accessColourTable(c, within);
                break;
            case kClearVerticalInterrupt:
                // any access clears; offset $04 also stops generating
                ++controlHits_;
                if (verticalInterrupt_) ++cleared_;
                verticalInterrupt_ = false;
                generating_ = (within & 0x4u) == 0;
                driveInterrupt();
                if (c.kind == AccessKind::Read) c.data = 0;
                break;
            case kSetInterlace:
                // 12.2727 MHz for rs-170
                ++controlHits_;
                interlaced_ = true;
                if (c.kind == AccessKind::Read) c.data = 0;
                break;
            case kClearInterlace:
                // 30.24 MHz for apple monitors
                ++controlHits_;
                interlaced_ = false;
                if (c.kind == AccessKind::Read) c.data = 0;
                break;
            case kStatusReads:
                // status: A3-A2 pick vsync, vbl, interlace on D24
                ++controlHits_;
                if (c.kind == AccessKind::Read) {
                    bool bit = true;
                    switch ((within >> 2) & 3u) {
                        case 1: bit = verticalInterrupt_; break;
                        case 2: bit = interlaced_; break;
                        default: bit = !verticalSync(); break;  // /VSYNC
                    }
                    c.data = bit ? 0x01u : 0x00u;
                }
                break;
            case kRomSpace:
                // the declaration rom region
                NuBusCard::access(c, slotOffset);
                if (!c.finished()) {
                    if (c.kind == AccessKind::Read) c.data = 0xFFu;
                    c.termination = Termination::Dtack;
                }
                return;
            case kUnused:
            default:
                // unused but decoded
                ++controlHits_;
                if (c.kind == AccessKind::Read) c.data = 0xFFu;
                break;
        }
        c.termination = Termination::Dtack;
    }

private:
    // ticks in one frame
    Tick ticksPerFrame() const {
        const Tick rate = machine_->clock().masterRate();
        if (rate == 0) return 0;
        return static_cast<Tick>(
            (static_cast<unsigned long long>(rate) * kDotsPerLine *
             kLinesPerFrame) / kPixelClock);
    }

    // latch the interrupt each vertical blank
    void scheduleFrame() {
        const Tick period = ticksPerFrame();
        if (period == 0) return;
        machine_->scheduler().scheduleAfter(period, [this] {
            // in soft reset nothing interrupts
            if (!inSoftReset() && generating_) {
                if (!verticalInterrupt_) ++raised_;
                verticalInterrupt_ = true;
                driveInterrupt();
            }
            scheduleFrame();
        }, "NGC vertical interrupt");
    }

    // /NMRQ is active low; drive takes a level
    void driveInterrupt() {
        if (interruptLine_ != nullptr)
            interruptLine_->drive(interruptDriver_, !verticalInterrupt_);
    }

    // the bt453: A3-A2 complemented are C1-C0
    // the colour is complemented, the entry number not
    void accessColourTable(BusCycle& c, uint32_t within) {
        // A3-A2 complemented give C1-C0
        const unsigned control = (~(within >> 2)) & 0x3u;
        const bool write = c.kind == AccessKind::Write;
        const uint8_t raw = static_cast<uint8_t>(c.data & 0xFFu);
        // only the colour is complemented
        const uint8_t colour = static_cast<uint8_t>(~raw & 0xFFu);

        switch (control) {
            case 0u:  // C1C0 = 00, address register
            case 2u:  // C1C0 = 10, the same register
                if (write) {
                    // write the address register
                    clutEntry_ = colour;  // the same inversion as the data
                    clutComponent_ = 0;
                } else {
                    // read the address register
                    c.data = static_cast<BusData>(~clutEntry_ & 0xFFu);
                }
                return;

            case 1u:  // C1C0 = 01, colour palette
                clutOverlay_ = false;
                accessColourValue(c, write, colour, palette_.data(),
                                  palette_.size(), unsigned(clutEntry_));
                return;

            default:  // C1C0 = 11, overlay registers
                clutOverlay_ = true;
                // overlay registers start at $01
                if (clutEntry_ == 0 || clutEntry_ > 3) {
                    if (!write) c.data = 0;
                    // the address still advances
                    advanceColour(write);
                    return;
                }
                accessColourValue(c, write, colour, overlay_.data(),
                                  overlay_.size(), unsigned(clutEntry_) - 1u);
                return;
        }
    }

    // one red, green or blue access
    void accessColourValue(BusCycle& c, bool write, uint8_t byte,
                           uint8_t* store, size_t size, unsigned entry) {
        const size_t at = size_t(entry) * 3u + clutComponent_;
        if (write) {
            // red and green wait for blue
            if (clutComponent_ == 0) clutRed_ = byte;
            else if (clutComponent_ == 1) clutGreen_ = byte;
            else if (at < size) {
                store[at - 2] = clutRed_;
                store[at - 1] = clutGreen_;
                store[at] = byte;
            }
        } else {
            c.data = at < size ? static_cast<BusData>(~store[at] & 0xFFu) : 0;
        }
        advanceColour(write);
    }

    // the component counts modulo 3, then the entry steps
    void advanceColour(bool) {
        if (++clutComponent_ == 3u) {
            clutComponent_ = 0;
            ++clutEntry_;  // wraps at 256
        }
    }

public:
    // palette entry for a pixel: left justified, complemented
    static unsigned paletteIndexFor(unsigned pixel, unsigned depth) {
        if (depth == 0 || depth > 8) return 0;
        const unsigned fill = (1u << (8u - depth)) - 1u;
        return ~((pixel << (8u - depth)) | fill) & 0xFFu;
    }

    // 256 entries of red, green, blue
    const uint8_t* palette() const { return palette_.data(); }
    static constexpr unsigned kPaletteEntries = 256;

    // colours indexed by pixel value for this depth
    const uint8_t* paletteForDepth() const {
        const unsigned depth = bitsPerPixel();
        if (depth == 0) return nullptr;
        const unsigned count = 1u << depth;
        for (unsigned pixel = 0; pixel < count; ++pixel) {
            const unsigned e = paletteIndexFor(pixel, depth);
            resolved_[pixel * 3u + 0u] = palette_[e * 3u + 0u];
            resolved_[pixel * 3u + 1u] = palette_[e * 3u + 1u];
            resolved_[pixel * 3u + 2u] = palette_[e * 3u + 2u];
        }
        return resolved_.data();
    }

private:
    static void serveMemory(BusCycle& c, uint8_t* block, size_t size,
                            size_t at) {
        if (c.kind == AccessKind::Read) {
            BusData v = 0;
            for (unsigned i = 0; i < c.size; ++i)
                v = (v << 8) | block[(at + i) % size];
            c.data = v;
        } else if (c.kind == AccessKind::Write) {
            for (unsigned i = 0; i < c.size; ++i) {
                const unsigned shift = (c.size - 1 - i) * 8;
                block[(at + i) % size] =
                    static_cast<uint8_t>((c.data >> shift) & 0xFFu);
            }
        }
        c.termination = Termination::Dtack;
    }

    std::array<uint8_t, kFrameBufferBytes> frameBuffer_{};
    // as written, the complement of the chip's
    std::array<uint8_t, kTfbRegisters> tfb_{};
    // the bt453 palette, red first
    std::array<uint8_t, 256u * 3u> palette_{};
    // three overlay registers at $01-$03
    std::array<uint8_t, 3u * 3u> overlay_{};
    // ADDR: entry and component
    uint8_t clutEntry_ = 0;
    unsigned clutComponent_ = 0;
    // red and green held for the blue write
    uint8_t clutRed_ = 0;
    uint8_t clutGreen_ = 0;
    bool clutOverlay_ = false;
    // scratch for paletteForDepth
    mutable std::array<uint8_t, 256u * 3u> resolved_{};
    // whether the card still raises vbl interrupts
    bool generating_ = true;
    bool interlaced_ = false;
    bool verticalInterrupt_ = false;
    Machine* machine_ = nullptr;
    Signal* interruptLine_ = nullptr;
    int interruptDriver_ = 0;
    unsigned long long raised_ = 0;
    unsigned long long cleared_ = 0;
    unsigned long long frameBufferHits_ = 0;
    unsigned long long controlHits_ = 0;
};

}  // namespace happymac
