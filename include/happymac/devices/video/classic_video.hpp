// classic_video.hpp - the classic macintosh video timing generator
// references: Inside Macintosh Vol III "The Video Interface"; Inside Macintosh Vol IV ch. 28; GMFH ch. 4, 12

#pragma once

#include <cstring>
#include <functional>
#include <vector>

#include "happymac/machines/machine.hpp"
#include "happymac/core/memory.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// no registers: a bus master reading ram, and the master rhythm
class ClassicVideo {
public:
    // --- geometry (IM III) ---
    // 15 667 200 / (704 x 370) = 60.1474 Hz
    static constexpr unsigned kVisiblePixelsPerLine  = 512;
    static constexpr unsigned kBlankingPixelsPerLine = 192;
    static constexpr unsigned kPixelsPerLine         = 704;
    static constexpr unsigned kVisibleLines          = 342;
    static constexpr unsigned kBlankingLines         = 28;
    static constexpr unsigned kLinesPerFrame         = 370;

    // 512 one-bit pixels: 64 bytes a line
    static constexpr unsigned kBytesPerLine = kVisiblePixelsPerLine / 8;
    static constexpr size_t kFrameBytes =
        static_cast<size_t>(kBytesPerLine) * kVisibleLines;   // 21 888

    // buffers sit a fixed distance below the top of ram (IM IV)
    static constexpr Address kMainScreenOffsetFromTop = 0x5900;
    static constexpr Address kAltScreenOffsetFromTop  = 0xD900;   // main - $8000

    // buffers in their own vram: the se/30
    ClassicVideo(Machine& machine, Ram& ram, Address mainBase,
                 Address alternateBase)
        : ClassicVideo(machine, ram) {
        fixedBases_ = true;
        fixedMain_ = mainBase;
        fixedAlternate_ = alternateBase;
    }

    ClassicVideo(Machine& machine, Ram& ram)
        : machine_(machine),
          ram_(ram),
          horizontalBlank_(machine.addSignal("vH4", Combine::Exclusive)),
          verticalBlank_(machine.addSignal("VBL", Combine::Exclusive)),
          screenPage2_(machine.addSignal("vPage2", Combine::Exclusive, true)),
          frameBuffer_(kFrameBytes, 0) {
        horizontalDriver_ = horizontalBlank_.addDriver();
        verticalDriver_ = verticalBlank_.addDriver();
    }

    // /VH4, via port b bit 6; asserted is blanking
    Signal& horizontalBlanking() { return horizontalBlank_; }

    // vertical blanking, to via CA1
    Signal& verticalBlanking() { return verticalBlank_; }

    // vPage2, via port a bit 6; asserted is main
    Signal& screenPage() { return screenPage2_; }

    // each horizontal blank; sound and disk take their turn
    using LineHook = std::function<void(unsigned line)>;
    void onScanLineEnd(LineHook hook) { lineHook_ = std::move(hook); }

    // free-running while powered
    void start();

    Address mainScreenBase() const {
        if (fixedBases_) return fixedMain_;
        return static_cast<Address>(ram_.size()) - kMainScreenOffsetFromTop;
    }
    Address alternateScreenBase() const {
        if (fixedBases_) return fixedAlternate_;
        return static_cast<Address>(ram_.size()) - kAltScreenOffsetFromTop;
    }
    Address currentScreenBase() const {
        return screenPage2_.level() ? mainScreenBase() : alternateScreenBase();
    }

    // raw frame bits; 1 is black
    const uint8_t* frame() const { return frameBuffer_.data(); }

    unsigned line() const { return line_; }
    unsigned frameCount() const { return frameCount_; }
    bool inVerticalBlanking() const { return line_ >= kVisibleLines; }

private:
    void beginLine();
    void beginHorizontalBlanking();
    void captureLine(unsigned y);

    Machine& machine_;
    Ram& ram_;
    Signal& horizontalBlank_;
    Signal& verticalBlank_;
    Signal& screenPage2_;
    int horizontalDriver_ = 0;
    int verticalDriver_ = 0;
    LineHook lineHook_;
    std::vector<uint8_t> frameBuffer_;
    Tick dotTicks_ = 0;
    unsigned line_ = 0;
    unsigned frameCount_ = 0;
    bool fixedBases_ = false;
    Address fixedMain_ = 0;
    Address fixedAlternate_ = 0;
};

}  // namespace happymac
