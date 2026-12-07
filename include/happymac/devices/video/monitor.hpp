// monitor.hpp - an apple monitor, by its sense lines
// references: GMFH table 12-2; LC III Developer Note table 1-6; LC 475/Quadra 605 Developer Note table 1-4

#pragma once

#include <cstdint>

namespace happymac {

// standard sense code, and extended sense through tied lines
// extended columns in the quadra 700 driver's order
struct Monitor {
    const char* name;
    // bit n: line n undriven
    uint8_t standard;
    // lines the cable ties
    bool ties01, ties02, ties12;
    unsigned width, height;
    // monochrome shows one gun as grey (blue)
    bool monochrome = false;
    // one-way pulls: line n driven low pulls these lines low
    uint8_t pulls0 = 0, pulls1 = 0, pulls2 = 0;

    // the colour shown for a dac colour
    uint32_t shown(uint32_t dac) const {
        if (!monochrome) return dac & 0xFFFFFFu;
        const uint32_t grey = dac & 0xFFu;
        return (grey << 16) | (grey << 8) | grey;
    }

    // levels with the lines clear in released driven low
    uint8_t levels(uint8_t released) const {
        uint8_t v = uint8_t(standard & released & 7u);
        auto pull = [&](unsigned a, unsigned b, bool tied) {
            if (!tied) return;
            if (!(released >> a & 1u)) v = uint8_t(v & ~(1u << b));
            if (!(released >> b & 1u)) v = uint8_t(v & ~(1u << a));
        };
        pull(0, 1, ties01);
        pull(0, 2, ties02);
        pull(1, 2, ties12);
        if (!(released & 1u)) v = uint8_t(v & ~pulls0);
        if (!(released & 2u)) v = uint8_t(v & ~pulls1);
        if (!(released & 4u)) v = uint8_t(v & ~pulls2);
        return v;
    }
};

// standard and extended codes (GMFH 12-2, LC III 1-6)
inline constexpr Monitor kMonitor13InchRgb{"Apple 13\" RGB (640 x 480)", 0b110, false, false, false, 640, 480};
inline constexpr Monitor kMonitor12InchRgb{"Apple 12\" RGB (512 x 384)", 0b010, false, false, false, 512, 384};
inline constexpr Monitor kMonitorPortrait{"Apple Portrait (640 x 870)", 0b001, false, false, false, 640, 870, true};
inline constexpr Monitor kMonitorTwoPage{"Apple Two-Page (1152 x 870)", 0b011, false, false, false, 1152, 870, true};
inline constexpr Monitor kMonitor21InchRgb{"Apple 21\" RGB (1152 x 870)", 0b000, false, false, false, 1152, 870};
inline constexpr Monitor kMonitor16InchRgb{"Apple 16\" RGB (832 x 624)", 0b111, false, true, false, 832, 624};
inline constexpr Monitor kMonitor19InchRgb{"Apple 19\" RGB (1024 x 768)", 0b111, true, false, false, 1024, 768};
inline constexpr Monitor kMonitorVga{"VGA (640 x 480)", 0b111, false, false, true, 640, 480};
// broadcast encoders, extended codes $14 and $00 (Designing PCI Cards and Drivers ch. 13)
// ntsc: lines 1 and 2 tied, line 0 pulls both
inline constexpr Monitor kMonitorNtsc{"NTSC (640 x 480)", 0b111, false, false, true, 640, 480,
                                      false, 0b110};
// pal: all three lines tied
inline constexpr Monitor kMonitorPal{"PAL (768 x 576)", 0b111, true, true, true, 768, 576};
inline constexpr Monitor kMonitorNone{"No monitor", 0b111, false, false, false, 0, 0};

}  // namespace happymac
