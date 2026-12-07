// mac_roman.hpp - the mac os roman character set
// references: Apple's Mac OS Roman mapping; the color classic rom's case table

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace happymac::macroman {

// mac roman $80-$FF as unicode; $DB is the currency sign (system 7)
inline constexpr std::array<char32_t, 128> kHighHalf = {
    0x00C4, 0x00C5, 0x00C7, 0x00C9, 0x00D1, 0x00D6, 0x00DC, 0x00E1,   // $80
    0x00E0, 0x00E2, 0x00E4, 0x00E3, 0x00E5, 0x00E7, 0x00E9, 0x00E8,
    0x00EA, 0x00EB, 0x00ED, 0x00EC, 0x00EE, 0x00EF, 0x00F1, 0x00F3,   // $90
    0x00F2, 0x00F4, 0x00F6, 0x00F5, 0x00FA, 0x00F9, 0x00FB, 0x00FC,
    0x2020, 0x00B0, 0x00A2, 0x00A3, 0x00A7, 0x2022, 0x00B6, 0x00DF,   // $A0
    0x00AE, 0x00A9, 0x2122, 0x00B4, 0x00A8, 0x2260, 0x00C6, 0x00D8,
    0x221E, 0x00B1, 0x2264, 0x2265, 0x00A5, 0x00B5, 0x2202, 0x2211,   // $B0
    0x220F, 0x03C0, 0x222B, 0x00AA, 0x00BA, 0x03A9, 0x00E6, 0x00F8,
    0x00BF, 0x00A1, 0x00AC, 0x221A, 0x0192, 0x2248, 0x2206, 0x00AB,   // $C0
    0x00BB, 0x2026, 0x00A0, 0x00C0, 0x00C3, 0x00D5, 0x0152, 0x0153,
    0x2013, 0x2014, 0x201C, 0x201D, 0x2018, 0x2019, 0x00F7, 0x25CA,   // $D0
    0x00FF, 0x0178, 0x2044, 0x00A4, 0x2039, 0x203A, 0xFB01, 0xFB02,
    0x2021, 0x00B7, 0x201A, 0x201E, 0x2030, 0x00C2, 0x00CA, 0x00C1,   // $E0
    0x00CB, 0x00C8, 0x00CD, 0x00CE, 0x00CF, 0x00CC, 0x00D3, 0x00D4,
    0xF8FF, 0x00D2, 0x00DA, 0x00DB, 0x00D9, 0x0131, 0x02C6, 0x02DC,   // $F0
    0x00AF, 0x02D8, 0x02D9, 0x02DA, 0x00B8, 0x02DD, 0x02DB, 0x02C7,
};

inline char32_t toUnicode(uint8_t c) { return c < 0x80 ? char32_t(c) : kHighHalf[c - 0x80]; }

// the byte for a code point, if any
inline std::optional<uint8_t> fromUnicode(char32_t u) {
    if (u < 0x80) return uint8_t(u);
    for (unsigned i = 0; i < 128; ++i)
        if (kHighHalf[i] == u) return uint8_t(0x80 + i);
    return std::nullopt;
}

// mac roman to utf-8
inline std::string toUtf8(const std::string& mac) {
    std::string out;
    for (unsigned char c : mac) {
        const char32_t u = toUnicode(c);
        if (u < 0x80) {
            out += char(u);
        } else if (u < 0x800) {
            out += char(0xC0 | (u >> 6));
            out += char(0x80 | (u & 0x3F));
        } else {
            out += char(0xE0 | (u >> 12));
            out += char(0x80 | ((u >> 6) & 0x3F));
            out += char(0x80 | (u & 0x3F));
        }
    }
    return out;
}

// utf-8 to mac roman; nothing if unmappable
inline std::optional<std::string> fromUtf8(const std::string& utf8) {
    std::string out;
    for (size_t i = 0; i < utf8.size();) {
        const unsigned char c = utf8[i];
        char32_t u = 0;
        unsigned more = 0;
        if (c < 0x80) { u = c; }
        else if ((c & 0xE0) == 0xC0) { u = c & 0x1F; more = 1; }
        else if ((c & 0xF0) == 0xE0) { u = c & 0x0F; more = 2; }
        else if ((c & 0xF8) == 0xF0) { u = c & 0x07; more = 3; }
        else return std::nullopt;
        if (i + 1 + more > utf8.size()) return std::nullopt;
        for (unsigned k = 1; k <= more; ++k) {
            const unsigned char d = utf8[i + k];
            if ((d & 0xC0) != 0x80) return std::nullopt;
            u = (u << 6) | (d & 0x3F);
        }
        i += 1 + more;
        const auto b = fromUnicode(u);
        if (!b) return std::nullopt;
        out += char(*b);
    }
    return out;
}

}  // namespace happymac::macroman
