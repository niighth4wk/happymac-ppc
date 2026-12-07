// mac_text.cpp - the mac os text encodings
// references: Apple's encoding mapping tables (2005); the Unicode Standard ch. 3

#include "happymac/text/mac_text.hpp"

#include <algorithm>

#include "happymac/text/mac_roman.hpp"

namespace happymac::mactext {

namespace {

const detail::Table* table(uint32_t encoding) {
    for (size_t i = 0; i < detail::kTableCount; ++i)
        if (detail::kTables[i].encoding == encoding) return &detail::kTables[i];
    return nullptr;
}

// the characters for a code, if any
bool lookup(const detail::Table& t, uint16_t code, std::u32string& out) {
    const uint16_t* end = t.codes + t.count;
    const uint16_t* it = std::lower_bound(t.codes, end, code);
    if (it == end || *it != code) return false;
    const uint32_t v = t.values[it - t.codes];
    if (v & 0x80000000u) {
        for (const char32_t* p = detail::kSequencePool + (v & 0x7FFFFFFFu); *p; ++p) out += *p;
    } else {
        out += char32_t(v);
    }
    return true;
}

}  // namespace

std::vector<Encoding> encodings() {
    std::vector<Encoding> out{{kRoman, "Roman (Western)"}};
    for (size_t i = 0; i < detail::kTableCount; ++i)
        out.push_back({detail::kTables[i].encoding, detail::kTables[i].name});
    return out;
}

bool known(uint32_t encoding) { return encoding == kRoman || table(encoding); }

std::optional<uint32_t> forScript(uint8_t scriptCode) {
    // a script's default encoding has its number
    if (scriptCode == 0) return kRoman;
    if (table(scriptCode)) return uint32_t(scriptCode);
    return std::nullopt;
}

std::u32string toUnicode(uint32_t encoding, const std::string& bytes) {
    std::u32string out;
    const detail::Table* t = table(encoding);
    if (!t) {
        for (unsigned char c : bytes) out += macroman::toUnicode(c);
        return out;
    }
    for (size_t i = 0; i < bytes.size(); ++i) {
        const uint8_t b = uint8_t(bytes[i]);
        // below $20 is ascii in every encoding
        if (b < 0x20) { out += char32_t(b); continue; }
        if (lookup(*t, b, out)) continue;
        // a two-byte code's lead byte
        if (i + 1 < bytes.size() && lookup(*t, uint16_t(b << 8 | uint8_t(bytes[i + 1])), out)) {
            ++i;
            continue;
        }
        out += char32_t(0xFFFD);
    }
    return out;
}

std::optional<std::string> fromUnicode(uint32_t encoding, const std::u32string& text) {
    std::string out;
    const detail::Table* t = table(encoding);
    for (char32_t u : text) {
        if (!t) {
            auto b = macroman::fromUnicode(u);
            if (!b) return std::nullopt;
            out += char(*b);
            continue;
        }
        if (u < 0x20) { out += char(u); continue; }
        const uint32_t* end = t->reverseUnicode + t->reverseCount;
        const uint32_t* it = std::lower_bound(t->reverseUnicode, end, uint32_t(u));
        if (it == end || *it != u) return std::nullopt;
        const uint16_t code = t->reverseCodes[it - t->reverseUnicode];
        if (code > 0xFF) out += char(code >> 8);
        out += char(code & 0xFF);
    }
    return out;
}

std::u32string recompose(const std::u32string& text) {
    // hangul composition (unicode ch. 3)
    constexpr char32_t kSBase = 0xAC00, kLBase = 0x1100, kVBase = 0x1161, kTBase = 0x11A7;
    constexpr char32_t kLCount = 19, kVCount = 21, kTCount = 28;
    std::u32string out;
    for (char32_t c : text) {
        if (!out.empty()) {
            const char32_t last = out.back();
            if (last >= kLBase && last < kLBase + kLCount && c >= kVBase && c < kVBase + kVCount) {
                out.back() = kSBase + ((last - kLBase) * kVCount + (c - kVBase)) * kTCount;
                continue;
            }
            if (last >= kSBase && last < kSBase + kLCount * kVCount * kTCount &&
                (last - kSBase) % kTCount == 0 && c > kTBase && c < kTBase + kTCount) {
                out.back() = last + (c - kTBase);
                continue;
            }
            const detail::Composition* end = detail::kCompositions + detail::kCompositionCount;
            const detail::Composition* it = std::lower_bound(
                detail::kCompositions, end, std::pair{last, c}, [](const detail::Composition& k, auto key) {
                    return k.base != key.first ? k.base < key.first : k.mark < key.second;
                });
            if (it != end && it->base == last && it->mark == c) {
                out.back() = it->composed;
                continue;
            }
        }
        out += c;
    }
    return out;
}

std::string utf8(const std::u32string& text) {
    std::string out;
    for (char32_t u : text) {
        if (u < 0x80) {
            out += char(u);
        } else if (u < 0x800) {
            out += char(0xC0 | (u >> 6));
            out += char(0x80 | (u & 0x3F));
        } else if (u < 0x10000) {
            out += char(0xE0 | (u >> 12));
            out += char(0x80 | ((u >> 6) & 0x3F));
            out += char(0x80 | (u & 0x3F));
        } else {
            out += char(0xF0 | (u >> 18));
            out += char(0x80 | ((u >> 12) & 0x3F));
            out += char(0x80 | ((u >> 6) & 0x3F));
            out += char(0x80 | (u & 0x3F));
        }
    }
    return out;
}

std::u32string fromUtf8Text(const std::string& s) {
    std::u32string out;
    for (size_t i = 0; i < s.size();) {
        const uint8_t c = uint8_t(s[i]);
        const int extra = c < 0x80 ? 0 : c < 0xE0 ? 1 : c < 0xF0 ? 2 : 3;
        char32_t u = extra == 0 ? c : extra == 1 ? (c & 0x1F) : extra == 2 ? (c & 0x0F) : (c & 0x07);
        if (i + size_t(extra) >= s.size()) break;  // a sequence cut short
        for (int k = 1; k <= extra; ++k) u = u << 6 | (uint8_t(s[i + size_t(k)]) & 0x3F);
        out += u;
        i += size_t(extra) + 1;
    }
    return out;
}

std::string toUtf8(uint32_t encoding, const std::string& bytes) { return utf8(toUnicode(encoding, bytes)); }

std::optional<std::string> fromUtf8(uint32_t encoding, const std::string& text) {
    return fromUnicode(encoding, fromUtf8Text(text));
}

}  // namespace happymac::mactext
