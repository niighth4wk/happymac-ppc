// ppc601_internal.hpp - instruction fields shared by the 601's source files
// references: PowerPC 601 RISC Microprocessor User's Manual, ch. 3 and 10 (instruction formats)

#pragma once

#include <cstdint>

namespace happymac::ppc {

// --- fields, IBM bit numbering ---
inline unsigned opcode(uint32_t w) { return w >> 26; }
inline unsigned rD(uint32_t w) { return (w >> 21) & 31; }  // also rS, BO, crfD<<2, TO
inline unsigned rA(uint32_t w) { return (w >> 16) & 31; }  // also BI
inline unsigned rB(uint32_t w) { return (w >> 11) & 31; }  // also SH
inline unsigned mb(uint32_t w) { return (w >> 6) & 31; }
inline unsigned me(uint32_t w) { return (w >> 1) & 31; }
inline unsigned xo10(uint32_t w) { return (w >> 1) & 0x3FF; }
inline unsigned xo9(uint32_t w) { return (w >> 1) & 0x1FF; }
inline bool rc(uint32_t w) { return (w & 1) != 0; }
inline bool oe(uint32_t w) { return ((w >> 10) & 1) != 0; }
inline bool lk(uint32_t w) { return (w & 1) != 0; }
inline bool aa(uint32_t w) { return ((w >> 1) & 1) != 0; }
inline int32_t simm(uint32_t w) { return int16_t(w & 0xFFFF); }
inline uint32_t uimm(uint32_t w) { return w & 0xFFFF; }
inline unsigned crfD(uint32_t w) { return (w >> 23) & 7; }
inline unsigned crfS(uint32_t w) { return (w >> 18) & 7; }
// the split spr field, halves swapped (601UM 3.7.2)
inline unsigned sprField(uint32_t w) { return ((w >> 16) & 31) | (((w >> 11) & 31) << 5); }
// bit 0 of the encoded field: set for a supervisor register
inline bool sprSupervisor(unsigned spr) { return (spr & 0x10) != 0; }

// MASK(mb, me): ones from bit mb to bit me, wrapping (601UM rlwinm)
inline uint32_t mask(unsigned b, unsigned e) {
    const uint32_t fromB = 0xFFFFFFFFu >> b;
    const uint32_t toE = 0xFFFFFFFFu << (31 - e);
    return b <= e ? (fromB & toE) : (fromB | toE);
}

// --- fpscr bits, ibm numbering (601UM table 2-1, table 5-17) ---
constexpr uint32_t fpscrBit(unsigned n) { return 1u << (31 - n); }
inline constexpr uint32_t kFx = fpscrBit(0), kFex = fpscrBit(1), kVx = fpscrBit(2);
inline constexpr uint32_t kOx = fpscrBit(3), kUx = fpscrBit(4), kZx = fpscrBit(5), kXx = fpscrBit(6);
inline constexpr uint32_t kVxSnan = fpscrBit(7), kVxIsi = fpscrBit(8), kVxIdi = fpscrBit(9),
                          kVxZdz = fpscrBit(10), kVxImz = fpscrBit(11), kVxVc = fpscrBit(12),
                          kVxCvi = fpscrBit(23);
// vxsnan, vxisi, vxidi, vxzdz, vximz, vxvc (7-12) and vxcvi (23)
inline constexpr uint32_t kInvalidBits = 0x01F80000u | kVxCvi;
inline constexpr uint32_t kFr = fpscrBit(13), kFi = fpscrBit(14);
// fprf: the class bit c (15) and fpcc (16-19)
inline constexpr unsigned kFprfShift = 12;
inline constexpr uint32_t kFprf = 0x1Fu << kFprfShift, kFpcc = 0xFu << kFprfShift;
inline constexpr uint32_t kVe = fpscrBit(24), kOe = fpscrBit(25), kUe = fpscrBit(26), kZe = fpscrBit(27),
                          kXe = fpscrBit(28);
inline constexpr unsigned kRnMask = 3;  // bits 30-31
// the exception bits fx sums: 3-12 and 23 (21 and 22 are not on the 601)
inline constexpr uint32_t kExceptionBits = kOx | kUx | kZx | kXx | kInvalidBits;
// bit 20 and 29 are reserved; vxsoft and vxsqrt (21, 22) are not implemented
inline constexpr uint32_t kFpscrImplemented =
    ~(fpscrBit(20) | fpscrBit(21) | fpscrBit(22) | fpscrBit(29));

// --- segment registers (601UM 6.4, 6.10.1) ---
inline constexpr unsigned kSegmentShift = 28;          // sr0-sr15 each cover 256 MB
inline constexpr uint32_t kSegmentOffset = 0x0FFFFFFFu;
inline bool ioControllerSegment(uint32_t sr) { return (sr & (1u << 31)) != 0; }  // T
// BUID $07F: a memory-forced I/O controller interface segment (601UM 6.10.4)
inline constexpr uint32_t kMemoryForcedBuid = 0x07F;
inline bool memoryForced(uint32_t sr) {
    return ioControllerSegment(sr) && ((sr >> 20) & 0x1FF) == kMemoryForcedBuid;
}

// --- block address translation registers (601UM 6.7.1, figures 6-6, 6-7) ---
inline constexpr unsigned kBatPageShift = 17;               // blpi and pbn count 128 KB
inline constexpr uint32_t kBatBlockIndex = 0x7FFFu;         // 15 bits of blpi, pbn
inline constexpr uint32_t kBatWriteThroughOrInhibit = 0x60u;  // upper W and I
inline constexpr uint32_t kBatKs = 0x8u, kBatKu = 0x4u, kBatPp = 0x3u;
inline constexpr uint32_t kBatValid = 0x40u;                // lower V
inline constexpr uint32_t kBatSizeMask = 0x3Fu;             // lower BSM

// --- page address translation (601UM 6.8, 6.9) ---
inline constexpr unsigned kPageShift = 12;                  // 4 KB pages
inline constexpr uint32_t kPageOffset = 0xFFFu;
inline constexpr uint32_t kPageIndexMask = 0xFFFFu;          // la4-la19
inline constexpr unsigned kApiShift = 10;                    // api: the page index's top 6 bits
inline constexpr uint32_t kSegmentKs = 1u << 30, kSegmentKu = 1u << 29;  // table 6-14
inline constexpr uint32_t kSegmentVsid = 0x00FFFFFFu;
// the utlb: 128 sets by la13-la19, tagged by la4-la12 (figure 6-11)
inline constexpr uint32_t kUtlbSetMask = 0x7Fu;
inline constexpr unsigned kUtlbTagShift = 19;
inline constexpr uint32_t kUtlbTagMask = 0x1FFu;
// hashing: the vsid's low 19 bits xor the page index (figure 6-18)
inline constexpr uint32_t kHashMask = 0x7FFFFu;
inline constexpr unsigned kHashLowBits = 10;                 // used whatever htabmask
// sdr1: htaborg's fixed bits, its nine maskable bits and htabmask (figure 6-17, 6-19)
inline constexpr uint32_t kHtabBase = 0xFE000000u;
inline constexpr unsigned kSdr1MaskableShift = 16;
inline constexpr uint32_t kHtabMask = 0x1FFu;
inline constexpr unsigned kPtegShift = 6;                    // 64-byte ptegs
inline constexpr uint32_t kPtegBytes = 64, kPteBytes = 8;
// pte word 0: v, vsid, h, api; word 1: ppn, r, c, wim, pp (figure 6-14)
inline constexpr uint32_t kPteValid = 0x80000000u;
inline constexpr unsigned kPteVsidShift = 7;
inline constexpr uint32_t kPteH = 0x40u;
inline constexpr uint32_t kPtePpnMask = 0xFFFFF000u;
inline constexpr uint32_t kPteR = 0x100u, kPteC = 0x80u;
inline constexpr uint32_t kPteWriteThroughOrInhibit = 0x60u;
inline constexpr uint32_t kPtePp = 0x3u;

// --- wim, in bat upper and pte word 1 alike (601UM 6.3) ---
inline constexpr uint32_t kWimW = 0x40u, kWimI = 0x20u, kWimM = 0x10u, kWimBits = 0x70u;
// direct translation, and a table search's pte reads: 001 (601UM 6.5, 6.9.2)
inline constexpr uint32_t kWimDirect = kWimM;
// a memory-forced segment: global and noncacheable (601UM 4.6, table 4-7)
inline constexpr uint32_t kWimMemoryForced = kWimI | kWimM;
// hid0 drf and drl: no optional reload of the other sector (601UM table 2-22)
inline constexpr uint32_t kHid0Drf = 0x20u, kHid0Drl = 0x10u;
// hid0 ce (bit 0) and em (bit 16): a tea checkstops only with both (601UM table 2-22)
inline constexpr uint32_t kHid0Ce = 0x80000000u, kHid0Em = 0x00008000u;
// hid0's checkstop source bits; mtspr only clears them (601UM table 2-22)
inline constexpr uint32_t kHid0Sources = 0x7FF00000u, kHid0DoubleMachineCheck = 0x20000000u;
// hid1: m, bits 1-3, the run mode; rm, bits 8-9, the response (601UM table 2-23)
inline constexpr unsigned kHid1ModeShift = 28, kHid1ResponseShift = 22;
enum Hid1Mode : unsigned {
    kRunNormal = 0, kRunLimitedCompare = 2, kRunSingleStep = 4, kRunFullCompare = 6, kRunBranchTarget = 7
};
enum Hid1Response : unsigned { kHardStop = 0, kSoftStop = 1, kTrapToRunMode = 2 };
// hid2: the compare address, bits 0-29 (601UM table 2-24)
inline constexpr uint32_t kHid2Address = 0xFFFFFFFCu;
// hid5: the double word, bits 0-28, and sa, bits 30-31: 01 loads, 10 stores (601UM table 2-25)
inline constexpr uint32_t kHid5DoubleWord = 0xFFFFFFF8u, kHid5Loads = 1u, kHid5Stores = 2u;
inline constexpr uint32_t kPteHistoryOffset = 6;             // the byte holding r

inline uint32_t rotl(uint32_t v, unsigned n) {
    n &= 31;
    return n ? (v << n) | (v >> (32 - n)) : v;
}

}  // namespace happymac::ppc
