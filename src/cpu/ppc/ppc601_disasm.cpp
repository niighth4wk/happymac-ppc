// ppc601_disasm.cpp - text for one 601 instruction word
// references: PowerPC 601 RISC Microprocessor User's Manual, ch. 10 and appendix A

#include "happymac/cpu/ppc/ppc601.hpp"

#include <cstdarg>
#include <cstdio>

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {

std::string format(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char* f, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, f);
    std::vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

const char* dForm(unsigned op) {
    static const char* const names[16] = {"lwz", "lwzu", "lbz", "lbzu", "stw", "stwu", "stb", "stbu",
                                          "lhz", "lhzu", "lha", "lhau", "sth", "sthu", "lmw", "stmw"};
    return names[op - 32];
}

struct Named { unsigned xo; const char* name; };

// opcode 31, XO-form (9-bit xo): rD,rA,rB with o and . suffixes
constexpr Named kXo31[] = {
    {266, "add"}, {10, "addc"}, {138, "adde"}, {234, "addme"}, {202, "addze"}, {40, "subf"},
    {8, "subfc"}, {136, "subfe"}, {232, "subfme"}, {200, "subfze"}, {104, "neg"}, {235, "mullw"},
    {75, "mulhw"}, {11, "mulhwu"}, {491, "divw"}, {459, "divwu"}, {107, "mul"}, {264, "doz"},
    {331, "div"}, {363, "divs"}, {360, "abs"}, {488, "nabs"},
};
// opcode 31, logic: rA,rS,rB with .
constexpr Named kLogic31[] = {
    {28, "and"}, {60, "andc"}, {444, "or"}, {412, "orc"}, {316, "xor"}, {476, "nand"},
    {124, "nor"}, {284, "eqv"}, {24, "slw"}, {536, "srw"}, {792, "sraw"},
};
// opcode 31, indexed loads and stores: rD,rA,rB
constexpr Named kIndexed31[] = {
    {23, "lwzx"}, {55, "lwzux"}, {87, "lbzx"}, {119, "lbzux"}, {279, "lhzx"}, {311, "lhzux"},
    {343, "lhax"}, {375, "lhaux"}, {534, "lwbrx"}, {790, "lhbrx"}, {20, "lwarx"}, {533, "lswx"},
    {151, "stwx"}, {183, "stwux"}, {215, "stbx"}, {247, "stbux"}, {407, "sthx"}, {439, "sthux"},
    {662, "stwbrx"}, {918, "sthbrx"}, {150, "stwcx."}, {661, "stswx"}, {310, "eciwx"},
    {438, "ecowx"},
};
// opcode 31, rA,rB alone
constexpr Named kCache31[] = {
    {54, "dcbst"}, {86, "dcbf"}, {246, "dcbtst"}, {278, "dcbt"}, {470, "dcbi"}, {982, "icbi"},
    {1014, "dcbz"},
};
// opcode 19, crbD,crbA,crbB
constexpr Named kCr19[] = {
    {33, "crnor"}, {129, "crandc"}, {193, "crxor"}, {225, "crnand"}, {257, "crand"},
    {289, "creqv"}, {417, "crorc"}, {449, "cror"},
};

// opcodes 48-55, and opcode 31's indexed forms 535-759, 32 apart
const char* const kFloatLoadStore[8] = {"lfs", "lfsu", "lfd", "lfdu", "stfs", "stfsu", "stfd", "stfdu"};
// opcode 63, frD,frB
constexpr Named kFloatMove63[] = {
    {72, "fmr"}, {40, "fneg"}, {264, "fabs"}, {136, "fnabs"}, {12, "frsp"}, {14, "fctiw"},
    {15, "fctiwz"},
};
// opcodes 59 and 63, a-form (5-bit xo)
constexpr Named kFloatArith[] = {
    {18, "fdiv"}, {20, "fsub"}, {21, "fadd"}, {25, "fmul"}, {28, "fmsub"}, {29, "fmadd"},
    {30, "fnmsub"}, {31, "fnmadd"},
};

template <size_t N>
const char* find(const Named (&table)[N], unsigned xo) {
    for (const Named& n : table)
        if (n.xo == xo) return n.name;
    return nullptr;
}

std::string branchSuffix(uint32_t w) { return std::string(lk(w) ? "l" : "") + (aa(w) ? "a" : ""); }

}  // namespace

std::string Ppc601::disassemble(uint32_t w, uint32_t address) {
    const unsigned op = opcode(w), d = rD(w), a = rA(w), b = rB(w);
    const int32_t si = simm(w);
    const uint32_t ui = uimm(w);
    const char* dot = rc(w) ? "." : "";
    switch (op) {
    case 3: return format("twi %u,r%u,%d", d, a, si);
    case 7: return format("mulli r%u,r%u,%d", d, a, si);
    case 8: return format("subfic r%u,r%u,%d", d, a, si);
    case 9: return format("dozi r%u,r%u,%d", d, a, si);
    case 10: return format("cmpli cr%u,r%u,$%X", crfD(w), a, ui);
    case 11: return format("cmpi cr%u,r%u,%d", crfD(w), a, si);
    case 12: return format("addic r%u,r%u,%d", d, a, si);
    case 13: return format("addic. r%u,r%u,%d", d, a, si);
    case 14: return a ? format("addi r%u,r%u,%d", d, a, si) : format("li r%u,%d", d, si);
    case 15: return a ? format("addis r%u,r%u,$%X", d, a, ui) : format("lis r%u,$%X", d, ui);
    case 16: {
        const uint32_t bd = uint32_t(int32_t(int16_t(w & 0xFFFC)));
        return format("bc%s %u,%u,$%08X", branchSuffix(w).c_str(), d, a, aa(w) ? bd : address + bd);
    }
    case 17: return "sc";
    case 18: {
        uint32_t li = w & 0x03FFFFFCu;
        if (li & 0x02000000u) li |= 0xFC000000u;
        return format("b%s $%08X", branchSuffix(w).c_str(), aa(w) ? li : address + li);
    }
    case 19: {
        const unsigned xo = xo10(w);
        if (xo == 0) return format("mcrf cr%u,cr%u", crfD(w), crfS(w));
        if (xo == 16) return format("bclr%s %u,%u", lk(w) ? "l" : "", d, a);
        if (xo == 528) return format("bcctr%s %u,%u", lk(w) ? "l" : "", d, a);
        if (xo == 50) return "rfi";
        if (xo == 150) return "isync";
        if (const char* n = find(kCr19, xo)) return format("%s %u,%u,%u", n, d, a, b);
        break;
    }
    case 20: return format("rlwimi%s r%u,r%u,%u,%u,%u", dot, a, d, b, mb(w), me(w));
    case 21: return format("rlwinm%s r%u,r%u,%u,%u,%u", dot, a, d, b, mb(w), me(w));
    case 22: return format("rlmi%s r%u,r%u,r%u,%u,%u", dot, a, d, b, mb(w), me(w));
    case 23: return format("rlwnm%s r%u,r%u,r%u,%u,%u", dot, a, d, b, mb(w), me(w));
    case 24: return w == 0x60000000u ? std::string("nop") : format("ori r%u,r%u,$%X", a, d, ui);
    case 25: return format("oris r%u,r%u,$%X", a, d, ui);
    case 26: return format("xori r%u,r%u,$%X", a, d, ui);
    case 27: return format("xoris r%u,r%u,$%X", a, d, ui);
    case 28: return format("andi. r%u,r%u,$%X", a, d, ui);
    case 29: return format("andis. r%u,r%u,$%X", a, d, ui);
    case 31: {
        const unsigned x10 = xo10(w), x9 = xo9(w);
        if (const char* n = find(kIndexed31, x10)) return format("%s r%u,r%u,r%u", n, d, a, b);
        if (const char* n = find(kCache31, x10)) return format("%s r%u,r%u", n, a, b);
        if (const char* n = find(kXo31, x9))
            return format("%s%s%s r%u,r%u,r%u", n, oe(w) ? "o" : "", dot, d, a, b);
        if (const char* n = find(kLogic31, x10)) {
            if (x10 == 444 && d == b) return format("mr%s r%u,r%u", dot, a, d);
            return format("%s%s r%u,r%u,r%u", n, dot, a, d, b);
        }
        switch (x10) {
        case 0: return format("cmp cr%u,r%u,r%u", crfD(w), a, b);
        case 32: return format("cmpl cr%u,r%u,r%u", crfD(w), a, b);
        case 4: return format("tw %u,r%u,r%u", d, a, b);
        case 954: return format("extsb%s r%u,r%u", dot, a, d);
        case 922: return format("extsh%s r%u,r%u", dot, a, d);
        case 26: return format("cntlzw%s r%u,r%u", dot, a, d);
        case 824: return format("srawi%s r%u,r%u,%u", dot, a, d, b);
        case 19: return format("mfcr r%u", d);
        case 144: return format("mtcrf $%02X,r%u", (w >> 12) & 0xFF, d);
        case 512: return format("mcrxr cr%u", crfD(w));
        case 339: return format("mfspr r%u,%u", d, sprField(w));
        case 467: return format("mtspr %u,r%u", sprField(w), d);
        case 83: return format("mfmsr r%u", d);
        case 146: return format("mtmsr r%u", d);
        case 595: return format("mfsr r%u,%u", d, (w >> 16) & 15);
        case 659: return format("mfsrin r%u,r%u", d, b);
        case 210: return format("mtsr %u,r%u", (w >> 16) & 15, d);
        case 242: return format("mtsrin r%u,r%u", d, b);
        case 598: return "sync";
        case 854: return "eieio";
        case 306: return format("tlbie r%u", b);
        case 597: return format("lswi r%u,r%u,%u", d, a, b);
        case 725: return format("stswi r%u,r%u,%u", d, a, b);
        default: break;
        }
        if (x10 >= 535 && x10 <= 759 && (x10 - 535) % 32 == 0)
            return format("%sx f%u,r%u,r%u", kFloatLoadStore[(x10 - 535) / 32], d, a, b);
        break;
    }
    case 59:
    case 63: {
        const unsigned x10 = xo10(w), c = (w >> 6) & 31;
        const char* single = op == 59 ? "s" : "";
        if (op == 63) {
            if (const char* n = find(kFloatMove63, x10)) return format("%s%s f%u,f%u", n, dot, d, b);
            switch (x10) {
            case 0: return format("fcmpu cr%u,f%u,f%u", crfD(w), a, b);
            case 32: return format("fcmpo cr%u,f%u,f%u", crfD(w), a, b);
            case 583: return format("mffs%s f%u", dot, d);
            case 64: return format("mcrfs cr%u,cr%u", crfD(w), crfS(w));
            case 134: return format("mtfsfi%s cr%u,%u", dot, crfD(w), (w >> 12) & 15);
            case 711: return format("mtfsf%s $%02X,f%u", dot, (w >> 17) & 0xFF, b);
            case 70: return format("mtfsb0%s %u", dot, d);
            case 38: return format("mtfsb1%s %u", dot, d);
            default: break;
            }
        }
        const unsigned x5 = (w >> 1) & 31;
        if (const char* n = find(kFloatArith, x5)) {
            if (x5 == 25) return format("%s%s%s f%u,f%u,f%u", n, single, dot, d, a, c);
            if (x5 < 28) return format("%s%s%s f%u,f%u,f%u", n, single, dot, d, a, b);
            return format("%s%s%s f%u,f%u,f%u,f%u", n, single, dot, d, a, c, b);
        }
        break;
    }
    default:
        if (op >= 48 && op <= 55) return format("%s f%u,%d(r%u)", kFloatLoadStore[op - 48], d, si, a);
        if (op >= 32 && op <= 47) return format("%s r%u,%d(r%u)", dForm(op), d, si, a);
        break;
    }
    return format("dc.l $%08X", w);
}

}  // namespace happymac
