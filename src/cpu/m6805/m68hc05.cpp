// m68hc05.cpp - the motorola m68hc05 processor core
// references: M68HC05TB/D rev 2.0 ("TB") table 15; MC68HC05K3 Technical Data table 10-7

#include "happymac/cpu/m6805/m68hc05.hpp"

#include <cstdio>

namespace happymac {

namespace {

// TB, SWI: "PCH <- ($xFFC), PCL <- ($xFFD)" - the SWI vector sits just below
// the reset vector in every M68HC05 part.
constexpr uint16_t kSwiBelowReset = 2;

// TB table 15 and K3 table 10-7: cycles by addressing mode for the register/
// memory group (opcodes $A0-$FF), IMM DIR EXT IX2 IX1 IX. STA and STX take one
// more everywhere, JMP and JSR their own rows.
constexpr unsigned kLoadCycles[6] = {2, 3, 4, 5, 4, 3};
constexpr unsigned kStoreCycles[6] = {0, 4, 5, 6, 5, 4};
constexpr unsigned kJmpCycles[6] = {0, 2, 3, 4, 3, 2};
constexpr unsigned kJsrCycles[6] = {0, 5, 6, 7, 6, 5};

// Read-modify-write group ($30-$7F): DIR 5, A 3, X 3, IX1 6, IX 5; TST one
// fewer where memory is read and not written (DIR 4, IX1 5, IX 4).
constexpr unsigned kRmwCycles[5] = {5, 3, 3, 6, 5};
constexpr unsigned kTstCycles[5] = {4, 3, 3, 5, 4};

}  // namespace

void M68hc05::reset() {
    r_.sp = 0xFF;
    r_.ccr = static_cast<uint8_t>(r_.ccr | kCcrFixed | kI);
    r_.pc = vectorAt(bus_.resetVector());
    waiting_ = stopped_ = halted_ = false;
}

unsigned M68hc05::takeInterrupt(uint16_t vector, unsigned cycles) {
    // TB figure 21: "registers are saved on the stack in the order PCL, PCH,
    // X, A, CCR"; "The I bit is set to 1 as the CPU responds to an interrupt".
    push(static_cast<uint8_t>(r_.pc));
    push(static_cast<uint8_t>(r_.pc >> 8));
    push(r_.x);
    push(r_.a);
    push(static_cast<uint8_t>(r_.ccr | kCcrFixed));
    setFlag(kI, true);
    r_.pc = vectorAt(vector);
    waiting_ = stopped_ = false;
    return cycles;
}

M68hc05::AccessCycles M68hc05::accessCycles(uint8_t op) {
    const unsigned hi = op >> 4;
    const unsigned lo = op & 0x0Fu;
    if (hi == 0x0) return {3, 0};   // BRSET/BRCLR
    if (hi == 0x1) return {3, 5};   // BSET/BCLR
    if (hi == 0x3 || hi == 0x6 || hi == 0x7) {
        // Read-modify-write on memory (DIR, IX1, IX): read two cycles
        // before the end, written in the last; TST reads in its next-to-last
        // and writes nothing.
        if (lo == 0x1 || lo == 0x2 || lo == 0x5 || lo == 0xB || lo == 0xE) return {};
        const unsigned mode = hi == 0x3 ? 0 : hi == 0x6 ? 3 : 4;
        if (lo == 0xD) return {kTstCycles[mode] - 1, 0};
        return {kRmwCycles[mode] - 2, kRmwCycles[mode]};
    }
    if (hi < 0xA || op == 0xAD) return {};   // inherent, relative, BSR
    const unsigned mode = hi - 0xA;           // 0 IMM, 1 DIR, 2 EXT, 3 IX2, 4 IX1, 5 IX
    if (mode == 0) return {};                 // the operand is in the instruction
    if (lo == 0x7 || lo == 0xF) return {0, kStoreCycles[mode]};   // STA, STX
    if (lo == 0xC || lo == 0xD) return {};                       // JMP, JSR
    return {kLoadCycles[mode], 0};            // loads: the operand in the last cycle
}

M68hc05::AccessCycles M68hc05::upcomingAccesses() {
    if (halted_ || waiting_ || stopped_) return {};
    if (!flag(kI) && bus_.pendingInterrupt()) return {};
    return accessCycles(read(r_.pc));
}

int M68hc05::nextOperandWrite() {
    if (halted_ || waiting_ || stopped_) return -1;
    if (!flag(kI) && bus_.pendingInterrupt()) return -1;   // pushes only
    const uint8_t op = read(r_.pc);
    if (!accessCycles(op).write) return -1;
    const unsigned hi = op >> 4;
    auto byte = [&](unsigned k) { return unsigned(read(static_cast<uint16_t>(r_.pc + k))); };
    auto word = [&] { return (byte(1) << 8) | byte(2); };
    // the effective addresses as execute() forms them
    switch (hi) {
    case 0x1: case 0x3: case 0xB: return int(byte(1));                  // BSET/BCLR, RMW, STA/STX direct
    case 0x6: case 0xE: return int(static_cast<uint16_t>(r_.x + byte(1)));   // IX1
    case 0x7: case 0xF: return int(r_.x);                               // IX
    case 0xC: return int(word());                                       // EXT
    case 0xD: return int(static_cast<uint16_t>(word() + r_.x));         // IX2
    default: return -1;
    }
}

unsigned M68hc05::step() {
    if (halted_) return 1;
    if (!flag(kI)) {
        if (const uint16_t vector = bus_.pendingInterrupt()) {
            bus_.acceptInterrupt(vector);
            // TB, "Interrupts": "It takes the CPU nine bus cycles to save a
            // copy of its registers on the stack and to fetch the interrupt
            // vector."
            return takeInterrupt(vector, 9);
        }
    }
    if (waiting_ || stopped_) return 1;
    const uint16_t at = r_.pc;
    if (hook_) hook_(at);
    const uint8_t op = fetch();
    const unsigned cycles = execute(op);
    if (halted_) haltAddress_ = at;
    ++instructions_;
    return cycles;
}

uint8_t M68hc05::add(uint8_t a, uint8_t m, bool carryIn) {
    // ADD/ADC: H "Set if there was a carry from bit 3", C "from bit 7".
    const unsigned c = carryIn ? 1u : 0u;
    const unsigned sum = unsigned(a) + m + c;
    setFlag(kH, ((a & 0x0Fu) + (m & 0x0Fu) + c) > 0x0Fu);
    setFlag(kC, sum > 0xFFu);
    const uint8_t r = static_cast<uint8_t>(sum);
    setNz(r);
    return r;
}

uint8_t M68hc05::subtract(uint8_t a, uint8_t m, bool borrowIn) {
    // SUB/SBC/CMP/CPX: C "Set if the absolute value of the contents of memory
    // (plus the previous carry) is larger than the absolute value of the
    // accumulator"; H is not affected.
    const int diff = int(a) - int(m) - (borrowIn ? 1 : 0);
    setFlag(kC, diff < 0);
    const uint8_t r = static_cast<uint8_t>(diff);
    setNz(r);
    return r;
}

/// The read-modify-write group's operation, by the opcode's low nibble.
uint8_t M68hc05::readModifyWrite(unsigned kind, uint8_t v) {
    uint8_t r = v;
    switch (kind) {
    case 0x0:   // NEG: C "set in all cases except when the contents ... is $00"
        r = static_cast<uint8_t>(0u - v);
        setFlag(kC, v != 0);
        break;
    case 0x3:   // COM: C "Set"
        r = static_cast<uint8_t>(~v);
        setFlag(kC, true);
        break;
    case 0x4:   // LSR: N cleared, C = bit 0
        setFlag(kC, v & 1u);
        r = static_cast<uint8_t>(v >> 1);
        break;
    case 0x6: { // ROR: C into bit 7, bit 0 into C
        const bool c = flag(kC);
        setFlag(kC, v & 1u);
        r = static_cast<uint8_t>((v >> 1) | (c ? 0x80u : 0u));
        break;
    }
    case 0x7:   // ASR: bit 7 held, bit 0 into C
        setFlag(kC, v & 1u);
        r = static_cast<uint8_t>((v >> 1) | (v & 0x80u));
        break;
    case 0x8:   // ASL/LSL: bit 7 into C
        setFlag(kC, v & 0x80u);
        r = static_cast<uint8_t>(v << 1);
        break;
    case 0x9: { // ROL
        const bool c = flag(kC);
        setFlag(kC, v & 0x80u);
        r = static_cast<uint8_t>((v << 1) | (c ? 1u : 0u));
        break;
    }
    case 0xA: r = static_cast<uint8_t>(v - 1); break;   // DEC: N, Z
    case 0xC: r = static_cast<uint8_t>(v + 1); break;   // INC: N, Z
    case 0xD: r = v; break;                             // TST: N, Z
    case 0xF:   // CLR: "N 0, Z 1"
        r = 0;
        break;
    }
    setNz(r);
    return r;
}

unsigned M68hc05::branch(bool taken) {
    const int8_t rel = static_cast<int8_t>(fetch());
    if (taken) r_.pc = static_cast<uint16_t>(r_.pc + rel);
    return 3;   // TB table 15: every REL branch, taken or not, 3 cycles
}

unsigned M68hc05::undefined(uint8_t op) {
    halted_ = true;
    haltOpcode_ = op;
    return 1;
}

unsigned M68hc05::execute(uint8_t op) {
    const unsigned hi = op >> 4;
    const unsigned lo = op & 0x0Fu;

    // --- $00-$0F: brset/brclr n, dir, 5 cycles ---
    if (hi == 0x0) {
        const uint8_t dd = fetch();
        const bool bit = (read(dd) >> (lo >> 1)) & 1u;
        // "The C bit is set to the state of the bit tested."
        setFlag(kC, bit);
        branch((lo & 1u) ? !bit : bit);
        return 5;
    }
    // --- $10-$1F: bset/bclr n, dir, 5 cycles ---
    if (hi == 0x1) {
        const uint8_t dd = fetch();
        const uint8_t mask = static_cast<uint8_t>(1u << (lo >> 1));
        const uint8_t v = read(dd);
        write(dd, (lo & 1u) ? static_cast<uint8_t>(v & ~mask)
                            : static_cast<uint8_t>(v | mask));
        return 5;
    }
    // --- $20-$2F: relative branches ---
    if (hi == 0x2) {
        const bool c = flag(kC), z = flag(kZ);
        switch (lo) {
        case 0x0: return branch(true);                 // BRA
        case 0x1: return branch(false);                // BRN
        case 0x2: return branch(!(c || z));            // BHI
        case 0x3: return branch(c || z);               // BLS
        case 0x4: return branch(!c);                   // BCC/BHS
        case 0x5: return branch(c);                    // BCS/BLO
        case 0x6: return branch(!z);                   // BNE
        case 0x7: return branch(z);                    // BEQ
        case 0x8: return branch(!flag(kH));            // BHCC
        case 0x9: return branch(flag(kH));             // BHCS
        case 0xA: return branch(!flag(kN));            // BPL
        case 0xB: return branch(flag(kN));             // BMI
        case 0xC: return branch(!flag(kI));            // BMC
        case 0xD: return branch(flag(kI));             // BMS
        case 0xE: return branch(!bus_.irqPinHigh());   // BIL
        case 0xF: return branch(bus_.irqPinHigh());    // BIH
        }
    }
    // --- $30-$7F: read-modify-write ---
    if (hi >= 0x3 && hi <= 0x7) {
        // Blank in the opcode map: $x1, $x2 (but $42 MUL), $x5, $xB, $xE.
        if (op == 0x42) {
            // MUL: "X:A <- (X) x (A)", H and C cleared.
            const unsigned p = unsigned(r_.x) * r_.a;
            r_.x = static_cast<uint8_t>(p >> 8);
            r_.a = static_cast<uint8_t>(p);
            setFlag(kH, false);
            setFlag(kC, false);
            return 11;
        }
        if (lo == 0x1 || lo == 0x2 || lo == 0x5 || lo == 0xB || lo == 0xE)
            return undefined(op);
        const unsigned mode = hi - 0x3;   // 0 DIR, 1 A, 2 X, 3 IX1, 4 IX
        const bool test = lo == 0xD;
        const unsigned cycles = test ? kTstCycles[mode] : kRmwCycles[mode];
        if (mode == 1) { r_.a = readModifyWrite(lo, r_.a); return cycles; }
        if (mode == 2) { r_.x = readModifyWrite(lo, r_.x); return cycles; }
        uint16_t ea = 0;
        if (mode == 0) ea = fetch();
        else if (mode == 3) ea = static_cast<uint16_t>(r_.x + fetch());
        else ea = r_.x;
        const uint8_t r = readModifyWrite(lo, read(ea));
        if (!test) write(ea, r);
        return cycles;
    }
    // --- $80-$9F: control ---
    if (hi == 0x8 || hi == 0x9) {
        switch (op) {
        case 0x80: {   // RTI: "registers are recovered ... in reverse order"
            r_.ccr = static_cast<uint8_t>(pull() | kCcrFixed);
            r_.a = pull();
            r_.x = pull();
            const uint8_t pch = pull();
            r_.pc = static_cast<uint16_t>((pch << 8) | pull());
            return 9;
        }
        case 0x81: {   // RTS
            const uint8_t pch = pull();
            r_.pc = static_cast<uint16_t>((pch << 8) | pull());
            return 6;
        }
        case 0x83:     // SWI: "not maskable by the I bit"; 10 cycles
            return takeInterrupt(
                static_cast<uint16_t>(bus_.resetVector() - kSwiBelowReset), 10);
        case 0x8E:     // STOP: I cleared, oscillator stopped
            setFlag(kI, false);
            stopped_ = true;
            return 2;
        case 0x8F:     // WAIT: I cleared, CPU clock stopped
            setFlag(kI, false);
            waiting_ = true;
            return 2;
        case 0x97: r_.x = r_.a; return 2;              // TAX
        case 0x98: setFlag(kC, false); return 2;       // CLC
        case 0x99: setFlag(kC, true); return 2;        // SEC
        case 0x9A: setFlag(kI, false); return 2;       // CLI
        case 0x9B: setFlag(kI, true); return 2;        // SEI
        case 0x9C: r_.sp = 0xFF; return 2;             // RSP: "SP <- $00FF"
        case 0x9D: return 2;                           // NOP
        case 0x9F: r_.a = r_.x; return 2;              // TXA
        default: return undefined(op);
        }
    }
    // --- $A0-$FF: register/memory ---
    const unsigned mode = hi - 0xA;  // 0 IMM, 1 DIR, 2 EXT, 3 IX2, 4 IX1, 5 IX
    if (op == 0xAD) {                 // BSR: 6 cycles
        const int8_t rel = static_cast<int8_t>(fetch());
        push(static_cast<uint8_t>(r_.pc));
        push(static_cast<uint8_t>(r_.pc >> 8));
        r_.pc = static_cast<uint16_t>(r_.pc + rel);
        return 6;
    }
    // Immediate has no STA, JMP, JSR, STX: $A7, $AC, $AF are blank.
    if (mode == 0 && (lo == 0x7 || lo == 0xC || lo == 0xF)) return undefined(op);
    uint16_t ea = 0;
    switch (mode) {
    case 0: ea = r_.pc++; break;
    case 1: ea = fetch(); break;
    case 2: ea = fetch16(); break;
    case 3: ea = static_cast<uint16_t>(fetch16() + r_.x); break;
    case 4: ea = static_cast<uint16_t>(fetch() + r_.x); break;
    case 5: ea = r_.x; break;
    }
    switch (lo) {
    case 0x0: r_.a = subtract(r_.a, read(ea), false); break;          // SUB
    case 0x1: subtract(r_.a, read(ea), false); break;                 // CMP
    case 0x2: r_.a = subtract(r_.a, read(ea), flag(kC)); break;       // SBC
    case 0x3: subtract(r_.x, read(ea), false); break;                 // CPX
    case 0x4: r_.a = static_cast<uint8_t>(r_.a & read(ea)); setNz(r_.a); break;
    case 0x5: setNz(static_cast<uint8_t>(r_.a & read(ea))); break;    // BIT
    case 0x6: r_.a = read(ea); setNz(r_.a); break;                    // LDA
    case 0x7: write(ea, r_.a); setNz(r_.a); return kStoreCycles[mode];
    case 0x8: r_.a = static_cast<uint8_t>(r_.a ^ read(ea)); setNz(r_.a); break;
    case 0x9: r_.a = add(r_.a, read(ea), flag(kC)); break;            // ADC
    case 0xA: r_.a = static_cast<uint8_t>(r_.a | read(ea)); setNz(r_.a); break;
    case 0xB: r_.a = add(r_.a, read(ea), false); break;               // ADD
    case 0xC: r_.pc = ea; return kJmpCycles[mode];                    // JMP
    case 0xD:                                                         // JSR
        push(static_cast<uint8_t>(r_.pc));
        push(static_cast<uint8_t>(r_.pc >> 8));
        r_.pc = ea;
        return kJsrCycles[mode];
    case 0xE: r_.x = read(ea); setNz(r_.x); break;                    // LDX
    case 0xF: write(ea, r_.x); setNz(r_.x); return kStoreCycles[mode];
    }
    return kLoadCycles[mode];
}

// --- disassembly ---

M68hc05::Disassembly M68hc05::disassemble(
    uint16_t at, const std::function<uint8_t(uint16_t)>& rd) {
    char buf[64];
    const uint8_t op = rd(at);
    const unsigned hi = op >> 4, lo = op & 0x0Fu;
    auto b1 = [&] { return unsigned(rd(uint16_t(at + 1))); };
    auto b2 = [&] { return unsigned(rd(uint16_t(at + 2))); };
    auto rel = [&](unsigned len, unsigned off) {
        return unsigned(uint16_t(at + len + int8_t(off)));
    };
    auto undefinedText = [&]() -> Disassembly {
        std::snprintf(buf, sizeof buf, "FCB $%02X", op);
        return {buf, 1};
    };
    if (hi == 0x0) {
        std::snprintf(buf, sizeof buf, "%s %u,$%02X,$%04X",
                      (lo & 1) ? "BRCLR" : "BRSET", lo >> 1, b1(), rel(3, b2()));
        return {buf, 3};
    }
    if (hi == 0x1) {
        std::snprintf(buf, sizeof buf, "%s %u,$%02X", (lo & 1) ? "BCLR" : "BSET",
                      lo >> 1, b1());
        return {buf, 2};
    }
    if (hi == 0x2) {
        static const char* const kB[16] = {"BRA", "BRN", "BHI", "BLS", "BCC", "BCS",
            "BNE", "BEQ", "BHCC", "BHCS", "BPL", "BMI", "BMC", "BMS", "BIL", "BIH"};
        std::snprintf(buf, sizeof buf, "%s $%04X", kB[lo], rel(2, b1()));
        return {buf, 2};
    }
    if (hi >= 0x3 && hi <= 0x7) {
        if (op == 0x42) return {"MUL", 1};
        static const char* const kR[16] = {"NEG", nullptr, nullptr, "COM", "LSR",
            nullptr, "ROR", "ASR", "LSL", "ROL", "DEC", nullptr, "INC", "TST",
            nullptr, "CLR"};
        if (!kR[lo]) return undefinedText();
        switch (hi) {
        case 0x3: std::snprintf(buf, sizeof buf, "%s $%02X", kR[lo], b1()); return {buf, 2};
        case 0x4: std::snprintf(buf, sizeof buf, "%sA", kR[lo]); return {buf, 1};
        case 0x5: std::snprintf(buf, sizeof buf, "%sX", kR[lo]); return {buf, 1};
        case 0x6: std::snprintf(buf, sizeof buf, "%s $%02X,X", kR[lo], b1()); return {buf, 2};
        default: std::snprintf(buf, sizeof buf, "%s ,X", kR[lo]); return {buf, 1};
        }
    }
    if (hi == 0x8 || hi == 0x9) {
        const char* m = nullptr;
        switch (op) {
        case 0x80: m = "RTI"; break;  case 0x81: m = "RTS"; break;
        case 0x83: m = "SWI"; break;  case 0x8E: m = "STOP"; break;
        case 0x8F: m = "WAIT"; break; case 0x97: m = "TAX"; break;
        case 0x98: m = "CLC"; break;  case 0x99: m = "SEC"; break;
        case 0x9A: m = "CLI"; break;  case 0x9B: m = "SEI"; break;
        case 0x9C: m = "RSP"; break;  case 0x9D: m = "NOP"; break;
        case 0x9F: m = "TXA"; break;
        }
        if (!m) return undefinedText();
        return {m, 1};
    }
    if (op == 0xAD) {
        std::snprintf(buf, sizeof buf, "BSR $%04X", rel(2, b1()));
        return {buf, 2};
    }
    static const char* const kM[16] = {"SUB", "CMP", "SBC", "CPX", "AND", "BIT",
        "LDA", "STA", "EOR", "ADC", "ORA", "ADD", "JMP", "JSR", "LDX", "STX"};
    const unsigned mode = hi - 0xA;
    if (mode == 0 && (lo == 0x7 || lo == 0xC || lo == 0xF)) return undefinedText();
    switch (mode) {
    case 0: std::snprintf(buf, sizeof buf, "%s #$%02X", kM[lo], b1()); return {buf, 2};
    case 1: std::snprintf(buf, sizeof buf, "%s $%02X", kM[lo], b1()); return {buf, 2};
    case 2: std::snprintf(buf, sizeof buf, "%s $%04X", kM[lo], (b1() << 8) | b2()); return {buf, 3};
    case 3: std::snprintf(buf, sizeof buf, "%s $%04X,X", kM[lo], (b1() << 8) | b2()); return {buf, 3};
    case 4: std::snprintf(buf, sizeof buf, "%s $%02X,X", kM[lo], b1()); return {buf, 2};
    default: std::snprintf(buf, sizeof buf, "%s ,X", kM[lo]); return {buf, 1};
    }
}

}  // namespace happymac
