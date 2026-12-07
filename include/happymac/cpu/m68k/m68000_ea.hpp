// m68000_ea.hpp - operand sizes and effective address modes
// references: M68000 Family Programmer's Reference Manual table 2-4

#pragma once

#include <cstdint>

namespace happymac {

/// Operand size. The value is the width in bytes.
enum class Size : uint8_t { Byte = 1, Word = 2, Long = 4 };

// the 68000's effective addressing modes (PRM table 2-4)
enum class EaMode : uint8_t {
    DataRegister,      ///< Dn          mode 000
    AddressRegister,   ///< An          mode 001
    Indirect,          ///< (An)        mode 010
    PostIncrement,     ///< (An)+       mode 011
    PreDecrement,      ///< -(An)       mode 100
    Displacement,      ///< (d16,An)    mode 101
    Indexed,           ///< (d8,An,Xn)  mode 110
    AbsoluteShort,     ///< (xxx).W     mode 111 reg 000
    AbsoluteLong,      ///< (xxx).L     mode 111 reg 001
    PcDisplacement,    ///< (d16,PC)    mode 111 reg 010
    PcIndexed,         ///< (d8,PC,Xn)  mode 111 reg 011
    Immediate,         ///< #<data>     mode 111 reg 100
    Invalid,
};

// decode mode and register fields (PRM table 2-4)
// absolute long is reg 001; our scan misprints it
constexpr EaMode decodeEaMode(unsigned mode, unsigned reg) {
    switch (mode) {
        case 0: return EaMode::DataRegister;
        case 1: return EaMode::AddressRegister;
        case 2: return EaMode::Indirect;
        case 3: return EaMode::PostIncrement;
        case 4: return EaMode::PreDecrement;
        case 5: return EaMode::Displacement;
        case 6: return EaMode::Indexed;
        case 7:
            switch (reg) {
                case 0: return EaMode::AbsoluteShort;
                case 1: return EaMode::AbsoluteLong;
                case 2: return EaMode::PcDisplacement;
                case 3: return EaMode::PcIndexed;
                case 4: return EaMode::Immediate;
                default: return EaMode::Invalid;
            }
        default: return EaMode::Invalid;
    }
}

// a mode that names memory
constexpr bool isMemoryMode(EaMode m) {
    return m != EaMode::DataRegister && m != EaMode::AddressRegister &&
           m != EaMode::Immediate && m != EaMode::Invalid;
}

}  // namespace happymac
