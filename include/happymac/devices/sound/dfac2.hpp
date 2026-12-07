// dfac2.hpp - the dfac ii, the color classic's sound codec on iic
// references: Macintosh Color Classic Developer Note "Sound Circuits"; Color Classic schematic sheets 10-11

#pragma once

#include <cstdint>

#include "happymac/devices/system/iic_register_slave.hpp"
#include "happymac/core/signal.hpp"

namespace happymac {

// where a codec board sends its cd audio now
struct CodecCdPath {
    bool speaker = false;
    bool input = false;
};

// the dfac ii: an iic slave, register then value
// registers undocumented; fields derived from the rom
class Dfac2 : public IicRegisterSlave {
public:
    // 7-bit address; 0 answers any (instrument)
    Dfac2(Signal& data, Signal& clock, uint8_t address)
        : IicRegisterSlave(data, clock, address) {}

    // $0D bits 0-1 mode, 2 playthrough, 3 aux to output
    // $0E bits 0-2 the input: 2 mic, 3 jack, 4 aux, 7 none
    static constexpr uint8_t kModeRegister = 0x0D;
    static constexpr uint8_t kSourceRegister = 0x0E;
    static constexpr uint8_t kPlaythroughBit = 0x04;
    static constexpr uint8_t kAuxToOutputBit = 0x08;
    static constexpr uint8_t kSourceMask = 0x07;
    // the rom's select table: source none 7, jack 3, aux 4, internal mic 2
    static constexpr uint8_t kSourceInternalMicrophone = 2;
    static constexpr uint8_t kSourceJack = 3;
    static constexpr uint8_t kSourceAuxiliary = 4;
    static constexpr uint8_t kSourceNone = 7;

    bool playthrough() const { return registers()[kModeRegister] & kPlaythroughBit; }
    bool auxiliaryToOutput() const { return registers()[kModeRegister] & kAuxToOutputBit; }
    uint8_t source() const { return registers()[kSourceRegister] & kSourceMask; }
    // the internal microphone or the jack is the input
    bool microphoneSelected() const {
        const uint8_t s = source();
        return s == kSourceInternalMicrophone || s == kSourceJack;
    }
};

}  // namespace happymac
