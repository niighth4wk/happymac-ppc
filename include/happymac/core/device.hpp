// device.hpp - a hardware device on a bus
// references: Guide to the Macintosh Family Hardware ch. 3, 6

#pragma once

#include <string>

#include "happymac/core/bus.hpp"
#include "happymac/core/types.hpp"

namespace happymac {

// one chip implementation; the machine supplies the wiring
class Device {
public:
    virtual ~Device() = default;

    virtual const std::string& name() const = 0;

    // deviceAddress holds only the lines it receives; may stall
    virtual void access(BusCycle& cycle, Address deviceAddress) = 0;

    // the reset line changed; may itself drive signals
    virtual void reset(bool asserted) { (void)asserted; }

    // an i/o chip with its own timing; the faster processor asks
    virtual bool isIo() const { return false; }

    // whether an instrument's read here finds memory; false where an access would stop the machine
    virtual bool holdsMemory(Address deviceAddress, unsigned size) const {
        (void)deviceAddress;
        (void)size;
        return true;
    }

    // decoded on interrupt acknowledge cycles only (cpu space)
    virtual bool acknowledgeOnly() const { return false; }

    // plain ram or rom, which the decoder may answer itself (memory.hpp)
    enum class Storage : uint8_t { None, ReadWrite, ReadOnly };
    Storage storage() const { return storage_; }

protected:
    Storage storage_ = Storage::None;
};

}  // namespace happymac
