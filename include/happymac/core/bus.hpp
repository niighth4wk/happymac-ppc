// bus.hpp - bus cycles and how they terminate
// references: Guide to the Macintosh Family Hardware ch. 3

#pragma once

#include "happymac/core/types.hpp"

namespace happymac {

// how a bus cycle ended; devices terminate, not return
enum class Termination {
    // not yet terminated: time advances, the cycle returns
    Pending,

    // /DTACK: normal completion
    Dtack,

    // /VPA: a 6800-style cycle; on an acknowledge, autovector
    Vpa,

    // /BERR: bus error
    Berr,

    // transfer error (Power Macintosh 6100/7100/8100 DN ch. 2)
    TransferError,
};

enum class AccessKind {
    Read,
    Write,
    // interrupt acknowledge: A3-A1 carry the level
    InterruptAck,
};

// one bus cycle in flight
struct BusCycle {
    Address address = 0;
    unsigned size = 1;  // bytes
    AccessKind kind = AccessKind::Read;
    BusData data = 0;  // in for a write, out for a read
    Termination termination = Termination::Pending;

    // no device drove the data lines; not zero
    bool undriven = true;

    // the 68030's /CBREQ: a cache line fill asked for (MC68030UM 6.1.3.2)
    bool burstRequest = false;

    void completeRead(BusData value, Termination how = Termination::Dtack) {
        data = value;
        undriven = false;
        termination = how;
    }

    void completeWrite(Termination how = Termination::Dtack) {
        termination = how;
    }

    bool finished() const { return termination != Termination::Pending; }
};

}  // namespace happymac
