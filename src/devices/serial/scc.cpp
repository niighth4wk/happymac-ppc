// scc.cpp - the zilog z8530 serial communications controller
// references: Zilog SCC/ESCC User's Manual 1992; Inside Macintosh Vol III; Am79C950 (Curio) 3.6.7

#include "happymac/devices/serial/scc.hpp"

#include <cmath>
#include <string>

namespace happymac {

namespace {
constexpr unsigned kFlagBits = 8;
// curio's localtalk framing (Am79C950 3.6.7.2)
constexpr unsigned kLocalTalkSyncBits = 3;
constexpr unsigned kLocalTalkAbortBits = 13;
}  // namespace

Scc::Scc(std::string name, unsigned registerSelectShift)
    : name_(std::move(name)), registerShift_(registerSelectShift) {}

void Scc::attachClock(Scheduler& scheduler, const MasterClock& clock, double pclkHz,
                      double rtxcAHz, double rtxcBHz) {
    scheduler_ = &scheduler;
    clock_ = &clock;
    pclkHz_ = pclkHz;
    rtxcHz_[kChannelA] = rtxcAHz;
    rtxcHz_[kChannelB] = rtxcBHz;
}

void Scc::attachDataCarrierDetect(Channel channel, Signal& line) {
    Port& p = port_[channel];
    p.dcdLine = &line;
    p.dcd = line.level();
    p.reportedExternal = static_cast<uint8_t>(liveStatus(channel) & p.wr[15] & 0xF8u);
    line.observe([this, channel](bool level) { onDcd(channel, level); });
}

void Scc::attachInterrupt(Signal& line) {
    interrupt_ = &line;
    interruptDriver_ = line.addDriver();
    updateInterrupt();
}

void Scc::attachWaitRequest(Channel channel, Signal& line) {
    Port& p = port_[channel];
    p.waitRequestLine = &line;
    p.waitRequestDriver = line.addDriver();
    updateWaitRequest(channel);
}

void Scc::attachTransmitRequest(Channel channel, Signal& line) {
    Port& p = port_[channel];
    p.transmitRequestLine = &line;
    p.transmitRequestDriver = line.addDriver();
    updateWaitRequest(channel);
}

// request mode: driven, low while a transfer is wanted (WR1 D6, 2.5.2.2);
// wait mode: open-drain, low only inside a cpu access to the data
// register (2.5.1), which no other pin can see during the access
void Scc::updateWaitRequest(Channel c) {
    Port& p = port_[c];
    // REQ#: the level, low with room in the buffer
    if (p.transmitRequestLine) p.transmitRequestLine->drive(p.transmitRequestDriver, p.txBufferFull);
    if (!p.waitRequestLine) return;
    const bool requestFunction = (p.wr[1] & kWr1RequestFunction) != 0;
    p.waitRequestLine->driveTristate(p.waitRequestDriver, !dmaRequest(c),
                                     requestFunction);
}

void Scc::reset(bool asserted) {
    if (asserted) hardwareReset();
}

void Scc::resetPort(Port& p) {
    for (uint8_t& r : p.wr) r = 0;
    p.pointer = 0;
    p.externalStatusPending = false;
    p.externalStatusLatched = false;
    // reset sets the external/status enables
    p.wr[15] = kWr15DcdEnable | kWr15SyncHuntEnable | kWr15CtsEnable |
               kWr15BreakAbortEnable;
    // reset: TBE set, underrun latch set, transmitter off
    p.txBufferFull = false;
    p.txInterruptPending = false;
    p.txUnderrunLatch = true;
    p.sendingCrc = false;
    p.shifting = false;
    p.slot = Slot::Idle;
    p.inFrame = false;
    p.closingFlag = false;
    p.localTalkFrame = false;
    p.onesRun = 0;
    ++p.txGeneration;
    // reset empties the fifo and enters hunt
    p.rxCount = 0;
    p.rr1Latched = 0;
    p.hunting = true;
    p.rxFirstArmed = true;
    p.enr = 0;
    p.wr7Prime = 0;
}

void Scc::hardwareReset() {
    for (unsigned c = 0; c < 2; ++c) {
        resetPort(port_[c]);
        port_[c].latchedRr0 = liveStatus(Channel(c));
        port_[c].reportedExternal =
            static_cast<uint8_t>(liveStatus(Channel(c)) & port_[c].wr[15] & 0xF8u);
    }
    wr9_ = 0;
    ++resetCount_;
    updateInterrupt();
}

void Scc::channelReset(Channel c) {
    resetPort(port_[c]);
    port_[c].latchedRr0 = liveStatus(c);
    port_[c].reportedExternal = static_cast<uint8_t>(liveStatus(c) & port_[c].wr[15] & 0xF8u);
    updateInterrupt();
}

// --- bus access ---

void Scc::access(BusCycle& cycle, Address deviceAddress) {
    if (cycle.kind == AccessKind::InterruptAck) return;

    // bCtl 0, aCtl 2, bData 4, aData 6 (IM III)
    const unsigned select = (deviceAddress >> registerShift_) & 0x7u;
    const Channel channel = (select & 1u) ? kChannelA : kChannelB;
    const bool dataPort = (select & 2u) != 0;
    if (extendedAddress_ && (select & 4u)) {
        enhancedAccess(cycle, channel, dataPort);
        return;
    }

    if (cycle.kind == AccessKind::Read) {
        // an odd byte read resets the chip (IM III); not behind the iifx iop
        if (registerShift_ > 0 && (deviceAddress & 1u)) {
            hardwareReset();
            cycle.completeRead(0);
            return;
        }
        if (dataPort) {
            const uint8_t v = readData(channel);
            if (hook_) hook_(channel, false, 16, v);
            cycle.completeRead(static_cast<BusData>(v));
            return;
        }
        const unsigned reg = port_[channel].pointer;
        const uint8_t v = readControl(channel);
        if (hook_) hook_(channel, false, reg, v);
        cycle.completeRead(static_cast<BusData>(v));
        return;
    }

    if (dataPort) {
        if (hook_) hook_(channel, true, 16, static_cast<uint8_t>(cycle.data));
        writeData(channel, static_cast<uint8_t>(cycle.data));
        cycle.completeWrite();
        return;
    }
    if (hook_) hook_(channel, true, port_[channel].pointer, static_cast<uint8_t>(cycle.data));
    writeControl(channel, static_cast<uint8_t>(cycle.data));
    cycle.completeWrite();
}

// E/N# high: wr0's pointer picks ENRA/ENRB (2) or VERSION (3); 0, 1 and 4-15
// "are NOT permitted and will be read as zeros" (Am79C950 3.3.6, 3.6.7)
void Scc::enhancedAccess(BusCycle& cycle, Channel c, bool dataPort) {
    Port& p = port_[c];
    const bool write = cycle.kind != AccessKind::Read;
    if (dataPort) {
        // the book gives E/N# only with D/C# low
        notBuilt(name_ + "'s enhanced address space with D/C# high");
        if (write) cycle.completeWrite();
        else cycle.completeRead(0);
        return;
    }
    const unsigned reg = p.pointer;
    p.pointer = 0;  // the pointer returns to wr0 after the access (3.6.4)
    uint8_t value = write ? static_cast<uint8_t>(cycle.data) : 0;
    if (hook_) hook_(c, write, 32 + reg, value);
    if (reg == 2) {
        if (write) {
            p.enr = value & kEnrImplemented;
            if (p.enr & kEnrExtendedFifo) notBuilt(name_ + "'s extended 8-byte FIFOs (EFEN)");
        } else {
            value = p.enr;
        }
    } else if (reg == 3) {
        // VERSION: 11 then a revision id the book does not give; writes are ignored
        if (!write) notBuilt(name_ + "'s VERSION register (its revision id)");
    } else if (write) {
        notBuilt(name_ + "'s enhanced address space, a write with the pointer at " + std::to_string(reg));
    }
    if (write) cycle.completeWrite();
    else cycle.completeRead(static_cast<BusData>(value));
}

// --- registers ---

void Scc::writeControl(Channel c, uint8_t value) {
    Port& p = port_[c];
    const unsigned target = p.pointer;
    // the pointer returns to 0 after each access
    p.pointer = 0;

    if (target == 0) { applyCommand(c, value); return; }

    if (target == 9) {
        // one WR9 shared by both channels
        wr9_ = value;
        switch (value & kWr9ResetMask) {
            case kWr9ResetChannelB: channelReset(kChannelB); return;
            case kWr9ResetChannelA: channelReset(kChannelA); return;
            case kWr9ForceHardwareReset: hardwareReset(); return;
            default: break;
        }
        updateInterrupt();
        return;
    }

    // the escc: with wr15 d0 set a write to wr7 reaches wr7' (Am79C950 3.6.4.2)
    if (target == 7 && extendedAddress_ && (p.wr[15] & kWr15Wr7PrimeEnable)) {
        p.wr7Prime = value;
        return;
    }

    const uint8_t before = p.wr[target];
    p.wr[target] = value;

    switch (target) {
    case 3: {
        // enter hunt is a command; enabling the receiver hunts
        const bool enabling = !(before & kWr3RxEnable) && (value & kWr3RxEnable);
        if ((value & kWr3EnterHunt) || enabling || !(value & kWr3RxEnable))
            p.hunting = true;
        if (enabling) p.rxFirstArmed = true;
        externalStatusChanged(c);
        break;
    }
    case 5: {
        const bool was = (before & kWr5TxEnable) != 0;
        const bool now = (value & kWr5TxEnable) != 0;
        if (!was && now) {
            // idle boundaries run from the enable
            if (scheduler_) p.idleAnchor = scheduler_->now();
            if (asynchronous(c)) startAsync(c);
            else if (sdlc(c)) startSdlc(c);
        } else if (was && !now) {
            // disabling sets the underrun latch once sent
            setTxUnderrunLatch(c);
        }
        break;
    }
    case 15:
        // an enabled source latches only on its next change
        p.reportedExternal = static_cast<uint8_t>(liveStatus(c) & value & 0xF8u);
        break;
    default:
        break;
    }
    updateInterrupt();
}

void Scc::applyCommand(Channel c, uint8_t value) {
    Port& p = port_[c];
    // pointer, command, crc reset
    p.pointer = value & 0x07u;
    const uint8_t command = static_cast<uint8_t>((value >> 3) & 0x07u);

    switch (command) {
        case kCmdPointHigh:
            // point high adds eight
            p.pointer += 8;
            break;
        case kCmdResetExternalStatus:
            // reset ext/status unlatches RR0
            p.externalStatusLatched = false;
            p.externalStatusPending = false;
            p.reportedExternal = static_cast<uint8_t>(liveStatus(c) & p.wr[15] & 0xF8u);
            break;
        case kCmdSendAbort:
            sendAbort(c);
            break;
        case kCmdEnableIntOnNextRx:
            // re-arm interrupt on first character
            p.rxFirstArmed = true;
            break;
        case kCmdResetTxIntPending:
            // reset tx int clears TxIP
            p.txInterruptPending = false;
            break;
        case kCmdErrorReset:
            // error reset clears RR1's latched errors
            p.rr1Latched = 0;
            break;
        case kCmdResetHighestIus:
        case kCmdNull:
        default:
            break;
    }

    switch ((value >> 6) & 0x03u) {
        case kCrcResetTxGenerator:
            // WR10 D7 presets the crc
            p.txCrc = (p.wr[10] & kWr10CrcPresetOnes) ? 0xFFFFu : 0x0000u;
            break;
        case kCrcResetTxUnderrunLatch:
            // only this command resets the underrun latch
            p.txUnderrunLatch = false;
            externalStatusChanged(c);
            break;
        default:
            break;
    }
    p.wr[0] = value;
    updateInterrupt();
}

uint8_t Scc::writeRegister(Channel c, unsigned n) const {
    return port_[c].wr[n & 0xFu];
}

// RR0 live, before latching
uint8_t Scc::liveStatus(Channel c) const {
    const Port& p = port_[c];
    uint8_t v = 0;
    if (p.rxCount != 0) v |= kRr0RxAvailable;
    // tx empty: no buffer and no crc going out
    if (!p.txBufferFull && !p.sendingCrc) v |= kRr0TxEmpty;
    if (p.dcd) v |= kRr0Dcd;
    // sync/hunt: hunt state in sync modes
    if (!asynchronous(c) && p.hunting) v |= kRr0SyncHunt;
    // underrun latch, normally 1 in async
    if (p.txUnderrunLatch) v |= kRr0TxUnderrun;
    return v;
}

uint8_t Scc::readStatus(Channel c) const {
    const Port& p = port_[c];
    uint8_t v = liveStatus(c);
    // enabled bits read their latched values
    if (p.externalStatusLatched) {
        const uint8_t enabled = static_cast<uint8_t>(p.wr[15] & 0xF8u);
        v = static_cast<uint8_t>((v & ~enabled) | (p.latchedRr0 & enabled));
    }
    return v;
}

uint8_t Scc::readControl(Channel c) {
    Port& p = port_[c];
    const unsigned target = p.pointer;
    p.pointer = 0;
    switch (target) {
        case 0: return readStatus(c);
        case 1: {
            // RR1: special conditions and all sent
            uint8_t v = p.rr1Latched;
            if (p.rxCount != 0) v |= p.rxStatus[0];
            if (!asynchronous(c) || (!p.shifting && !p.txBufferFull)) v |= kRr1AllSent;
            return v;
        }
        case 2:
            // RR2: channel b adds status (mac reads it there)
            if (c == kChannelA) return port_[kChannelA].wr[2];
            return modifiedVector();
        case 3: {
            // RR3: pending bits, channel a only
            if (c != kChannelA) return 0;
            auto bits = [this](const Port& q) {
                unsigned v = 0;
                if (rxInterruptPending(q) || specialConditionPending(q)) v |= 4u;
                if (q.txInterruptPending && (q.wr[1] & kWr1TxInterruptEnable)) v |= 2u;
                if (q.externalStatusPending) v |= 1u;
                return v;
            };
            return static_cast<uint8_t>((bits(port_[kChannelA]) << 3) | bits(port_[kChannelB]));
        }
        case 8: return readData(c);
        case 12: return p.wr[12];
        case 13: return p.wr[13];
        case 15: return p.wr[15];
        default: return 0;
    }
}

// --- external/status sources ---

void Scc::onDcd(Channel c, bool level) {
    Port& p = port_[c];
    if (level == p.dcd) return;
    p.dcd = level;
    externalStatusChanged(c);
}

// an enabled change latches and interrupts
void Scc::externalStatusChanged(Channel c) {
    Port& p = port_[c];
    const uint8_t enabled = static_cast<uint8_t>(p.wr[15] & 0xF8u);
    const uint8_t now = static_cast<uint8_t>(liveStatus(c) & enabled);
    const uint8_t changed = static_cast<uint8_t>(now ^ p.reportedExternal);
    p.reportedExternal = now;
    if (!changed) return;
    const bool onlyUnderrunFell =
        changed == kRr0TxUnderrun && !(now & kRr0TxUnderrun);
    if (onlyUnderrunFell) return;
    if (p.externalStatusLatched) {
        // lost to the latch; counted only
        ++p.missedExternalStatus;
        return;
    }
    p.latchedRr0 = liveStatus(c);
    p.externalStatusLatched = true;
    p.externalStatusPending = true;
    updateInterrupt();
}

void Scc::setTxUnderrunLatch(Channel c) {
    Port& p = port_[c];
    if (p.txUnderrunLatch) return;
    p.txUnderrunLatch = true;
    externalStatusChanged(c);
}

// --- transmitter ---

bool Scc::dmaRequest(Channel c) const {
    const Port& p = port_[c];
    const uint8_t wr1 = p.wr[1];
    if (!(wr1 & kWr1WaitRequestEnable) || !(wr1 & kWr1RequestFunction)) return false;
    if (wr1 & kWr1RequestOnReceive) return p.rxCount != 0;
    return !p.txBufferFull;
}

bool Scc::asynchronous(Channel c) const {
    // WR4 stop bits 00 means sync modes
    return (port_[c].wr[4] & kWr4StopMask) != 0;
}

bool Scc::sdlc(Channel c) const {
    return !asynchronous(c) && (port_[c].wr[4] & kWr4SyncModeMask) == kWr4Sdlc;
}

// bit time from the WR11 clock; zero when none
Tick Scc::bitTicks(Channel c) const {
    if (!scheduler_ || !clock_ || clock_->masterRate() == 0) return 0;
    const Port& p = port_[c];
    double hz = 0.0;
    switch ((p.wr[11] >> 3) & 0x03u) {
        case 0: hz = rtxcHz_[c]; break;
        case 2: {
            if (!(p.wr[14] & kWr14BrgEnable)) return 0;
            const double source = (p.wr[14] & kWr14BrgSourcePclk) ? pclkHz_ : rtxcHz_[c];
            const unsigned tc = unsigned(p.wr[12]) | (unsigned(p.wr[13]) << 8);
            hz = source / (2.0 * double(tc + 2u));
            break;
        }
        default: return 0;
    }
    if (hz <= 0.0) return 0;
    static constexpr unsigned kClockMode[4] = {1, 16, 32, 64};
    const unsigned mode = asynchronous(c) ? kClockMode[p.wr[4] >> 6] : 1u;
    const double ticks = double(clock_->masterRate()) * double(mode) / hz;
    return ticks < 1.0 ? Tick(1) : Tick(std::llround(ticks));
}

// WR5 bits 6-5: character length
unsigned Scc::txCharacterBits(Channel c) const {
    static constexpr unsigned kBits[4] = {5, 7, 6, 8};
    return kBits[(port_[c].wr[5] >> 5) & 0x03u];
}

// WR3 bits 7-6: the same for receive
unsigned Scc::rxCharacterBits(Channel c) const {
    static constexpr unsigned kBits[4] = {5, 7, 6, 8};
    return kBits[(port_[c].wr[3] >> 6) & 0x03u];
}

void Scc::writeData(Channel c, uint8_t value) {
    Port& p = port_[c];
    p.txBuffer = value;
    p.txBufferFull = true;
    p.txInterruptPending = false;  // writing data resets TxIP
    if (asynchronous(c)) startAsync(c);
    else if (sdlc(c)) startSdlc(c);
    // sync framings unmodelled: the character waits
    updateInterrupt();
}

// async: start, data, parity, stop bits
void Scc::startAsync(Channel c) {
    Port& p = port_[c];
    if (p.shifting || !p.txBufferFull || !(p.wr[5] & kWr5TxEnable)) return;
    const Tick bit = bitTicks(c);
    if (bit == 0) return;
    p.shiftCharacter = p.txBuffer;
    p.txBufferFull = false;
    // TxIP whenever the buffer empties
    if (p.wr[1] & kWr1TxInterruptEnable) p.txInterruptPending = true;
    p.shifting = true;
    p.slot = Slot::Data;
    static constexpr unsigned kStopHalves[4] = {0, 2, 3, 4};
    const unsigned halves = 2u * (1u + txCharacterBits(c) +
                                  ((p.wr[4] & kWr4ParityEnable) ? 1u : 0u)) +
                            kStopHalves[(p.wr[4] >> 2) & 0x03u];
    const uint64_t gen = ++p.txGeneration;
    scheduler_->scheduleAfter(bit * halves / 2u, [this, c, gen] { slotEnded(c, gen); },
                              "SCC transmit");
}

// sdlc: data at the next character boundary
void Scc::startSdlc(Channel c) {
    Port& p = port_[c];
    if (p.shifting || !p.txBufferFull || !(p.wr[5] & kWr5TxEnable)) return;
    const Tick bit = bitTicks(c);
    if (bit == 0) return;
    const Tick character = bit * 8u;
    const Tick now = scheduler_->now();
    const Tick elapsed = now > p.idleAnchor ? now - p.idleAnchor : 0;
    const Tick boundary = p.idleAnchor + ((elapsed + character - 1) / character) * character;
    // the idle flag finishes at the boundary
    p.shifting = true;
    p.slot = Slot::Flag;
    p.inFrame = false;
    p.closingFlag = false;
    const uint64_t gen = ++p.txGeneration;
    scheduler_->schedule(boundary, [this, c, gen] { slotEnded(c, gen); }, "SCC transmit");
}

// zero insertion after five 1s
unsigned Scc::stuffedBits(Port& p, uint32_t bits, unsigned count) {
    unsigned n = 0;
    for (unsigned i = 0; i < count; ++i) {
        ++n;
        if ((bits >> i) & 1u) {
            if (++p.onesRun == 5) { ++n; p.onesRun = 0; }
        } else {
            p.onesRun = 0;
        }
    }
    return n;
}

void Scc::slotEnded(Channel c, uint64_t generation) {
    Port& p = port_[c];
    if (generation != p.txGeneration) return;
    p.shifting = false;
    const Slot finished = p.slot;
    if (asynchronous(c)) {
        ++p.charactersSent;
        // local loopback feeds the receiver and keeps TxD (2.6.1)
        if (p.wr[14] & kWr14LocalLoopback) receive(c, p.shiftCharacter);
        if (characterSent_) {
            const unsigned width = txCharacterBits(c);
            characterSent_(c, static_cast<uint8_t>(p.shiftCharacter & ((1u << width) - 1u)));
        }
        p.slot = Slot::Idle;
        startAsync(c);
        updateInterrupt();
        return;
    }
    if (finished == Slot::Data) ++p.charactersSent;
    beginSdlcSlot(c, scheduler_->now());
    updateInterrupt();
}

// sdlc next slot: data, underrun action, or idle
void Scc::beginSdlcSlot(Channel c, Tick at) {
    Port& p = port_[c];
    const Tick bit = bitTicks(c);
    const bool localTalk = (p.enr & kEnrLocalTalk) != 0;
    const bool enabled = (p.wr[5] & kWr5TxEnable) != 0;
    // curio's localtalk: a frame begun runs to its abort after the enable drops
    const bool closingDisabled = localTalk && p.localTalkFrame && !enabled;
    if ((!enabled && !closingDisabled) || bit == 0) {
        p.slot = Slot::Idle;
        p.inFrame = false;
        p.sendingCrc = false;
        p.localTalkFrame = false;
        p.idleAnchor = at;
        return;
    }
    unsigned bits = 0;
    const Slot finished = p.slot;
    const bool closingFlag = p.closingFlag;
    p.closingFlag = false;
    if (localTalk && closingFlag && finished == Slot::Flag) {
        // curio's localtalk: the closing flag is followed by an abort
        p.slot = Slot::Closing;
        p.inFrame = false;
        bits = kLocalTalkAbortBits;
    } else if (localTalk && enabled && p.txBufferFull && !p.inFrame && finished != Slot::Opening) {
        // curio's localtalk: a sync pulse and two flags open the frame
        p.slot = Slot::Opening;
        p.localTalkFrame = true;
        p.onesRun = 0;
        bits = kLocalTalkSyncBits + 2u * kFlagBits;
    } else if (p.txBufferFull) {
        const uint8_t data = p.txBuffer;
        p.txBufferFull = false;
        if (p.wr[1] & kWr1TxInterruptEnable) p.txInterruptPending = true;
        if (!p.inFrame) p.onesRun = 0;
        const unsigned width = txCharacterBits(c);
        if (p.wr[5] & kWr5TxCrcEnable) {
            // crc-ccitt, lsb first
            for (unsigned i = 0; i < width; ++i) {
                const unsigned b = (data >> i) & 1u;
                p.txCrc = static_cast<uint16_t>((p.txCrc >> 1) ^
                                                (((p.txCrc ^ b) & 1u) ? 0x8408u : 0u));
            }
        }
        bits = stuffedBits(p, data, width);
        p.shiftCharacter = data;
        p.slot = Slot::Data;
        p.inFrame = true;
    } else if (p.inFrame && finished == Slot::Data) {
        // underrun: crc and flag, abort, or flags (table 4-9)
        if (!p.txUnderrunLatch || closingDisabled) {
            if (p.wr[10] & kWr10AbortOnUnderrun) {
                p.slot = Slot::Abort;
                bits = 8;
            } else {
                // crc goes out complemented
                p.slot = Slot::Crc;
                p.sendingCrc = true;
                bits = stuffedBits(p, static_cast<uint16_t>(~p.txCrc), 16);
            }
            // the latch sets as crc or abort loads
            setTxUnderrunLatch(c);
        } else {
            p.slot = Slot::Flag;
            p.inFrame = false;
            p.onesRun = 0;
            bits = kFlagBits;
        }
    } else if (finished == Slot::Crc || finished == Slot::Abort) {
        // closing flag sets TxIP and TBE
        p.sendingCrc = false;
        if (p.wr[1] & kWr1TxInterruptEnable) p.txInterruptPending = true;
        if (finished == Slot::Crc) ++p.framesSent;
        p.slot = Slot::Flag;
        p.closingFlag = true;
        p.inFrame = false;
        p.onesRun = 0;
        bits = kFlagBits;
    } else {
        // idle line, boundaries from here
        p.slot = Slot::Idle;
        p.inFrame = false;
        p.localTalkFrame = false;
        p.idleAnchor = at;
        return;
    }
    p.shifting = true;
    const uint64_t gen = ++p.txGeneration;
    scheduler_->schedule(at + bit * bits, [this, c, gen] { slotEnded(c, gen); },
                         "SCC transmit");
}

// send abort: eight 1s, fifo cleared, latch set
void Scc::sendAbort(Channel c) {
    Port& p = port_[c];
    p.txBufferFull = false;
    p.sendingCrc = false;
    p.txUnderrunLatch = false;  // so that it rises again
    setTxUnderrunLatch(c);
    if (sdlc(c) && (p.wr[5] & kWr5TxEnable)) {
        const Tick bit = bitTicks(c);
        if (bit != 0) {
            p.slot = Slot::Abort;
            p.inFrame = false;
            p.closingFlag = false;
            p.localTalkFrame = false;
            p.shifting = true;
            p.onesRun = 0;
            const uint64_t gen = ++p.txGeneration;
            scheduler_->scheduleAfter(bit * 8u, [this, c, gen] {
                Port& q = port_[c];
                if (gen != q.txGeneration) return;
                q.shifting = false;
                q.slot = Slot::Idle;
                q.idleAnchor = scheduler_->now();
                updateInterrupt();
            }, "SCC abort");
        }
    }
}

// --- receiver ---

// in local loopback the receiver hears the transmitter, not RxD (2.6.1)
void Scc::characterArrived(Channel c, uint8_t character) {
    if (port_[c].wr[14] & kWr14LocalLoopback) return;
    if (!asynchronous(c)) return;
    receive(c, character);
}

// start, data, parity and stop bits at the receiver's width
Tick Scc::characterTicks(Channel c) const {
    const Tick bit = bitTicks(c);
    if (bit == 0) return 0;
    const Port& p = port_[c];
    static constexpr unsigned kStopHalves[4] = {0, 2, 3, 4};
    const unsigned halves = 2u * (1u + rxCharacterBits(c) +
                                  ((p.wr[4] & kWr4ParityEnable) ? 1u : 0u)) +
                            kStopHalves[(p.wr[4] >> 2) & 0x03u];
    return bit * halves / 2u;
}

void Scc::receive(Channel c, uint8_t character) {
    Port& p = port_[c];
    if (!(p.wr[3] & kWr3RxEnable)) return;
    // curio's localtalk: enabling the transmitter disables the receiver (3.6.7.2)
    if ((p.enr & kEnrLocalTalk) && sdlc(c) && (p.wr[5] & kWr5TxEnable)) return;
    const unsigned width = rxCharacterBits(c);
    const uint8_t value = static_cast<uint8_t>(character & ((1u << width) - 1u));
    if (p.rxCount == kRxFifoDepth) {
        // overrun flags the overwritten character
        p.rxData[kRxFifoDepth - 1] = value;
        p.rxStatus[kRxFifoDepth - 1] = kRr1RxOverrun;
    } else {
        p.rxData[p.rxCount] = value;
        p.rxStatus[p.rxCount] = 0;
        ++p.rxCount;
    }
    updateInterrupt();
}

uint8_t Scc::readData(Channel c) {
    Port& p = port_[c];
    if (p.rxCount == 0) return 0;
    const uint8_t value = p.rxData[0];
    // errors latch when read until error reset
    p.rr1Latched = static_cast<uint8_t>(p.rr1Latched | p.rxStatus[0]);
    for (unsigned i = 1; i < p.rxCount; ++i) {
        p.rxData[i - 1] = p.rxData[i];
        p.rxStatus[i - 1] = p.rxStatus[i];
    }
    --p.rxCount;
    if ((p.wr[1] & kWr1RxModeMask) == kWr1RxFirstOrSpecial) p.rxFirstArmed = false;
    updateInterrupt();
    return value;
}

// WR1 bits 4-3: receive interrupt modes
bool Scc::rxInterruptPending(const Port& p) const {
    if (p.rxCount == 0) return false;
    switch (p.wr[1] & kWr1RxModeMask) {
        case kWr1RxFirstOrSpecial: return p.rxFirstArmed;
        case kWr1RxAllOrSpecial: return true;
        default: return false;
    }
}

bool Scc::specialConditionPending(const Port& p) const {
    if ((p.wr[1] & kWr1RxModeMask) == 0) return false;
    uint8_t conditions = kRr1RxOverrun | kRr1CrcFramingError | kRr1EndOfFrame;
    if (p.wr[1] & kWr1ParityIsSpecial) conditions |= kRr1ParityError;
    uint8_t status = p.rr1Latched;
    if (p.rxCount != 0) status = static_cast<uint8_t>(status | p.rxStatus[0]);
    return (status & conditions) != 0;
}

// --- interrupts ---

uint8_t Scc::modifiedVector() const {
    // vector modification and priority (table 2-9)
    unsigned code = 0;
    bool any = false;
    for (unsigned c : {unsigned(kChannelA), unsigned(kChannelB)}) {
        const Port& p = port_[c];
        const unsigned channelBit = c == kChannelA ? 0b100u : 0u;
        if (specialConditionPending(p)) { code = channelBit | 0b011u; any = true; break; }
        if (rxInterruptPending(p)) { code = channelBit | 0b010u; any = true; break; }
        if (p.txInterruptPending && (p.wr[1] & kWr1TxInterruptEnable)) {
            code = channelBit | 0b000u; any = true; break;
        }
        if (p.externalStatusPending && (p.wr[1] & kWr1ExternalStatusEnable)) {
            code = channelBit | 0b001u; any = true; break;
        }
    }

    const uint8_t vector = port_[kChannelB].wr[2];
    if (!any) {
        // nothing pending: the vector unchanged
        return vector;
    }
    // status high selects bits 6-4
    if (wr9_ & kWr9StatusHigh)
        return static_cast<uint8_t>((vector & ~0x70u) | (code << 4));
    return static_cast<uint8_t>((vector & ~0x0Eu) | (code << 1));
}

bool Scc::interruptPending() const {
    return channelInterruptPending(kChannelA) || channelInterruptPending(kChannelB);
}

bool Scc::channelInterruptPending(Channel c) const {
    // MIE gates every source
    if (!(wr9_ & kWr9MasterInterruptEnable)) return false;
    const Port& p = port_[c];
    if (p.externalStatusPending && (p.wr[1] & kWr1ExternalStatusEnable)) return true;
    if (p.txInterruptPending && (p.wr[1] & kWr1TxInterruptEnable)) return true;
    return rxInterruptPending(p) || specialConditionPending(p);
}

void Scc::updateInterrupt() {
    // every state change ends here, so the request pins follow too
    updateWaitRequest(kChannelA);
    updateWaitRequest(kChannelB);
    if (interrupt_) interrupt_->drive(interruptDriver_, interruptPending());
}

}  // namespace happymac
