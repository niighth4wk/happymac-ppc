// via.cpp - the 6522 versatile interface adapter
// references: WDC W65C22 data sheet (Feb 2024); Rockwell R6522 data sheet

#include "happymac/devices/system/via.hpp"

namespace happymac {

Via::Via(std::string name, Machine& machine, Hertz phase2,
         unsigned registerSelectShift)
    : name_(std::move(name)),
      machine_(machine),
      phase2_(phase2),
      registerShift_(registerSelectShift),
      irq_(machine.addSignal(name_ + " IRQ", Combine::WiredOr)) {
    machine_.clock().addDomain(phase2_);
    irqDriver_ = irq_.addDriver();
}

// --- wiring ---

void Via::attachPortA(unsigned bit, Signal& line) {
    portA_[bit] = &line;
    portADriver_[bit] = line.addDriver();
    updatePortA();
}

void Via::attachPortB(unsigned bit, Signal& line) {
    portB_[bit] = &line;
    portBDriver_[bit] = line.addDriver();
    // PB6 counts for T2; PB7 is T1's output
    if (bit == 6)
        line.observe([this](bool level) {
            const bool falling = pb6Level_ && !level;
            pb6Level_ = level;
            if (falling) countPb6Pulse();
        });
    updatePortB();
}

void Via::attachCa1(Signal& line) {
    ca1_ = &line;
    ca1Level_ = line.level();
    line.observe([this](bool level) { onCa1(level); });
}

void Via::attachCa2(Signal& line) {
    ca2_ = &line;
    ca2Driver_ = line.addDriver();
    line.driveTristate(ca2Driver_, true, false);  // an input after reset
    ca2Level_ = line.level();
    line.observe([this](bool level) { onCa2(level); });
}

void Via::attachCb1(Signal& line) {
    cb1_ = &line;
    cb1Driver_ = line.addDriver();
    // reset leaves every pin an input (3.9)
    line.driveTristate(cb1Driver_, true, false);
    cb1Level_ = line.level();
    line.observe([this](bool level) { onCb1(level); });
}

void Via::attachShiftClock(Signal& line) {
    shiftClock_ = &line;
    shiftClockLevel_ = line.level();
    line.observe([this](bool level) {
        const bool rising = !shiftClockLevel_ && level;
        const bool falling = shiftClockLevel_ && !level;
        shiftClockLevel_ = level;
        onExternalShiftClock(rising, falling);
    });
}

void Via::attachCb2(Signal& line) {
    cb2_ = &line;
    cb2Driver_ = line.addDriver();
    line.driveTristate(cb2Driver_, true, false);
    cb2Level_ = line.level();
    line.observe([this](bool level) { onCb2(level); });
}

// --- reset ---

void Via::reset(bool asserted) {
    inReset_ = asserted;
    if (!asserted) return;
    // reset clears registers but not timers or SR (3.9)
    ora_ = orb_ = 0;
    ddra_ = withFixedA(0);
    ddrb_ = withFixedB(0);
    ira_ = irb_ = 0;
    acr_ = pcr_ = ifr_ = ier_ = 0;
    shifting_ = false;
    shiftCount_ = 0;
    t1Armed_ = t2Armed_ = false;
    machine_.scheduler().cancel(t1Event_);
    machine_.scheduler().cancel(t2Event_);
    machine_.scheduler().cancel(shiftEvent_);
    machine_.scheduler().cancel(shiftFlagEvent_);
    updatePortA();
    updatePortB();
    // pcr 0 makes CA2 an input
    if (ca2_) ca2_->driveTristate(ca2Driver_, true, false);
    updateIrq();
    refreshCa2Level();
}

// --- bus access ---

void Via::access(BusCycle& cycle, Address deviceAddress) {
    // an interrupt acknowledge is not an access
    if (cycle.kind == AccessKind::InterruptAck) return;

    const unsigned reg = (deviceAddress >> registerShift_) & 0xFu;
    if (cycle.kind == AccessKind::Write) {
        // the via sits on D15-D8
        const unsigned shift = (cycle.size > 1) ? 8u * (cycle.size - 1) : 0u;
        writeRegister(reg, static_cast<uint8_t>(cycle.data >> shift));
        cycle.completeWrite();
        return;
    }
    const uint8_t value = readRegister(reg);
    const unsigned shift = (cycle.size > 1) ? 8u * (cycle.size - 1) : 0u;
    cycle.completeRead(static_cast<BusData>(value) << shift);
}

// --- ports ---

bool Via::pinLevel(Signal* const* port, unsigned bit, uint8_t outputRegister) const {
    // an unattached pin reads what the via drives
    if (!port[bit]) return (outputRegister >> bit) & 1u;
    return port[bit]->level();
}

uint8_t Via::readPortA() {
    // IRA reads the pins, or the CA1 latch
    if (acr_ & 0x01u) return ira_;
    uint8_t v = 0;
    for (unsigned bit = 0; bit < 8; ++bit)
        if (pinLevel(portA_, bit, ora_)) v |= static_cast<uint8_t>(1u << bit);
    return v;
}

uint8_t Via::readPortB() {
    // port b outputs read ORB, not the pin
    uint8_t v = 0;
    const uint8_t latched = (acr_ & 0x02u) ? irb_ : 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        const uint8_t mask = static_cast<uint8_t>(1u << bit);
        bool level;
        if (ddrb_ & mask) {
            level = (orb_ & mask) != 0;
        } else if (acr_ & 0x02u) {
            level = (latched & mask) != 0;
        } else {
            level = pinLevel(portB_, bit, orb_);
        }
        if (level) v |= mask;
    }
    // PB7 follows T1 when ACR7 selects it
    if (acr_ & 0x80u) {
        v = static_cast<uint8_t>(v & 0x7Fu);
        if (pb7_) v |= 0x80u;
    }
    return v;
}

void Via::updatePortA() {
    for (unsigned bit = 0; bit < 8; ++bit) {
        if (!portA_[bit]) continue;
        // a direction 0 releases the pin
        const bool output = (ddra_ >> bit) & 1u;
        portA_[bit]->driveTristate(portADriver_[bit], (ora_ >> bit) & 1u, output);
    }
}

void Via::updatePortB() {
    for (unsigned bit = 0; bit < 8; ++bit) {
        if (!portB_[bit]) continue;
        bool output = ((ddrb_ >> bit) & 1u) != 0;
        bool level = (orb_ >> bit) & 1u;
        // ACR7 gives PB7 to timer 1
        if (bit == 7 && (acr_ & 0x80u)) { output = true; level = pb7_; }
        portB_[bit]->driveTristate(portBDriver_[bit], level, output);
    }
}

// --- control lines ---

void Via::onCa1(bool level) {
    // PCR bit 0: the active edge
    const bool positive = (pcr_ & 0x01u) != 0;
    const bool active = positive ? (!ca1Level_ && level) : (ca1Level_ && !level);
    ca1Level_ = level;
    if (!active) return;
    // latch IRA on this transition
    if (acr_ & 0x01u) {
        uint8_t v = 0;
        for (unsigned bit = 0; bit < 8; ++bit)
            if (pinLevel(portA_, bit, ora_)) v |= static_cast<uint8_t>(1u << bit);
        ira_ = v;
    }
    ++ca1Edges_;
    setFlag(kIrqCa1);
    // handshake: CA2 goes high on the next CA1 edge
    if (((pcr_ >> 1) & 7u) == 4u && ca2_) ca2_->drive(ca2Driver_, true);
}

void Via::setCa2FlagFollowsLevel(bool follows) {
    ca2FlagFollowsLevel_ = follows;
    refreshCa2Level();
}

void Via::refreshCa2Level() {
    if (!ca2FlagFollowsLevel_) return;
    if (ca2Level_) ifr_ = static_cast<uint8_t>(ifr_ | kIrqCa2);
    else ifr_ = static_cast<uint8_t>(ifr_ & ~kIrqCa2);
    updateIrq();
}

void Via::onCa2(bool level) {
    if (ca2FlagFollowsLevel_) {
        ca2Level_ = level;
        refreshCa2Level();
        return;
    }
    const unsigned mode = (pcr_ >> 1) & 7u;
    if (mode >= 4) return;                     // an output mode; not an input
    const bool positive = (mode & 2u) != 0;  // 010/011 are positive-edge
    const bool active = positive ? (!ca2Level_ && level) : (ca2Level_ && !level);
    ca2Level_ = level;
    if (active) setFlag(kIrqCa2);
}

void Via::onCb1(bool level) {
    const bool positive = (pcr_ & 0x10u) != 0;   // PCR bit 4
    const bool active = positive ? (!cb1Level_ && level) : (cb1Level_ && !level);
    const bool rising = !cb1Level_ && level;
    const bool falling = cb1Level_ && !level;
    cb1Level_ = level;
    if (active) {
        ++cb1Edges_;
        if (acr_ & 0x02u) {  // port b input latching
            uint8_t v = 0;
            for (unsigned bit = 0; bit < 8; ++bit)
                if (pinLevel(portB_, bit, orb_)) v |= static_cast<uint8_t>(1u << bit);
            irb_ = v;
        }
        setFlag(kIrqCb1);
        if (((pcr_ >> 5) & 7u) == 4u && cb2_) cb2_->drive(cb2Driver_, true);
    }
    // external shift clock: in on the rise, out on the fall
    if (!shiftClock_) onExternalShiftClock(rising, falling);
}

void Via::onExternalShiftClock(bool rising, bool falling) {
    const unsigned mode = shiftMode();
    if (mode == 3 && rising) shiftPulse();
    if (mode == 7 && falling) shiftPulse();
}

void Via::onCb2(bool level) {
    const unsigned mode = (pcr_ >> 5) & 7u;
    if (mode >= 4) return;
    const bool positive = (mode & 2u) != 0;
    const bool active = positive ? (!cb2Level_ && level) : (cb2Level_ && !level);
    cb2Level_ = level;
    if (active) setFlag(kIrqCb2);
}

void Via::handshakeOnPortARead() {
    // ORA access clears CA1/CA2 flags, unless independent
    if (portAccessClearsFlags_) {
        clearFlag(kIrqCa1);
        const unsigned mode = (pcr_ >> 1) & 7u;
        if (mode != 1 && mode != 3) clearFlag(kIrqCa2);
    }
    handshakeOnPortAWrite();
}

void Via::handshakeOnPortAWrite() {
    const unsigned mode = (pcr_ >> 1) & 7u;
    if (!ca2_) return;
    if (mode == 4) {  // handshake output
        ca2_->drive(ca2Driver_, false);  // low until the next CA1 edge
    } else if (mode == 5) {  // pulse output
        ca2_->drive(ca2Driver_, false);
        machine_.scheduler().scheduleAfter(
            phase2Ticks(),
            [this] { if (ca2_) ca2_->drive(ca2Driver_, true); }, "VIA CA2 pulse");
    }
}

void Via::handshakeOnPortBWrite() {
    const unsigned mode = (pcr_ >> 5) & 7u;
    if (portAccessClearsFlags_) {
        clearFlag(kIrqCb1);
        if (mode != 1 && mode != 3) clearFlag(kIrqCb2);
    }
    if (!cb2_) return;
    if (mode == 4) {
        cb2_->drive(cb2Driver_, false);
    } else if (mode == 5) {
        cb2_->drive(cb2Driver_, false);
        machine_.scheduler().scheduleAfter(
            phase2Ticks(),
            [this] { if (cb2_) cb2_->drive(cb2Driver_, true); }, "VIA CB2 pulse");
    }
}

// --- timers ---

uint16_t Via::counterAt(uint16_t start, Tick loadTick) const {
    const Tick now = const_cast<Machine&>(machine_).scheduler().now();
    if (now <= loadTick) return start;
    const Tick elapsed = (now - loadTick) / phase2Ticks();
    return static_cast<uint16_t>(start - static_cast<uint16_t>(elapsed));
}

void Via::startTimer1() {
    machine_.scheduler().cancel(t1Event_);
    t1Start_ = t1Latch_;
    // T1 counts from the next phase 2 (2.6)
    t1LoadTick_ = machine_.scheduler().now() + phase2Ticks();
    t1Armed_ = true;
    if (acr_ & 0x80u) setPb7(false);  // one-shot: PB7 low until time-out
    t1Event_ = machine_.scheduler().schedule(
        t1LoadTick_ + static_cast<Tick>(t1Start_) * phase2Ticks(),
        [this] { timer1TimedOut(); }, "VIA T1");
}

void Via::timer1TimedOut() {
    if (t1Armed_) setFlag(kIrqT1);
    const bool freeRun = (acr_ & 0x40u) != 0;
    if (acr_ & 0x80u) setPb7(freeRun ? !pb7_ : true);
    if (!freeRun) {
        // one-shot: one interrupt per load
        t1Armed_ = false;
        return;
    }
    // free-run reloads from the latch
    t1Start_ = t1Latch_;
    t1LoadTick_ = machine_.scheduler().now() + phase2Ticks();
    t1Event_ = machine_.scheduler().schedule(
        t1LoadTick_ + static_cast<Tick>(t1Start_) * phase2Ticks(),
        [this] { timer1TimedOut(); }, "VIA T1");
}

void Via::startTimer2() {
    machine_.scheduler().cancel(t2Event_);
    t2Armed_ = true;
    if (acr_ & 0x20u) {
        // pulse counting on PB6's falling edges
        t2PulseCounter_ = t2Start_;
        return;
    }
    t2LoadTick_ = machine_.scheduler().now() + phase2Ticks();
    t2Event_ = machine_.scheduler().schedule(
        t2LoadTick_ + static_cast<Tick>(t2Start_) * phase2Ticks(),
        [this] { timer2TimedOut(); }, "VIA T2");
}

void Via::timer2TimedOut() {
    // T2 interrupts once, then rolls over silently
    if (t2Armed_) {
        ++t2Timeouts_;
        setFlag(kIrqT2);
    }
    t2Armed_ = false;
}

void Via::countPb6Pulse() {
    if (!(acr_ & 0x20u)) return;
    t2PulseCounter_ = static_cast<uint16_t>(t2PulseCounter_ - 1);
    if (t2PulseCounter_ == 0 && t2Armed_) {
        setFlag(kIrqT2);
        t2Armed_ = false;
    }
}

void Via::setPb7(bool high) {
    pb7_ = high;
    updatePortB();
}

// --- shift register ---

void Via::restartShift() {
    machine_.scheduler().cancel(shiftEvent_);
    machine_.scheduler().cancel(shiftFlagEvent_);
    shiftCount_ = 0;
    const unsigned mode = shiftMode();
    shifting_ = mode != 0;
    if (!shifting_) return;
    Tick interval = 0;
    switch (mode) {
        case 1: case 5: case 4:
            // shift rate from T2's low latch; timing unstated
            interval = (static_cast<Tick>(t2Latch_ & 0xFFu) + 2) * phase2Ticks();
            break;
        case 2: case 6:
            interval = 2 * phase2Ticks();  // under phase 2 control
            break;
        default:
            return;  // modes 3 and 7 are clocked by CB1
    }
    shiftEvent_ = machine_.scheduler().scheduleAfter(
        interval, [this] { shiftPulse(); }, "VIA shift");
}

void Via::updateCb1Drive() {
    if (!cb1_) return;
    // CB1 drives the shift clock only in internal modes
    const unsigned mode = shiftMode();
    const bool output = mode == 1 || mode == 2 || mode == 5 || mode == 6;
    cb1_->driveTristate(cb1Driver_, cb1Output_, output && !inReset_);
}

void Via::updateCb2Drive() {
    if (!cb2_) return;
    // CB2 is an output when shifting out or set by PCR
    const bool output = shiftMode() >= 4 || (pcr_ & 0x80u) != 0;
    cb2_->driveTristate(cb2Driver_, cb2Output_, output && !inReset_);
}

void Via::shiftPulse() {
    if (!shifting_) return;
    const unsigned mode = shiftMode();
    const bool out = mode >= 4;
    if (out) {
        // shifting out rotates bit 7 to bit 0
        const bool bit = (sr_ & 0x80u) != 0;
        sr_ = static_cast<uint8_t>((sr_ << 1) | (bit ? 1u : 0u));
        cb2Output_ = bit;
        updateCb2Drive();
    } else {
        const bool bit = cb2_ ? cb2_->level() : false;
        sr_ = static_cast<uint8_t>((sr_ << 1) | (bit ? 1u : 0u));
    }
    // internal modes clock CB1 out
    if (mode != 3 && mode != 7) {
        cb1Output_ = !cb1Level_;
        updateCb1Drive();
    }

    if (++shiftCount_ < 8) {
        if (mode != 3 && mode != 7) {
            const Tick interval =
                (mode == 2 || mode == 6)
                    ? 2 * phase2Ticks()
                    : (static_cast<Tick>(t2Latch_ & 0xFFu) + 2) * phase2Ticks();
            shiftEvent_ = machine_.scheduler().scheduleAfter(
                interval, [this] { shiftPulse(); }, "VIA shift");
        }
        return;
    }

    shiftCount_ = 0;
    if (mode == 3 || mode == 7) {
        // external clock: the flag waits for phase 2
        const Tick period = phase2Ticks();
        const Tick now = machine_.scheduler().now();
        const Tick wait = period - now % period;
        shiftFlagEvent_ = machine_.scheduler().scheduleAfter(
            wait, [this] { setFlag(kIrqShift); }, "VIA shift flag");
        return;
    }
    setFlag(kIrqShift);
    // mode 100 and external modes keep shifting
    if (mode == 4) {
        shiftEvent_ = machine_.scheduler().scheduleAfter(
            (static_cast<Tick>(t2Latch_ & 0xFFu) + 2) * phase2Ticks(),
            [this] { shiftPulse(); }, "VIA shift");
    } else if (mode != 3 && mode != 7) {
        shifting_ = false;
    }
}

// --- interrupts ---

void Via::setFlag(uint8_t bit) {
    ifr_ = static_cast<uint8_t>(ifr_ | bit);
    updateIrq();
}

void Via::clearFlag(uint8_t bit) {
    ifr_ = static_cast<uint8_t>(ifr_ & ~bit);
    updateIrq();
    if (bit & kIrqCa2) refreshCa2Level();
}

void Via::updateIrq() {
    // IRQ from enabled flags; IFR7 reports it
    irq_.drive(irqDriver_, irqAsserted());
}

// --- registers ---

uint8_t Via::readRegister(unsigned reg) {
    switch (reg) {
        case kOrb:
            handshakeOnPortBWrite();  // reading ORB clears the CB flags too
            return readPortB();
        case kOra:
            handshakeOnPortARead();
            return readPortA();
        case kOraNoHandshake:
            return readPortA();
        case kDdrb: return ddrb_;
        case kDdra: return ddra_;
        case kT1cl:
            // reading T1 low clears IFR6
            clearFlag(kIrqT1);
            return static_cast<uint8_t>(counterAt(t1Start_, t1LoadTick_) & 0xFFu);
        case kT1ch:
            return static_cast<uint8_t>(counterAt(t1Start_, t1LoadTick_) >> 8);
        case kT1ll:
            // the latch read leaves IFR6
            return static_cast<uint8_t>(t1Latch_ & 0xFFu);
        case kT1lh:
            return static_cast<uint8_t>(t1Latch_ >> 8);
        case kT2cl: {
            clearFlag(kIrqT2);
            const uint16_t c = (acr_ & 0x20u) ? t2PulseCounter_
                                              : counterAt(t2Start_, t2LoadTick_);
            return static_cast<uint8_t>(c & 0xFFu);
        }
        case kT2ch: {
            const uint16_t c = (acr_ & 0x20u) ? t2PulseCounter_
                                              : counterAt(t2Start_, t2LoadTick_);
            return static_cast<uint8_t>(c >> 8);
        }
        case kSr:
            clearFlag(kIrqShift);
            restartShift();
            return sr_;
        case kAcr: return acr_;
        case kPcr: return pcr_;
        case kIfr: return interruptFlags();
        case kIer:
            // IER reads with bit 7 set
            return static_cast<uint8_t>(ier_ | 0x80u);
        default: return 0;
    }
}

void Via::writeRegister(unsigned reg, uint8_t value) {
    switch (reg) {
        case kOrb:
            orb_ = value;
            handshakeOnPortBWrite();
            updatePortB();
            break;
        case kOra:
            ora_ = value;
            if (portAccessClearsFlags_) {
                clearFlag(kIrqCa1);
                const unsigned mode = (pcr_ >> 1) & 7u;
                if (mode != 1 && mode != 3) clearFlag(kIrqCa2);
            }
            handshakeOnPortAWrite();
            updatePortA();
            break;
        case kOraNoHandshake:
            ora_ = value;
            updatePortA();
            break;
        case kDdrb: ddrb_ = withFixedB(value); updatePortB(); break;
        case kDdra: ddra_ = withFixedA(value); updatePortA(); break;
        case kT1cl:
        case kT1ll:
            // T1 low writes go to the latch
            t1Latch_ = static_cast<uint16_t>((t1Latch_ & 0xFF00u) | value);
            break;
        case kT1ch:
            t1Latch_ = static_cast<uint16_t>((t1Latch_ & 0x00FFu) | (value << 8));
            clearFlag(kIrqT1);
            startTimer1();
            break;
        case kT1lh:
            // high latch clears IFR6, no transfer
            t1Latch_ = static_cast<uint16_t>((t1Latch_ & 0x00FFu) | (value << 8));
            clearFlag(kIrqT1);
            break;
        case kT2cl:
            t2Latch_ = static_cast<uint16_t>((t2Latch_ & 0xFF00u) | value);
            break;
        case kT2ch:
            t2Start_ = static_cast<uint16_t>((t2Latch_ & 0x00FFu) | (value << 8));
            clearFlag(kIrqT2);
            startTimer2();
            break;
        case kSr:
            sr_ = value;
            clearFlag(kIrqShift);
            restartShift();
            break;
        case kAcr:
            acr_ = value;
            updateCb1Drive();
            updateCb2Drive();
            restartShift();
            updatePortB();
            break;
        case kPcr:
            pcr_ = value;
            updateCb2Drive();
            // manual output modes drive the line; input modes let it go
            if (ca2_) {
                const unsigned mode = (pcr_ >> 1) & 7u;
                if (mode < 4) ca2_->driveTristate(ca2Driver_, true, false);
                if (mode == 6) ca2_->drive(ca2Driver_, false);
                if (mode == 7) ca2_->drive(ca2Driver_, true);
            }
            if (cb2_) {
                const unsigned mode = (pcr_ >> 5) & 7u;
                if (mode == 6) cb2_->drive(cb2Driver_, false);
                if (mode == 7) cb2_->drive(cb2Driver_, true);
            }
            break;
        case kIfr:
            // writing 1 clears a flag; bit 7 is not one
            ifr_ = static_cast<uint8_t>(ifr_ & ~(value & 0x7Fu));
            updateIrq();
            refreshCa2Level();
            break;
        case kIer:
            // bit 7 picks set or clear
            if (value & 0x80u) ier_ = static_cast<uint8_t>(ier_ | (value & 0x7Fu));
            else ier_ = static_cast<uint8_t>(ier_ & ~(value & 0x7Fu));
            updateIrq();
            break;
        default: break;
    }
}

}  // namespace happymac
