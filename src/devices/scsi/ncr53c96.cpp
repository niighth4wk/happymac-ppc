// ncr53c96.cpp - the ncr 53c96 advanced scsi controller
// references: NCR 53C94, 53C95, 53C96 Advanced SCSI Controller (February 1990); NCR SCSI Engineering Notebook (1985)

#include "happymac/devices/scsi/ncr53c96.hpp"

namespace happymac {

namespace {

// figure 8's phase encoding: MSG, C/D, I/O
constexpr unsigned kPhaseDataOut = 0, kPhaseDataIn = 1, kPhaseCommand = 2,
                   kPhaseStatus = 3, kPhaseMessageOut = 6, kPhaseMessageIn = 7;

bool isInput(unsigned phase) { return (phase & 1u) != 0; }

}  // namespace

Ncr53c96::Ncr53c96(std::string name, ScsiBus& bus, Hertz clockHz, unsigned registerShift)
    : name_(std::move(name)), bus_(bus), clockHz_(clockHz), registerShift_(registerShift) {
    bus_.watch([this] { busChanged(); });
}

void Ncr53c96::attachInterrupt(Signal& line, bool activeLow) {
    interrupt_ = &line;
    interruptActiveLow_ = activeLow;
    interruptDriver_ = line.addDriver();
    updateInterruptLine();
}

void Ncr53c96::attachDmaRequest(Signal& line, bool inverted) {
    dmaRequestInverted_ = inverted;
    dmaRequestLine_ = &line;
    dmaRequestDriver_ = line.addDriver();
    updateDmaRequestLine();
}

void Ncr53c96::updateDmaRequestLine() {
    if (dmaRequestLine_) dmaRequestLine_->drive(dmaRequestDriver_, dmaRequest() != dmaRequestInverted_);
}

void Ncr53c96::attachClock(Scheduler& scheduler, const MasterClock& clock) {
    scheduler_ = &scheduler;
    clock_ = &clock;
}

void Ncr53c96::reset(bool asserted) {
    if (asserted) resetChip();
}

// reset chip: as a hardware reset
void Ncr53c96::resetChip() {
    flushFifo();
    pendingCommands_.clear();
    commandRegister_ = 0;
    current_ = {};
    stacked_.clear();
    interruptActive_ = false;
    latchedStatus_ = 0;
    terminalCount_ = false;
    config1_ &= 0x07u;
    config2_ = config3_ = 0;
    syncOffset_ = 0;
    clockFactor_ = 2;
    test_ = 0;
    if (mode_ == Mode::Initiator || step_ != Step::Idle) {
        bus_.driveSel(false);
        bus_.driveAtn(false);
        bus_.driveAck(false);
        bus_.driveData(0, false);
    }
    mode_ = Mode::Disconnected;
    step_ = Step::Idle;
    dmaActive_ = false;
    dmaReceiving_ = false;
    atn_ = false;
    ackHeld_ = false;
    ackInterlock_ = false;
    ++generation_;
    updateInterruptLine();
}

// --- registers ---

void Ncr53c96::access(BusCycle& c, Address deviceAddress) {
    if (c.kind == AccessKind::InterruptAck) return;
    const unsigned reg = unsigned(deviceAddress >> registerShift_) & 0xFu;
    if (c.kind == AccessKind::Write) {
        const uint8_t v = uint8_t(c.data);
        if (hook_) hook_(reg, true, v);
        writeRegister(reg, v);
        updateDmaRequestLine();
        c.termination = Termination::Dtack;
        return;
    }
    const uint8_t v = readRegister(reg);
    if (hook_) hook_(reg, false, v);
    updateDmaRequestLine();
    c.completeRead(static_cast<BusData>(v));
}

void Ncr53c96::writeRegister(unsigned reg, uint8_t v) {
    switch (reg) {
        case kCountLow: countLoad_ = uint16_t((countLoad_ & 0xFF00u) | v); break;
        case kCountHigh: countLoad_ = uint16_t((countLoad_ & 0x00FFu) | (v << 8)); break;
        case kFifo:
            if (!fifoPush(v)) latchedStatus_ |= kStatusGrossError;   // "The top of the FIFO is overwritten"
            advance();
            break;
        case kCommand: queueCommand(v); break;
        case kStatus: destinationId_ = v & 7u; break;
        case kInterrupt: timeoutValue_ = v; break;
        case kSequenceStep: syncPeriod_ = v & 0x1Fu; break;
        case kFifoFlags: syncOffset_ = v & 0x0Fu; break;
        case kConfig1: config1_ = v; break;
        // low three bits
        case kClockFactor: clockFactor_ = v & 7u; break;
        case kTest: test_ = v; break;
        case kConfig2: config2_ = v; break;
        case kConfig3: config3_ = v; break;
        default: break;   // $D, $E and the FIFO bottom (synchronous only)
    }
}

uint8_t Ncr53c96::readRegister(unsigned reg) {
    switch (reg) {
        case kCountLow: return uint8_t(counter_);
        case kCountHigh: return uint8_t(counter_ >> 8);
        case kFifo: {
            const uint8_t v = fifoPop();
            advance();
            return v;
        }
        case kCommand: return commandRegister_;
        case kStatus: {
            // status bits 7-3 latched until interrupt is read
            uint8_t v = interruptActive_ ? current_.status : latchedStatus_;
            if (terminalCount_) v |= kStatusTerminalCount;
            if (!(interruptActive_ && (config2_ & 0x40u))) {
                v = uint8_t(v & ~kStatusPhaseMask);
                v |= uint8_t(busPhase());
            }
            return v;
        }
        case kInterrupt: {
            // reading the interrupt register clears all three
            if (!interruptActive_) return 0;
            const uint8_t v = current_.interrupt;
            latchedStatus_ = 0;
            if (!stacked_.empty()) {
                current_ = stacked_.front();
                stacked_.pop_front();
            } else {
                current_ = {};
                interruptActive_ = false;
            }
            updateInterruptLine();
            advance();
            return v;
        }
        case kSequenceStep: return uint8_t(interruptActive_ ? current_.step : sequenceStep_);
        case kFifoFlags:
            // fifo count, then sequence step bits
            return uint8_t((fifo_.size() & 0x1Fu) |
                           ((interruptActive_ ? current_.step : sequenceStep_) << 5));
        case kConfig1: return config1_;
        case kConfig2: return config2_;
        case kConfig3: return config3_;
        default: return 0;   // "NCR reserved"
    }
}

bool Ncr53c96::fifoPush(uint8_t v) {
    if (fifo_.size() >= kFifoDepth) return false;
    fifo_.push_back(v);
    return true;
}

uint8_t Ncr53c96::fifoPop() {
    // empty: the bottom register, which keeps the last byte through it
    if (fifo_.empty()) return bottom_;
    const uint8_t v = fifo_.front();
    fifo_.pop_front();
    bottom_ = v;
    return v;
}

// --- dma ---

bool Ncr53c96::dmaRequest() const {
    if (config2_ & 0x10u) return false;   // "DREQ ... goes to high impedance"
    // received bytes offered until the dma takes them
    if (dmaReceiving_ && !fifo_.empty()) {
        if (!wordDma_) return true;
        if (fifo_.size() >= 2u) return true;
        // one byte left: asked for at the end, unless saved
        return counter_ == 0 && !(config3_ & kConfig3SaveResidual);
    }
    if (!dmaActive_ || step_ == Step::Idle) return false;
    const unsigned phase = busPhase();
    const bool sending = step_ == Step::SelectMessage || step_ == Step::SelectCommand ||
                         (step_ == Step::Transfer && !isInput(initialPhase_));
    (void)phase;
    if (sending) return counter_ > 0 && fifo_.size() < kFifoDepth;
    return !fifo_.empty();
}

bool Ncr53c96::dmaAwaitingTarget() const {
    if (config2_ & 0x10u) return false;
    if (!dmaActive_ || step_ != Step::Transfer || dmaRequest()) return false;
    // receiving: more to come; sending: fifo full
    if (isInput(initialPhase_)) return counter_ > 0;
    return counter_ > 0 && fifo_.size() >= kFifoDepth;
}

uint16_t Ncr53c96::dmaReadWord() {
    const uint8_t first = fifoPop();
    const uint8_t second = fifoPop();
    advance();
    return uint16_t((first << 8) | second);
}

void Ncr53c96::dmaWriteWord(uint16_t value) {
    dmaWrite(uint8_t(value >> 8));
    dmaWrite(uint8_t(value));
}

uint8_t Ncr53c96::dmaRead() {
    const uint8_t v = fifoPop();
    advance();
    return v;
}

void Ncr53c96::dmaWrite(uint8_t value) {
    if (config2_ & 0x10u) return;   // "the ASC will ignore any activity on the DACK/ input"
    // data out counts by DACK
    if (!fifoPush(value)) latchedStatus_ |= kStatusGrossError;
    if (dmaActive_ && counter_ > 0) decrementCounter();
    advance();
}

void Ncr53c96::decrementCounter() {
    if (counter_ == 0) return;
    if (--counter_ == 0) terminalCount_ = true;   // "set when the transfer counter decrements to zero"
}

// --- commands ---

void Ncr53c96::queueCommand(uint8_t value) {
    // some commands run at once; others queue
    const uint8_t code = value & 0x7Fu;
    if (code == kResetChip || code == kResetBus) {
        startCommand(value);
        return;
    }
    if (step_ != Step::Idle) {
        if (pendingCommands_.size() >= 1u) latchedStatus_ |= kStatusGrossError;
        else pendingCommands_.push_back(value);
        return;
    }
    startCommand(value);
}

void Ncr53c96::startCommand(uint8_t value) {
    commandRegister_ = value;
    dmaReceiving_ = false;
    const uint8_t code = value & 0x7Fu;
    const bool dma = (value & kCommandDma) != 0;
    // dma commands load the counter; 0 is 65536
    if (dma) {
        counter_ = countLoad_ ? countLoad_ : 0x10000u;
        terminalCount_ = false;
    }
    switch (code) {
        case kNop: return;
        case kFlushFifo: flushFifo(); dmaReceiving_ = false; return;
        case kResetChip: resetChip(); return;
        case kResetBus: {
            // RSTO for 130 clocks; RSTI sees it
            bus_.driveRst(true);
            bus_.driveRst(false);
            const bool wasConnected = mode_ == Mode::Initiator;
            (void)wasConnected;
            mode_ = Mode::Disconnected;
            step_ = Step::Idle;
            dmaActive_ = false;
            atn_ = false;
            ackHeld_ = false;
            ackInterlock_ = false;
            bus_.driveSel(false);
            bus_.driveAtn(false);
            bus_.driveAck(false);
            bus_.driveData(0, false);
            if (!(config1_ & 0x40u)) raise(kIntScsiReset, 0);
            return;
        }
        case kSelect: case kSelectAtn: case kSelectAtnStop: case kSelectAtn3: {
            if (mode_ != Mode::Disconnected) { raise(kIntIllegalCommand, 0); commandRegister_ = 0; return; }
            running_ = code;
            dmaActive_ = dma;
            sequenceStep_ = 0;
            atn_ = code != kSelect;
            messagesLeft_ = code == kSelectAtn3 ? 3u : code == kSelect ? 0u : 1u;
            step_ = Step::Selecting;
            ++generation_;
            advance();
            return;
        }
        case kEnableSelection: return;      // the chip is never selected here
        case kDisableSelection:
            // no selection begun: function complete
            raise(kIntFunctionComplete, 0);
            return;
        case kTransferInfo: case kCommandComplete: case kMessageAccepted:
        case kTransferPad: case kSetAtn: case kResetAtn: {
            // not an initiator: illegal command
            if (mode_ != Mode::Initiator) {
                commandRegister_ = 0;
                raise(kIntIllegalCommand, 0);
                return;
            }
            if (code == kSetAtn) { atn_ = true; bus_.driveAtn(true); return; }
            if (code == kResetAtn) { atn_ = false; bus_.driveAtn(false); return; }
            running_ = code;
            dmaActive_ = dma;
            if (code == kMessageAccepted) {
                // releases ACK
                ackHeld_ = false;
                step_ = Step::Accepting;
                bus_.driveAck(false);
            } else if (code == kCommandComplete) {
                step_ = Step::CompleteStatus;
            } else {
                initialPhase_ = busPhase();
                step_ = Step::Transfer;
                transferredInPhase_ = 0;
                dmaReceiving_ = dma && isInput(initialPhase_);
            }
            advance();
            return;
        }
        default:
            // unused code: the target group
            commandRegister_ = 0;
            raise(kIntIllegalCommand, 0);
            return;
    }
}

// --- sequencer ---

unsigned Ncr53c96::busPhase() const {
    return (bus_.msg() ? 4u : 0u) | (bus_.cd() ? 2u : 0u) | (bus_.io() ? 1u : 0u);
}

void Ncr53c96::busChanged() {
    if (step_ == Step::Idle && mode_ == Mode::Disconnected) return;
    advance();
}

void Ncr53c96::advance() {
    if (advancing_) { advanceAgain_ = true; return; }
    advancing_ = true;
    for (unsigned pass = 0; pass < 4096u; ++pass) {
        advanceAgain_ = false;
        bool progressed = false;

        // BSY false while connected: disconnected
        if (mode_ == Mode::Initiator && !bus_.bsy() && step_ != Step::Selecting) {
            disconnect(kIntDisconnect);
            progressed = true;
        }

        // held ACK: nothing until REQ drops
        if (ackInterlock_) {
            if (bus_.req()) break;
            ackInterlock_ = false;
            bus_.driveAck(false);
            if (interlockDrivesData_) bus_.driveData(0, false);
            progressed = true;
        }

        switch (step_) {
            case Step::Idle:
                if (!pendingCommands_.empty() && !interruptActive_) {
                    const uint8_t next = pendingCommands_.front();
                    pendingCommands_.pop_front();
                    startCommand(next);
                    progressed = true;
                }
                break;

            case Step::Selecting:
                if (!bus_.sel()) {
                    // arbitrate until it wins
                    if (!bus_.free()) break;
                    const unsigned myId = config1_ & 7u;
                    if (atn_) bus_.driveAtn(true);
                    bus_.driveData(uint8_t((1u << myId) | (1u << destinationId_)), true);
                    bus_.driveSel(true);
                    // time-out from the register and clock
                    if (scheduler_ && clock_ && clockHz_) {
                        const unsigned ccf = clockFactor_ ? clockFactor_ : 8u;
                        const double seconds = double(timeoutValue_ ? timeoutValue_ : 256u) *
                                               8192.0 * double(ccf) / double(clockHz_);
                        const uint64_t g = generation_;
                        scheduler_->scheduleAfter(
                            Tick(seconds * double(clock_->masterRate())),
                            [this, g] { selectionTimedOut(g); }, "53C96 selection time-out");
                    }
                    progressed = true;
                    break;
                }
                if (bus_.bsy()) {
                    // target answered: release SEL and data
                    bus_.driveSel(false);
                    bus_.driveData(0, false);
                    mode_ = Mode::Initiator;
                    ++generation_;   // cancels the time-out
                    step_ = messagesLeft_ ? Step::SelectMessage : Step::SelectCommand;
                    sequenceStep_ = messagesLeft_ ? 0u : 2u;
                    progressed = true;
                }
                break;

            case Step::SelectMessage: {
                if (!bus_.req()) break;
                if (busPhase() != kPhaseMessageOut) {
                    // table 9 step 0: no message out
                    finish(kIntFunctionComplete | kIntBusService, 0);
                    progressed = true;
                    break;
                }
                if (fifo_.empty()) break;      // DMA still to deliver it
                const bool last = messagesLeft_ == 1u;
                // ATN drops before the last message byte's ACK
                if (last && running_ != kSelectAtnStop) { atn_ = false; bus_.driveAtn(false); }
                if (handshakeOut(fifoPop())) {
                    --messagesLeft_;
                    if (messagesLeft_ == 0) {
                        sequenceStep_ = 2;
                        if (running_ == kSelectAtnStop) {
                            // one message byte, then stop
                            finish(kIntFunctionComplete | kIntBusService, 1);
                        } else {
                            step_ = Step::SelectCommand;
                        }
                    }
                    progressed = true;
                }
                break;
            }

            case Step::SelectCommand: {
                if (!bus_.req()) break;
                if (busPhase() != kPhaseCommand) {
                    // no command phase: step 2, or 3 if part sent
                    finish(kIntFunctionComplete | kIntBusService,
                           sequenceStep_ >= 3u ? 4u : 2u);
                    progressed = true;
                    break;
                }
                // an empty fifo does not end the sequence, only the target's
                // phase does; without dma the bottom register goes out
                if (fifo_.empty() && dmaActive_) break;   // the dma's to deliver
                if (handshakeOut(fifoPop())) {
                    sequenceStep_ = 3;
                    progressed = true;
                }
                break;
            }

            case Step::Transfer: {
                if (!bus_.req()) break;
                const unsigned phase = busPhase();
                if (phase != initialPhase_) {
                    // phase change: bus service on the next REQ
                    finish(kIntBusService, sequenceStep_);
                    progressed = true;
                    break;
                }
                if (!isInput(phase)) {
                    const bool done = dmaActive_ ? (counter_ == 0 && fifo_.empty()) : fifo_.empty();
                    if (done) {
                        if (running_ == kTransferPad) { if (!handshakeOut(0)) break; progressed = true; break; }
                        finish(kIntBusService, sequenceStep_);
                        progressed = true;
                        break;
                    }
                    if (fifo_.empty()) break;           // waiting for the DMA
                    const bool lastByte = dmaActive_ ? (counter_ == 0 && fifo_.size() == 1u)
                                                     : fifo_.size() == 1u;
                    if (phase == kPhaseMessageOut && lastByte) { atn_ = false; bus_.driveAtn(false); }
                    if (handshakeOut(fifoPop())) { ++transferredInPhase_; progressed = true; }
                    break;
                }
                // non-dma info in: one byte, then done
                if (!dmaActive_ && transferredInPhase_ >= 1u) {
                    finish(kIntBusService, sequenceStep_);
                    progressed = true;
                    break;
                }
                if (dmaActive_ && counter_ == 0) {
                    if (!fifo_.empty() && !residualOnly()) break;
                    finish(kIntBusService, sequenceStep_);
                    progressed = true;
                    break;
                }
                // message in and status: one byte at a time
                const bool oneAtATime = phase == kPhaseMessageIn || phase == kPhaseStatus;
                if (fifo_.size() >= kFifoDepth || (oneAtATime && dmaActive_ && !fifo_.empty())) break;
                const bool lastMessageByte =
                    phase == kPhaseMessageIn && (!dmaActive_ || counter_ == 1u);
                uint8_t v = 0;
                if (lastMessageByte && running_ != kTransferPad) {
                    // last message byte: ACK stays, function complete
                    v = bus_.data();
                    bus_.driveAck(true);
                    ackHeld_ = true;
                    fifoPush(v);
                    if (dmaActive_) decrementCounter();
                    finish(kIntFunctionComplete, sequenceStep_);
                    progressed = true;
                    break;
                }
                if (handshakeIn(v)) {
                    if (running_ != kTransferPad) fifoPush(v);
                    if (dmaActive_) decrementCounter();   // "Asynchronous data in: ACKO/"
                    ++transferredInPhase_;
                    progressed = true;
                }
                break;
            }

            case Step::CompleteStatus: {
                if (!bus_.req()) break;
                if (busPhase() != kPhaseStatus) {
                    finish(kIntBusService, 0);
                    progressed = true;
                    break;
                }
                uint8_t v = 0;
                if (handshakeIn(v)) {
                    fifoPush(v);
                    step_ = Step::CompleteMessage;
                    progressed = true;
                }
                break;
            }

            case Step::CompleteMessage: {
                if (!bus_.req()) break;
                if (busPhase() != kPhaseMessageIn) {
                    // no message in: terminates early
                    finish(kIntBusService, 0);
                    progressed = true;
                    break;
                }
                // ACK stays after the message byte
                fifoPush(bus_.data());
                bus_.driveAck(true);
                ackHeld_ = true;
                finish(kIntFunctionComplete, 0);
                progressed = true;
                break;
            }

            case Step::Accepting:
                // then disconnect, or the next phase
                if (bus_.req()) {
                    finish(kIntBusService, 0);
                    progressed = true;
                }
                break;
        }
        if (!progressed && !advanceAgain_) break;
    }
    advancing_ = false;
    updateDmaRequestLine();
}

// one byte out; ACK drops once REQ has
bool Ncr53c96::handshakeOut(uint8_t value) {
    if (!bus_.req()) return false;
    bus_.driveData(value, true);
    bus_.driveAck(true);
    if (bus_.req()) {
        ackInterlock_ = true;
        interlockDrivesData_ = true;
        return true;
    }
    bus_.driveAck(false);
    bus_.driveData(0, false);
    return true;
}

// one byte in, latched as ACK rises
bool Ncr53c96::handshakeIn(uint8_t& value) {
    if (!bus_.req()) return false;
    value = bus_.data();
    bus_.driveAck(true);
    if (bus_.req()) {
        ackInterlock_ = true;
        interlockDrivesData_ = false;
        return true;
    }
    bus_.driveAck(false);
    return true;
}

void Ncr53c96::selectionTimedOut(uint64_t generation) {
    if (generation != generation_ || step_ != Step::Selecting) return;
    // table 8 step 0: time-out; leave selecting first
    step_ = Step::Idle;
    bus_.driveSel(false);
    bus_.driveAtn(false);
    bus_.driveData(0, false);
    atn_ = false;
    mode_ = Mode::Disconnected;
    finish(kIntDisconnect, 0);
}

void Ncr53c96::finish(uint8_t interrupt, unsigned sequenceStep) {
    step_ = Step::Idle;
    dmaActive_ = false;
    sequenceStep_ = sequenceStep;
    // a phase change clears the command register
    raise(interrupt, sequenceStep);
}

void Ncr53c96::disconnect(uint8_t interrupt) {
    mode_ = Mode::Disconnected;
    atn_ = false;
    ackHeld_ = false;
    ackInterlock_ = false;
    bus_.driveAtn(false);
    bus_.driveAck(false);
    bus_.driveData(0, false);
    pendingCommands_.clear();
    finish(interrupt, sequenceStep_);
}

void Ncr53c96::raise(uint8_t interrupt, unsigned sequenceStep) {
    Report r;
    r.interrupt = interrupt;
    r.step = uint8_t(sequenceStep & 7u);
    r.status = uint8_t(kStatusInterrupt | latchedStatus_ | busPhase());
    if (interruptActive_) {
        stacked_.push_back(r);
    } else {
        current_ = r;
        interruptActive_ = true;
    }
    updateInterruptLine();
}

void Ncr53c96::updateInterruptLine() {
    if (interrupt_) interrupt_->drive(interruptDriver_, interruptActive_ != interruptActiveLow_);
    updateDmaRequestLine();
}

}  // namespace happymac
