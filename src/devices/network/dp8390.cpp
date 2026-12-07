// dp8390.cpp - the dp8390d nic
// references: National Semiconductor DP8390D/NS32490D data sheet (LAN Databook 1992)

#include "happymac/devices/network/dp8390.hpp"

#include <cmath>
#include <cstdio>

namespace happymac {

namespace {

// reserved registers read $FF; nothing reads them
constexpr uint8_t kReservedRead = 0xFF;
// tallies stop at 192
constexpr uint8_t kTallyLimit = 0xC0;
// receive ring pages are 256 bytes
constexpr unsigned kPageBytes = 256;
// 4 bytes of status open each frame
constexpr unsigned kHeaderBytes = 4;
// loopback runts are at least 8 bytes
constexpr size_t kShortestRunt = 8;

// loopback TSR by mode (section 12)
constexpr uint8_t kLoopbackTsr[4] = {0x00, 0x53, 0x43, 0x03};

// multicast index as apple's ethertalk nb driver computes it
unsigned multicastIndex(const std::vector<uint8_t>& frame) {
    uint32_t crc = 0xFFFFFFFFu;
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint32_t top = crc >> 31;
            crc <<= 1;
            if (top != ((frame[i] >> bit) & 1u)) crc ^= 0x04C11DB7u;
        }
    return crc >> 26;
}

}  // namespace

// --- reset ---

void Dp8390::reset() {
    // power-on reset bits (section 11)
    cr_ = uint8_t((cr_ & ~(kCrTxp | kCrSta)) | kCrRd2 | kCrStp);
    isr_ = uint8_t(isr_ | kIsrRst);
    imr_ = 0;
    dcr_ = uint8_t(dcr_ | kDcrLas);
    tcr_ = uint8_t(tcr_ & ~(3u << kTcrLbShift));
    ++transmitGeneration_;
    transmitting_ = false;
    stopPending_ = false;
    updateInterrupt();
}

// --- registers ---

uint8_t Dp8390::read(unsigned ra) {
    ra &= 15u;
    if (ra == 0) return cr_;
    switch (page()) {
        case 0:
            // page 0 reads (10.1)
            switch (ra) {
                case 0x1: return uint8_t(clda_);
                case 0x2: return uint8_t(clda_ >> 8);
                case 0x3: return bnry_;
                case 0x4: return tsr_;
                case 0x5: return ncr_;
                // fifo reads advance a pointer
                case 0x6: return fifo_[fifoRead_++ & 7u];
                case 0x7: return isr_;
                case 0x8: return uint8_t(crda_);
                case 0x9: return uint8_t(crda_ >> 8);
                case 0xC: return rsr_;
                // tallies clear when read
                case 0xD: { const uint8_t v = cntr0_; cntr0_ = 0; return v; }
                case 0xE: { const uint8_t v = cntr1_; cntr1_ = 0; return v; }
                case 0xF: { const uint8_t v = cntr2_; cntr2_ = 0; return v; }
                default: return kReservedRead;
            }
        case 1:
            if (ra <= 6) return par_[ra - 1];
            if (ra == 7) return curr_;
            return mar_[ra - 8];
        case 2:
            // page 2 reads back the configuration
            switch (ra) {
                case 0x1: return pstart_;
                case 0x2: return pstop_;
                case 0x4: return tpsr_;
                case 0xC: return rcr_;
                case 0xD: return tcr_;
                case 0xE: return dcr_;
                case 0xF: return imr_;
                default: return kReservedRead;
            }
        default:
            // page 3 is empty
            return kReservedRead;
    }
}

void Dp8390::write(unsigned ra, uint8_t value) {
    ra &= 15u;
    if (ra == 0) { commandWritten(value); return; }
    switch (page()) {
        case 0:
            // page 0 writes (10.1)
            switch (ra) {
                case 0x1: pstart_ = value; break;
                case 0x2: pstop_ = value; break;
                case 0x3: bnry_ = value; break;
                case 0x4: tpsr_ = value; break;
                case 0x5: tbcr_ = uint16_t((tbcr_ & 0xFF00u) | value); break;
                case 0x6: tbcr_ = uint16_t((tbcr_ & 0x00FFu) | (value << 8)); break;
                case 0x7:
                    // writing 1 clears an ISR bit; RST unaffected
                    isr_ = uint8_t(isr_ & ~(value & ~kIsrRst));
                    updateInterrupt();
                    break;
                case 0x8: rsar_ = uint16_t((rsar_ & 0xFF00u) | value); break;
                case 0x9: rsar_ = uint16_t((rsar_ & 0x00FFu) | (value << 8)); break;
                case 0xA: rbcr_ = uint16_t((rbcr_ & 0xFF00u) | value); break;
                case 0xB: rbcr_ = uint16_t((rbcr_ & 0x00FFu) | (value << 8)); break;
                case 0xC: rcr_ = value; break;
                case 0xD: tcr_ = value; break;
                case 0xE: dcr_ = value; break;
                case 0xF: imr_ = value; updateInterrupt(); break;
                default: break;
            }
            break;
        case 1:
            if (ra <= 6) par_[ra - 1] = value;
            else if (ra == 7) curr_ = value;
            else mar_[ra - 8] = value;
            break;
        case 2:
            // of page 2 only the local dma address is kept
            if (ra == 0x1) clda_ = uint16_t((clda_ & 0xFF00u) | value);
            else if (ra == 0x2) clda_ = uint16_t((clda_ & 0x00FFu) | (value << 8));
            break;
        default:
            break;
    }
}

void Dp8390::commandWritten(uint8_t value) {
    const bool wasStarted = (cr_ & kCrSta) != 0;
    // TXP is the chip's own
    cr_ = uint8_t((value & ~kCrTxp) | (cr_ & kCrTxp));
    if (value & kCrStp) {
        // STP finishes the frame in progress
        if (wasStarted) cr_ = uint8_t(cr_ | kCrSta);
        if (transmitting_) stopPending_ = true;
        else isr_ = uint8_t(isr_ | kIsrRst);
    } else if (value & kCrSta) {
        // start clears RST
        isr_ = uint8_t(isr_ & ~kIsrRst);
        stopPending_ = false;
    }

    // remote dma: no port; a zero count completes at once
    const unsigned remote = (value >> 3) & 7u;
    if (remote == 1u || remote == 2u) {
        crda_ = rsar_;
        if (rbcr_ == 0) raise(kIsrRdc);
    } else if (remote == 3u) {
        // send packet starts at the boundary
        crda_ = uint16_t(bnry_ << 8);
    }

    // transmit needs STA set and STP clear
    if ((value & kCrTxp) && started() && !transmitting_) startTransmit();
    updateInterrupt();
}

// --- transmitter ---

void Dp8390::startTransmit() {
    transmitting_ = true;
    cr_ = uint8_t(cr_ | kCrTxp);
    // TSR and NCR clear on a new transmit
    tsr_ = 0;
    ncr_ = 0;
    frame_.clear();
    const uint16_t start = uint16_t(tpsr_ << 8);
    for (unsigned i = 0; i < tbcr_; ++i)
        frame_.push_back(localRead(swizzle(uint16_t(start + i))));
    // CRC 0: the transmitter appends it
    if (!(tcr_ & kTcrCrc)) {
        const uint32_t fcs = ethernet::fcs(frame_);
        for (int k = 0; k < 4; ++k) frame_.push_back(uint8_t(fcs >> (8 * k)));
    }
    const uint64_t g = ++transmitGeneration_;
    if (scheduler_ && clock_)
        scheduler_->scheduleAfter(
            Tick(std::llround(ethernet::wireSeconds(frame_.size()) * double(clock_->masterRate()))),
            [this, g] { transmissionEnded(g); }, "DP8390 frame");
    else
        transmissionEnded(g);
}

void Dp8390::transmissionEnded(uint64_t generation) {
    if (generation != transmitGeneration_ || !transmitting_) return;
    transmitting_ = false;
    cr_ = uint8_t(cr_ & ~kCrTxp);
    ++framesSent_;
    const unsigned lb = loopbackMode();
    if (lb == 0u) {
        // PTX; the card's transceiver gives carrier and heartbeat
        tsr_ = kTsrPtx;
    } else {
        // loopback keeps the last 8 bytes and the count
        tsr_ = kLoopbackTsr[lb];
        unsigned at = 0;
        for (uint8_t b : frame_) fifo_[at++ & 7u] = b;
        const uint16_t received = uint16_t(frame_.size());
        fifo_[at++ & 7u] = uint8_t(received);
        fifo_[at++ & 7u] = uint8_t(received >> 8);
        fifo_[at++ & 7u] = uint8_t(received >> 8);
        fifoRead_ = 0;
        // loopback: RSR 02, only PTX set
        bool multicast = false;
        if (accepts(frame_, multicast)) rsr_ = kRsrCrc;
    }
    raise(kIsrPtx);
    // mode 3 also sends to the coax
    if ((lb == 0u || lb == 3u) && cable_) cable_->send(frame_);
    if (stopPending_) {
        stopPending_ = false;
        raise(kIsrRst);
    }
    updateInterrupt();
}

// --- receiver ---

// physical, broadcast and multicast filters
bool Dp8390::accepts(const std::vector<uint8_t>& frame, bool& multicast) const {
    if (frame.size() < 6) return false;
    multicast = (frame[0] & 1u) != 0;
    bool broadcast = true;
    for (unsigned i = 0; i < 6; ++i)
        if (frame[i] != 0xFF) broadcast = false;
    if (!multicast) {
        if (rcr_ & kRcrPro) return true;
        for (unsigned i = 0; i < 6; ++i)
            if (frame[i] != par_[i]) return false;     // "PAR0 DA7 ... DA0"
        return true;
    }
    if (broadcast && (rcr_ & kRcrAb)) return true;
    if (rcr_ & kRcrAm) {
        const unsigned index = multicastIndex(frame);
        return ((mar_[index >> 3] >> (index & 7u)) & 1u) != 0;
    }
    return false;
}

// missed packet: no buffer, monitor mode or offline
void Dp8390::missed() {
    rsr_ = kRsrMpa;
    count(cntr2_);
}

void Dp8390::count(uint8_t& counter) {
    // tallies stick at 192
    if (counter < kTallyLimit) ++counter;
    if (counter & 0x80u) raise(kIsrCnt);
}

// store an accepted frame in the receive ring
void Dp8390::receive(const std::vector<uint8_t>& frame) {
    // in loopback nothing is stored
    if (loopbackMode() != 0u) return;
    bool multicast = false;
    if (!accepts(frame, multicast)) return;
    if (!started()) { missed(); updateInterrupt(); return; }
    // runts only with AR, and at least 8 bytes
    if (frame.size() < ethernet::kMinimumFrame &&
        (!(rcr_ & kRcrAr) || frame.size() < kShortestRunt))
        return;
    // MON counts and does not store
    if (rcr_ & kRcrMon) { missed(); updateInterrupt(); return; }

    // stored at CURR, four bytes in
    const uint8_t first = curr_;
    uint8_t page = first;
    unsigned at = kHeaderBytes;
    for (uint8_t b : frame) {
        if (at == kPageBytes) {
            // PSTOP wraps; the boundary overflows (OVW)
            uint8_t next = uint8_t(page + 1u);
            if (next == pstop_) next = pstart_;
            if (next == bnry_) {
                missed();
                raise(kIsrOvw | kIsrRst);
                return;
            }
            page = next;
            at = 0;
        }
        localWrite(swizzle(uint16_t((page << 8) | at)), b);
        ++at;
    }
    // the rest of the last page is discarded
    uint8_t next = uint8_t(page + 1u);
    if (next == pstop_) next = pstart_;
    clda_ = uint16_t((page << 8) | at);

    // header: status, next page, count with header and crc
    rsr_ = uint8_t(kRsrPrx | (multicast ? unsigned(kRsrPhy) : 0u));
    const uint16_t base = uint16_t(first << 8);
    const uint16_t bytes = uint16_t(kHeaderBytes + frame.size());
    localWrite(swizzle(base), rsr_);
    localWrite(swizzle(uint16_t(base + 1u)), next);
    localWrite(uint16_t(base + 2u), uint8_t(bytes));
    localWrite(uint16_t(base + 3u), uint8_t(bytes >> 8));
    // CURR moves to the next free page
    curr_ = next;
    ++framesReceived_;
    raise(kIsrPrx);
}

// --- cable ---

void Dp8390::attachCable(EthernetCable* cable) {
    cable_ = cable;
    ++listenGeneration_;
    if (cable_) scheduleListen(ethernet::kCablePollSeconds);
}

void Dp8390::scheduleListen(double seconds) {
    if (!scheduler_ || !clock_) return;
    const uint64_t g = listenGeneration_;
    scheduler_->scheduleHostPollAfter(Tick(std::llround(seconds * double(clock_->masterRate()))),
                                      [this, g] { listen(g); }, "DP8390 cable");
}

// next frame once the last has gone by
void Dp8390::listen(uint64_t generation) {
    if (generation != listenGeneration_ || !cable_) return;
    if (!cable_->receive(arriving_)) {
        scheduleListen(ethernet::kCablePollSeconds);
        return;
    }
    scheduler_->noteHostInput();
    receive(arriving_);
    scheduleListen(ethernet::wireSeconds(arriving_.size()));
}

// --- interrupt ---

void Dp8390::raise(uint8_t bits) {
    isr_ = uint8_t(isr_ | bits);
    updateInterrupt();
}

void Dp8390::updateInterrupt() {
    // INT while an unmasked bit is set; not RST
    if (interruptObserver_) interruptObserver_((isr_ & imr_ & 0x7Fu) != 0);
}

std::string Dp8390::summary() const {
    char line[160];
    std::snprintf(line, sizeof line,
                  "DP8390: %llu frame(s) sent, %llu received; CR $%02X ISR $%02X IMR $%02X RCR $%02X "
                  "TCR $%02X DCR $%02X CURR $%02X BNRY $%02X",
                  framesSent_, framesReceived_, cr_, isr_, imr_, rcr_, tcr_, dcr_, curr_, bnry_);
    return line;
}

}  // namespace happymac
