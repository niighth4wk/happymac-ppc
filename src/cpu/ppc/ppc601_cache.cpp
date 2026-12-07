// ppc601_cache.cpp - the 601's unified cache: 32 kb, eight-way, two sectors a line
// references: PowerPC 601 RISC Microprocessor User's Manual (MPC601UM/AD), ch. 4
//             (4.1, 4.4, 4.5, table 4-7), 6.3, 6.9.2, 6.10.6; ch. 10 (dcbi, dcbt, icbi)

#include "happymac/cpu/ppc/ppc601.hpp"

#include <cstring>

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {
constexpr uint32_t kSectorBytes = Ppc601::kCacheSectorBytes;
constexpr uint32_t kSectorMask = kSectorBytes - 1;
constexpr unsigned kLineShift = 6;   // a20-a25 select the set, a26-a31 the byte (601UM 4.1)
constexpr uint32_t kLineMask = 63;
constexpr unsigned kTagShift = 12;   // the tag is pa0-pa19
constexpr unsigned kBeatBytes = 8, kBeats = 4;  // a sector is one four-beat burst (601UM 4.5)
unsigned sectorOf(uint32_t physical) { return (physical >> 5) & 1u; }
}  // namespace

// --- lines ---

Ppc601::CacheLine* Ppc601::findLine(uint32_t physical, unsigned& way) {
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    const uint32_t tag = physical >> kTagShift;
    for (way = 0; way < kCacheWays; ++way) {
        CacheLine& line = cache_[set * kCacheWays + way];
        if (line.tag == tag && line.valid()) return &line;
    }
    return nullptr;
}

const Ppc601::CacheLine* Ppc601::findLine(uint32_t physical) const {
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    const uint32_t tag = physical >> kTagShift;
    for (unsigned way = 0; way < kCacheWays; ++way) {
        const CacheLine& line = cache_[set * kCacheWays + way];
        if (line.tag == tag && line.valid()) return &line;
    }
    return nullptr;
}

// strictly lru: the least recently used line is replaced, invalid or not (601UM 4.1)
void Ppc601::touchLine(unsigned set, unsigned way) {
    auto& order = lru_[set];
    unsigned i = 0;
    while (order[i] != way) ++i;
    for (; i > 0; --i) order[i] = order[i - 1];
    order[0] = uint8_t(way);
}

void Ppc601::setSector(CacheLine& line, unsigned sector, Mesi state) {
    if (state == Mesi::I && line.state[sector] != Mesi::I) ++cacheChanges_;
    line.state[sector] = state;
}

void Ppc601::invalidateCache() {
    for (CacheLine& line : cache_) line = CacheLine{};
    for (auto& order : lru_)
        for (unsigned way = 0; way < kCacheWays; ++way) order[way] = uint8_t(way);
    ++cacheChanges_;
    fetchSector_ = nullptr;
}

// --- bus transfers ---

// a sector read in: the quad word holding the address first (601UM figure 4-2)
void Ppc601::fillSector(CacheLine& line, uint32_t physical, Mesi state) {
    const uint32_t base = physical & ~kSectorMask;
    uint8_t* d = line.data.data() + (base & kLineMask);
    beginTransfer(Bus::Transfer::BurstRead, physical);
    // rom: no side effect, so the burst's bytes are the page's
    if (const uint8_t* page = memoryPage(base)) {
        std::memcpy(d, page + (base & kPageOffset), kSectorBytes);
    } else {
        const unsigned first = ((physical >> 3) & 3u) >= 2 ? 2 : 0;
        for (unsigned k = 0; k < kBeats; ++k) {
            const unsigned beat = (first + k) % kBeats;
            uint64_t v = 0;
            if (!bus_.read || !bus_.read(base + beat * kBeatBytes, kBeatBytes, v)) transferError();
            for (unsigned i = 0; i < kBeatBytes; ++i) d[beat * kBeatBytes + i] = uint8_t(v >> (8 * (kBeatBytes - 1 - i)));
        }
    }
    endTransfer(Bus::Transfer::BurstRead, physical);
    line.state[sectorOf(physical)] = state;
}

// a modified sector written back: "write with kill", in order (601UM 4.5)
void Ppc601::pushSector(CacheLine& line, uint32_t sectorBase) {
    pushBytes(line.data.data() + (sectorBase & kLineMask), sectorBase);
}

void Ppc601::pushBytes(const uint8_t* d, uint32_t sectorBase) {
    beginTransfer(Bus::Transfer::BurstWrite, sectorBase);
    for (unsigned beat = 0; beat < kBeats; ++beat) {
        uint64_t v = 0;
        for (unsigned i = 0; i < kBeatBytes; ++i) v = v << 8 | d[beat * kBeatBytes + i];
        if (!bus_.write || !bus_.write(sectorBase + beat * kBeatBytes, kBeatBytes, v)) transferError();
    }
    endTransfer(Bus::Transfer::BurstWrite, sectorBase);
}

// a modified sector into the write queue, behind the reads (601UM 4.10.1)
void Ppc601::holdCastout(const CacheLine& line, uint32_t sectorBase) {
    for (Castout& c : castouts_) {
        if (c.held) continue;
        c.base = sectorBase;
        std::memcpy(c.data.data(), line.data.data() + (sectorBase & kLineMask), kSectorBytes);
        c.held = true;
        return;
    }
}

void Ppc601::releaseCastouts() {
    for (Castout& c : castouts_) {
        if (!c.held) continue;
        c.held = false;
        pushBytes(c.data.data(), c.base);
    }
}

// the other sector of a line just reloaded, unless hid0 says not (601UM 4.4.4)
void Ppc601::reloadAdjacent(CacheLine& line, uint32_t physical, bool fetch) {
    if (hid0_ & (fetch ? kHid0Drf : kHid0Drl)) return;
    const uint32_t other = physical ^ kSectorBytes;
    if (line.state[sectorOf(other)] != Mesi::I) return;
    fillSector(line, other & ~kSectorMask, Mesi::E);
}

// the sector made present, casting out the lru line's modified sectors (table 4-7)
Ppc601::CacheLine& Ppc601::claimSector(uint32_t physical, Mesi state, bool fill, unsigned& way) {
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    const unsigned sector = sectorOf(physical), other = sector ^ 1u;
    auto zero = [&](CacheLine& l) { std::memset(l.data.data() + sector * kSectorBytes, 0, kSectorBytes); };
    if (CacheLine* line = findLine(physical, way)) {
        if (fill) fillSector(*line, physical, state);
        else zero(*line);
        line->state[sector] = state;
        return *line;
    }
    way = lru_[set][kCacheWays - 1];
    CacheLine& line = cache_[set * kCacheWays + way];
    const uint32_t oldBase = (line.tag << kTagShift) | (set << kLineShift);
    // cast-outs wait in the write queue until the reloads are done (releaseCastouts)
    releaseCastouts();  // any left by a reload that ended in a transfer error
    if (line.state[sector] == Mesi::M) holdCastout(line, oldBase + sector * kSectorBytes);
    setSector(line, sector, Mesi::I);
    if (fill) fillSector(line, physical, Mesi::I);
    else zero(line);
    if (line.state[other] == Mesi::M) holdCastout(line, oldBase + other * kSectorBytes);
    setSector(line, other, Mesi::I);
    line.tag = physical >> kTagShift;
    line.state[sector] = state;
    return line;
}

// an inhibited access that hits pushes and drops the sector (table 4-7 over 6.3.2)
void Ppc601::leaveCacheFor(uint32_t physical) {
    unsigned way = 0;
    CacheLine* line = findLine(physical, way);
    if (!line) return;
    const unsigned sector = sectorOf(physical);
    if (line->state[sector] == Mesi::M) pushSector(*line, physical & ~kSectorMask);
    setSector(*line, sector, Mesi::I);
}

// --- accesses ---

uint64_t Ppc601::readPhysical(uint32_t physical, unsigned bytes, uint32_t wim, bool fetch) {
    if (wim & kWimI) {
        leaveCacheFor(physical);
        uint64_t v = 0;
        beginTransfer(Bus::Transfer::SingleRead, physical);
        if (!bus_.read || !bus_.read(physical, bytes, v)) transferError();
        endTransfer(Bus::Transfer::SingleRead, physical);
        return v;
    }
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    const unsigned sector = sectorOf(physical);
    unsigned way = 0;
    CacheLine* line = findLine(physical, way);
    if (!line || line->state[sector] == Mesi::I) {
        // a miss: a four-beat read, exclusive with no other cache to share it
        line = &claimSector(physical, Mesi::E, true, way);
        reloadAdjacent(*line, physical, fetch);
        releaseCastouts();
    }
    touchLine(set, way);
    const uint8_t* p = line->data.data() + (physical & kLineMask);
    if (fetch) {
        fetchSector_ = line->data.data() + sector * kSectorBytes;
        fetchSectorBase_ = physical & ~kSectorMask;
        fetchSectorChanges_ = cacheChanges_;
        fetchSectorWay_ = uint8_t(way);
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < bytes; ++i) v = v << 8 | p[i];
    return v;
}

// an instruction fetch, as readPhysical's, with the word's decode (fetchedOp_)
uint32_t Ppc601::fetch(uint32_t address) {
    // little-endian: a word's address flips bit 29, after translating the program's (601UM 2.4.6)
    const uint32_t physical = translateFetch(address) ^ endianFlip(4);
    const uint32_t base = physical & ~kSectorMask;
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    DecodedSector& decoded = decoded_[(physical >> 5) & (kDecodedSectors - 1)];
    uint32_t w;
    if (fetchSector_ && fetchSectorChanges_ == cacheChanges_ && base == fetchSectorBase_) {
        // the sector the last fetch read, while it is still held: a hit, lru touched
        if (lru_[set][0] != fetchSectorWay_) touchLine(set, fetchSectorWay_);
        const uint8_t* p = fetchSector_ + (physical & kSectorMask);
        w = uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3];
    } else if (decoded.base == base && !(accessWim_ & kWimI) &&
               cache_[decoded.line].tag == physical >> kTagShift &&
               cache_[decoded.line].state[sectorOf(physical)] != Mesi::I) {
        // still in the line it was last fetched from: the hit readPhysical would find there
        const unsigned way = decoded.line % kCacheWays;
        touchLine(set, way);
        CacheLine& line = cache_[decoded.line];
        fetchSector_ = line.data.data() + sectorOf(physical) * kSectorBytes;
        fetchSectorBase_ = base;
        fetchSectorChanges_ = cacheChanges_;
        fetchSectorWay_ = uint8_t(way);
        const uint8_t* p = line.data.data() + (physical & kLineMask);
        w = uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3];
    } else {
        w = uint32_t(readPhysical(physical, 4, accessWim_, true));
        // a cacheable fetch leaves its sector held: remember where
        if (fetchSector_ && fetchSectorBase_ == base && fetchSectorChanges_ == cacheChanges_) {
            decoded.base = base;
            decoded.line = uint16_t(set * kCacheWays + fetchSectorWay_);
        }
    }
    TimingOp& op = decoded.ops[(physical >> 2) & (decoded.ops.size() - 1)];
    if (op.word != w) op = describeTiming(w);
    fetchedOp_ = &op;
    return w;
}

void Ppc601::writePhysical(uint32_t physical, unsigned bytes, uint64_t value, uint32_t wim) {
    auto bus = [&] {
        beginTransfer(Bus::Transfer::SingleWrite, physical);
        if (!bus_.write || !bus_.write(physical, bytes, value)) transferError();
        endTransfer(Bus::Transfer::SingleWrite, physical);
    };
    if (wim & kWimI) {
        leaveCacheFor(physical);
        bus();
        return;
    }
    const unsigned set = (physical >> kLineShift) & (kCacheSets - 1);
    const unsigned sector = sectorOf(physical);
    unsigned way = 0;
    CacheLine* line = findLine(physical, way);
    const bool present = line && line->state[sector] != Mesi::I;
    auto put = [&] {
        uint8_t* p = line->data.data() + (physical & kLineMask);
        if (idleRecording())
            for (unsigned i = 0; i < bytes; ++i)
                if (p[i] != uint8_t(value >> (8 * (bytes - 1 - i)))) idle_.cacheWritten = true;
        for (unsigned i = 0; i < bytes; ++i) p[i] = uint8_t(value >> (8 * (bytes - 1 - i)));
        touchLine(set, way);
    };
    if (wim & kWimW) {
        // write-through: a held copy written too, a miss allocates nothing (table 4-7)
        if (present) {
            if (line->state[sector] == Mesi::M) {
                pushSector(*line, physical & ~kSectorMask);
                line->state[sector] = Mesi::E;
            }
            put();
        }
        bus();
        return;
    }
    if (!present) {
        // read with intent to modify, then the other sector as a load's would be
        line = &claimSector(physical, Mesi::M, true, way);
        reloadAdjacent(*line, physical, false);
        releaseCastouts();
    }
    if (idleRecording() && line->state[sector] != Mesi::M) idle_.cacheWritten = true;
    line->state[sector] = Mesi::M;  // from s, after the kill; from e, silently
    put();
}

// --- cache instructions (601UM 4.8, table 4-7) ---

// dcbt translates only on a utlb or bat hit, silently (601UM dcbt)
bool Ppc601::touchTranslate(uint32_t ea, uint32_t& physical, uint32_t& wim) {
    if (!(msr_ & msr601::kDT)) {
        physical = ea;
        wim = kWimDirect;
        return true;
    }
    BlockMatch match;
    if (matchBlock(ea, match)) {
        if (!blockAllows(match.upper, false)) return false;
        physical = match.physical;
        wim = match.upper & kWimBits;
        return true;
    }
    const uint32_t sr = sr_[ea >> kSegmentShift];
    const uint32_t vsid = sr & kSegmentVsid;
    const uint32_t set = (ea >> kPageShift) & kUtlbSetMask;
    const uint32_t tag = (ea >> kUtlbTagShift) & kUtlbTagMask;
    const bool key = (sr & ((msr_ & msr601::kPR) ? kSegmentKu : kSegmentKs)) != 0;
    for (unsigned way = 0; way < 2; ++way) {
        const TlbEntry& e = utlb_[2 * set + way];
        if (!e.valid || e.vsid != vsid || e.tag != tag) continue;
        if (!accessAllowed(key, e.word1 & kPtePp, false)) return false;
        utlbReplace_[set] = uint8_t(way ^ 1);  // "affects the utlb's lru" (601UM 4.8.2)
        physical = (e.word1 & kPtePpnMask) | (ea & kPageOffset);
        wim = e.word1 & kWimBits;
        return true;
    }
    return false;
}

void Ppc601::cacheInstruction(unsigned xo, uint32_t ea) {
    constexpr unsigned kDcbst = 54, kDcbf = 86, kDcbtst = 246, kDcbt = 278, kDcbi = 470;
    if (xo == kDcbi) requireSupervisor();
    // all no-ops where t = 1, memory-forced included (601UM 6.10.6, figure 6-27)
    if (ioControllerSegment(sr_[ea >> kSegmentShift])) return;
    if (xo == kDcbt || xo == kDcbtst) {
        uint32_t physical = 0, wim = 0;
        if (!touchTranslate(ea, physical, wim)) return;
        if (wim & kWimI) {
            // a bus read, cache untouched (601UM 4.8.2); sized as a byte load
            uint64_t ignored = 0;
            beginTransfer(Bus::Transfer::SingleRead, physical);
            if (!bus_.read || !bus_.read(physical, 1, ignored)) transferError();
            endTransfer(Bus::Transfer::SingleRead, physical);
            return;
        }
        readPhysical(physical, 1, wim);
        return;
    }
    if (xo != kDcbst && xo != kDcbf && xo != kDcbi) {  // dcbz
        // w or i, by bat or pte, is an alignment exception (601UM 5.4.6.1.4)
        const uint32_t physical = translateData(ea, Access::Dcbz) & ~kSectorMask;
        unsigned way = 0;
        CacheLine* line = findLine(physical, way);
        const unsigned sector = sectorOf(physical);
        if (line && line->state[sector] != Mesi::I) {
            if (idleRecording()) idle_.cacheWritten = true;
            std::memset(line->data.data() + sector * kSectorBytes, 0, kSectorBytes);
            line->state[sector] = Mesi::M;  // from s, after the kill
        } else {
            addressOnly(physical);  // kill block, from s or i (601UM table 4-5)
            line = &claimSector(physical, Mesi::M, false, way);  // no fetch (601UM dcbz)
            releaseCastouts();
        }
        touchLine((physical >> kLineShift) & (kCacheSets - 1), way);
        return;
    }
    // dcbst and dcbf as loads, dcbi as a store, to translation (601UM ch. 10)
    const uint32_t physical = translateData(ea, xo == kDcbi ? Access::Store : Access::Load) & ~kSectorMask;
    // clean, flush or kill block: address-only, whatever the cache holds (601UM table 4-5)
    addressOnly(physical);
    unsigned way = 0;
    CacheLine* line = findLine(physical, way);
    if (!line) return;
    const unsigned sector = sectorOf(physical);
    if (line->state[sector] == Mesi::I) return;
    if (xo == kDcbi) {
        setSector(*line, sector, Mesi::I);  // the modified contents discarded
        return;
    }
    if (line->state[sector] == Mesi::M) pushSector(*line, physical);
    if (xo == kDcbf) setSector(*line, sector, Mesi::I);
    else line->state[sector] = Mesi::E;  // dcbst: m to e
}

// --- snooping (601UM 4.7.8, table 4-7) ---

// a sector pushed for a snoop: it lands in memory
void Ppc601::snoopPush(const uint8_t* d, uint32_t base) {
    if (uint8_t* p = bus_.snoopMemory ? bus_.snoopMemory(base, kSectorBytes) : nullptr) {
        std::memcpy(p, d, kSectorBytes);
    } else if (bus_.write) {
        for (unsigned beat = 0; beat < kBeats; ++beat) {
            uint64_t v = 0;
            for (unsigned i = 0; i < kBeatBytes; ++i) v = v << 8 | d[beat * kBeatBytes + i];
            bus_.write(base + beat * kBeatBytes, kBeatBytes, v);
        }
    }
}

void Ppc601::snoop(uint32_t physical, unsigned bytes, bool write) {
    if (bytes == 0) return;
    const uint32_t last = (physical + bytes - 1) & ~kSectorMask;
    for (uint32_t base = physical & ~kSectorMask;; base += kSectorBytes) {
        // another master modifying the reservation's 32 bytes clears it (601UM 3.5.7)
        if (write && reserved_ && (reservationPhysical_ & ~kSectorMask) == base) reserved_ = false;
        // the write queue is snooped as the tags are: a hit is stored in memory first (601UM 4.10.1)
        for (Castout& c : castouts_) {
            if (!c.held || c.base != base) continue;
            c.held = false;
            snoopPush(c.data.data(), base);
        }
        unsigned way = 0;
        if (CacheLine* line = findLine(base, way)) {
            const unsigned sector = sectorOf(base);
            if (line->state[sector] == Mesi::M) {
                // the push, ahead of the other master's rerun
                snoopPush(line->data.data() + (base & kLineMask), base);
            }
            if (write) setSector(*line, sector, Mesi::I);
            else if (line->state[sector] != Mesi::I && line->state[sector] != Mesi::S) {
                line->state[sector] = Mesi::S;
                ++cacheChanges_;
            }
        }
        if (base == last) break;
    }
}

// --- instruments ---

void Ppc601::overlayCache(uint32_t physical, unsigned count, uint8_t* bytes) const {
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t p = physical + i;
        const CacheLine* line = findLine(p);
        if (line && line->state[sectorOf(p)] != Mesi::I) bytes[i] = line->data[p & kLineMask];
    }
}

char Ppc601::sectorState(uint32_t physical) const {
    const CacheLine* line = findLine(physical);
    if (!line) return 'I';
    static constexpr char kNames[] = {'I', 'S', 'E', 'M'};
    return kNames[unsigned(line->state[sectorOf(physical)])];
}

}  // namespace happymac
