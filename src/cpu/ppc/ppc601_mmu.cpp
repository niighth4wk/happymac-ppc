// ppc601_mmu.cpp - the 601's address translation: segments, bats, pages and the utlb
// references: PowerPC 601 RISC Microprocessor User's Manual (MPC601UM/AD), ch. 6; 5.4.3, 5.4.4

#include "happymac/cpu/ppc/ppc601.hpp"

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

// --- segments ---

bool Ppc601::inIoControllerSegment(uint32_t ea) const {
    const uint32_t sr = sr_[ea >> kSegmentShift];
    return ioControllerSegment(sr) && !memoryForced(sr);
}

// --- block address translation (601UM 6.7) ---

// the four pairs are unified: instruction and data alike (601UM 6.7.1)
bool Ppc601::matchBlock(uint32_t ea, BlockMatch& match) const {
    const uint32_t page = (ea >> kBatPageShift) & kBatBlockIndex;
    for (unsigned n = 0; n < 4; ++n) {
        const uint32_t upper = bat_[2 * n], lower = bat_[2 * n + 1];
        if (!(lower & kBatValid)) continue;
        const uint32_t size = lower & kBatSizeMask;
        // address bits under bsm ones are forced to zero, then compared (601UM 6.7.2)
        if ((page & ~size) != ((upper >> kBatPageShift) & kBatBlockIndex)) continue;
        const uint32_t base = (lower >> kBatPageShift) & kBatBlockIndex;
        match.physical = ((base | (page & size)) << kBatPageShift) |
                         (ea & ((1u << kBatPageShift) - 1));
        match.upper = upper;
        match.base = base << kBatPageShift;
        match.span = (size << kBatPageShift) | ((1u << kBatPageShift) - 1);
        return true;
    }
    return false;
}

// the key against pp, for blocks and pages alike (601UM tables 6-7, 6-8)
bool Ppc601::accessAllowed(bool key, uint32_t pp, bool write) {
    if (pp == 3) return !write;
    if (key && pp == 0) return false;
    if (key && pp == 1) return !write;
    return true;
}

// the bat's key from msr[pr]
bool Ppc601::blockAllows(uint32_t upper, bool write) const {
    const bool key = (upper & ((msr_ & msr601::kPR) ? kBatKu : kBatKs)) != 0;
    return accessAllowed(key, upper & kBatPp, write);
}

// --- page address translation (601UM 6.8, 6.9) ---

// the primary or secondary pteg's physical address (601UM 6.9.1.4, figure 6-19)
uint32_t Ppc601::ptegAddress(uint32_t vsid, uint32_t ea, bool secondary) const {
    const uint32_t pageIndex = (ea >> kPageShift) & kPageIndexMask;
    uint32_t hash = (vsid & kHashMask) ^ pageIndex;
    if (secondary) hash = ~hash;
    hash &= kHashMask;
    const uint32_t mask = sdr1_ & kHtabMask;
    const uint32_t middle = ((sdr1_ >> kSdr1MaskableShift) & kHtabMask) | ((hash >> kHashLowBits) & mask);
    return (sdr1_ & kHtabBase) | (middle << kSdr1MaskableShift) |
           ((hash & ((1u << kHashLowBits) - 1)) << kPtegShift);
}

// a table search: primary pteg, then secondary (601UM 6.9.2)
bool Ppc601::searchPageTable(uint32_t vsid, uint32_t ea, uint32_t& pteAddress, uint32_t& word1) {
    const uint32_t api = ((ea >> kPageShift) & kPageIndexMask) >> kApiShift;
    for (unsigned h = 0; h < 2; ++h) {
        const uint32_t pteg = ptegAddress(vsid, ea, h != 0);
        const uint32_t want = kPteValid | (vsid << kPteVsidShift) | (h ? kPteH : 0u) | api;
        for (uint32_t at = pteg; at < pteg + kPtegBytes; at += kPteBytes) {
            // pte reads are cacheable bursts, wim 001 (601UM 6.9.2)
            const uint64_t pte = readPhysical(at, kPteBytes, kWimDirect);
            if (uint32_t(pte >> 32) == want) {
                pteAddress = at;
                word1 = uint32_t(pte);
                return true;
            }
        }
    }
    return false;
}

// the 601 writes r with a byte store, and c (with r) with a half word (601UM figure 6-23)
void Ppc601::writeHistory(uint32_t pteAddress, uint32_t word1, unsigned bytes) {
    const uint32_t value = bytes == 1 ? (word1 >> 8) & 0xFF : word1 & 0xFFFF;
    // through the cache as the table search's reads were (601UM 6.9.2)
    writePhysical(pteAddress + kPteHistoryOffset, bytes, value, kWimDirect);
}

uint32_t Ppc601::translatePage(uint32_t ea, uint32_t sr, Access access) {
    const bool write = access == Access::Store || access == Access::Dcbz;
    const uint32_t vsid = sr & kSegmentVsid;
    const uint32_t set = (ea >> kPageShift) & kUtlbSetMask;
    const uint32_t tag = (ea >> kUtlbTagShift) & kUtlbTagMask;
    const bool key = (sr & ((msr_ & msr601::kPR) ? kSegmentKu : kSegmentKs)) != 0;
    auto fault = [&](uint32_t dsisrBits, uint32_t srr1Bits) {
        if (access == Access::Fetch) raise(Ppc601Vector::InstructionAccess, ea, srr1Bits);
        dataAccess(ea, dsisrBits, write);
    };

    TlbEntry* entry = nullptr;
    for (unsigned way = 0; way < 2; ++way) {
        TlbEntry& e = utlb_[2 * set + way];
        if (e.valid && e.vsid == vsid && e.tag == tag) {
            entry = &e;
            utlbReplace_[set] = uint8_t(way ^ 1);  // least recently used
        }
    }

    if (!entry) {
        // a miss: the search, the entry loaded, r set (601UM 6.9.2, figure 6-23)
        uint32_t pteAddress = 0, word1 = 0;
        if (!searchPageTable(vsid, ea, pteAddress, word1)) fault(dsisr601::kNotFound, srr1601::kNotFound);
        const unsigned way = utlbReplace_[set];
        utlbReplace_[set] = uint8_t(way ^ 1);
        const bool rWasClear = !(word1 & kPteR);
        word1 |= kPteR;
        utlb_[2 * set + way] = TlbEntry{true, vsid, tag, word1};
        ++tlbWrites_;
        entry = &utlb_[2 * set + way];
        // dcbz through w or i: r written, then the alignment exception
        if (access == Access::Dcbz && (word1 & kPteWriteThroughOrInhibit)) {
            if (rWasClear) writeHistory(pteAddress, word1, 1);
            alignment(ea);
        }
        const bool allowed = accessAllowed(key, word1 & kPtePp, write);
        if (allowed && write && !(word1 & kPteC)) {
            word1 |= kPteC;
            entry->word1 = word1;
            writeHistory(pteAddress, word1, 2);
        } else if (rWasClear) {
            writeHistory(pteAddress, word1, 1);
        }
        if (!allowed) fault(dsisr601::kProtection, srr1601::kProtection);
    } else {
        if (access == Access::Dcbz && (entry->word1 & kPteWriteThroughOrInhibit)) alignment(ea);
        if (!accessAllowed(key, entry->word1 & kPtePp, write)) fault(dsisr601::kProtection, srr1601::kProtection);
        // a store with c clear in the utlb: a table search to set it (601UM table 6-17)
        if (write && !(entry->word1 & kPteC)) {
            uint32_t pteAddress = 0, word1 = 0;
            if (!searchPageTable(vsid, ea, pteAddress, word1)) fault(dsisr601::kNotFound, srr1601::kNotFound);
            word1 |= kPteR | kPteC;
            writeHistory(pteAddress, word1, 2);
            entry->word1 |= kPteC;
            ++tlbWrites_;
        }
    }
    accessWim_ = entry->word1 & kWimBits;
    pageWord1_ = entry->word1;
    return (entry->word1 & kPtePpnMask) | (ea & kPageOffset);
}

// tlbie: both entries of the set the address selects, and all the itlb (601UM 3.8.4, 6.1.12)
void Ppc601::invalidateTlbSet(uint32_t ea) {
    const uint32_t set = (ea >> kPageShift) & kUtlbSetMask;
    utlb_[2 * set].valid = false;
    utlb_[2 * set + 1].valid = false;
    ++tlbWrites_;
    purgeItlb();
}

// --- the itlb (601UM 6.2) ---

// an entry covering the address, made the most recent
const Ppc601::ItlbEntry* Ppc601::findItlb(uint32_t ea) {
    for (unsigned rank = 0; rank < kItlbEntries; ++rank) {
        const uint8_t n = itlbOrder_[rank];
        const ItlbEntry& e = itlb_[n];
        if (!e.valid || ((ea ^ e.ea) & ~e.span)) continue;
        for (unsigned k = rank; k > 0; --k) itlbOrder_[k] = itlbOrder_[k - 1];
        itlbOrder_[0] = n;
        return &e;
    }
    return nullptr;
}

// a new translation into the least recently used entry
void Ppc601::loadItlb(const ItlbEntry& entry) {
    const uint8_t n = itlbOrder_[kItlbEntries - 1];
    itlb_[n] = entry;
    for (unsigned k = kItlbEntries - 1; k > 0; --k) itlbOrder_[k] = itlbOrder_[k - 1];
    itlbOrder_[0] = n;
}

// mtsr, mtsrin, a bat's mtspr and tlbie clear every valid bit (601UM 6.2)
void Ppc601::purgeItlb() {
    for (ItlbEntry& e : itlb_) e.valid = false;
    fetchPageValid_ = false;
}

// --- data (601UM 6.5.2, figure 6-3) ---

void Ppc601::dataAccess(uint32_t ea, uint32_t dsisrBits, bool write) {
    dsisr_ = dsisrBits | (write ? dsisr601::kStore : 0u);
    dar_ = ea;
    raise(Ppc601Vector::DataAccess, pc_, 0);
}

uint32_t Ppc601::translateData(uint32_t ea, Access access) {
    const bool write = access == Access::Store || access == Access::Dcbz;
    const uint32_t sr = sr_[ea >> kSegmentShift];
    // the segment is looked at first, whatever msr[dt]; t=1 prevails over a bat (601UM table 6-10)
    if (ioControllerSegment(sr)) {
        if (!memoryForced(sr)) notBuilt("I/O controller interface access");
        // sr[28-31] then the effective address' low 28 bits; no protection (601UM 6.10.4)
        accessWim_ = kWimMemoryForced;
        return ((sr & 0xFu) << kSegmentShift) | (ea & kSegmentOffset);
    }
    if (!(msr_ & msr601::kDT)) {
        accessWim_ = kWimDirect;
        return ea;
    }
    BlockMatch match;
    const uint32_t page = ea >> kPageShift;
    bool block = dataBlockValid_ && page == dataBlockPage_;
    if (block) {
        match.physical = dataBlockPhysical_ | (ea & kPageOffset);
        match.upper = dataBlockUpper_;
    } else if (matchBlock(ea, match)) {
        // a block's page translates the same way until a bat changes
        block = dataBlockValid_ = true;
        dataBlockPage_ = page;
        dataBlockPhysical_ = match.physical & ~kPageOffset;
        dataBlockUpper_ = match.upper;
    }
    if (block) {
        if (!blockAllows(match.upper, write)) dataAccess(ea, dsisr601::kProtection, write);
        // dcbz through a write-through or cache-inhibited block (601UM 5.4.6.1.4)
        if (access == Access::Dcbz && (match.upper & kBatWriteThroughOrInhibit)) alignment(ea);
        accessWim_ = match.upper & kWimBits;
        return match.physical;
    }
    return translatePage(ea, sr, access);
}

// --- the instrument's view ---

bool Ppc601::lookUp(uint32_t ea, uint32_t& physical, bool translated) {
    const uint32_t sr = sr_[ea >> kSegmentShift];
    if (ioControllerSegment(sr)) {
        if (!memoryForced(sr)) return false;
        physical = ((sr & 0xFu) << kSegmentShift) | (ea & kSegmentOffset);
        return true;
    }
    if (!translated && !(msr_ & msr601::kDT)) {
        physical = ea;
        return true;
    }
    BlockMatch match;
    if (matchBlock(ea, match)) {
        physical = match.physical;
        return true;
    }
    // the table search, without its transfer-error exception
    const uint32_t vsid = sr & kSegmentVsid;
    const uint32_t api = ((ea >> kPageShift) & kPageIndexMask) >> kApiShift;
    for (unsigned h = 0; h < 2; ++h) {
        const uint32_t pteg = ptegAddress(vsid, ea, h != 0);
        const uint32_t want = kPteValid | (vsid << kPteVsidShift) | (h ? kPteH : 0u) | api;
        for (uint32_t at = pteg; at < pteg + kPtegBytes; at += kPteBytes) {
            uint64_t pte = 0;
            if (!bus_.read || !bus_.read(at, kPteBytes, pte)) return false;
            // the table as the processor sees it: a modified sector over memory
            uint8_t bytes[kPteBytes];
            for (unsigned i = 0; i < kPteBytes; ++i) bytes[i] = uint8_t(pte >> (8 * (kPteBytes - 1 - i)));
            overlayCache(at, kPteBytes, bytes);
            pte = 0;
            for (unsigned i = 0; i < kPteBytes; ++i) pte = pte << 8 | bytes[i];
            if (uint32_t(pte >> 32) == want) {
                physical = (uint32_t(pte) & kPtePpnMask) | (ea & kPageOffset);
                return true;
            }
        }
    }
    return false;
}

// --- instructions (601UM 6.5.2, 5.4.4) ---

uint32_t Ppc601::translateFetch(uint32_t ea) {
    const uint32_t page = ea >> kPageShift;
    if (fetchPageValid_ && page == fetchPage_) {
        accessWim_ = fetchPageWim_;
        return fetchPagePhysical_ | (ea & kPageOffset);
    }
    uint32_t physical = ea;
    uint32_t wim = kWimDirect;
    if (msr_ & msr601::kIT) {  // direct otherwise: the segment registers are not read
        const uint32_t sr = sr_[ea >> kSegmentShift];
        BlockMatch match;
        if (ioControllerSegment(sr)) {
            // a fetch from an I/O segment: srr1[0-15] all clear on the 601 (601UM table 5-11)
            if (!memoryForced(sr)) raise(Ppc601Vector::InstructionAccess, ea, 0);
            physical = ((sr & 0xFu) << kSegmentShift) | (ea & kSegmentOffset);
            wim = kWimMemoryForced;
        } else if (const ItlbEntry* e = findItlb(ea)) {
            // a hit leaves the bats and utlb alone; keys from msr[pr] now
            const bool allowed =
                e->block ? blockAllows(e->protection, false)
                         : accessAllowed((e->sr & ((msr_ & msr601::kPR) ? kSegmentKu : kSegmentKs)) != 0,
                                         e->protection & kPtePp, false);
            if (!allowed) raise(Ppc601Vector::InstructionAccess, ea, srr1601::kProtection);
            physical = e->base | (ea & e->span);
            wim = e->wim;
        } else if (matchBlock(ea, match)) {
            if (!blockAllows(match.upper, false))
                raise(Ppc601Vector::InstructionAccess, ea, srr1601::kProtection);
            physical = match.physical;
            wim = match.upper & kWimBits;
            loadItlb(ItlbEntry{true, true, ea & ~match.span, match.span, match.base, wim, match.upper, sr});
        } else {
            physical = translatePage(ea, sr, Access::Fetch);
            wim = accessWim_;
            loadItlb(ItlbEntry{true, false, ea & ~kPageOffset, kPageOffset, physical & ~kPageOffset, wim,
                               pageWord1_, sr});
        }
    }
    // kept until msr, a bat or a segment changes
    fetchPageValid_ = true;
    fetchPage_ = page;
    fetchPagePhysical_ = physical & ~kPageOffset;
    fetchPageWim_ = accessWim_ = wim;
    return physical;
}

}  // namespace happymac
