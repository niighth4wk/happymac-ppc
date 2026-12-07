// mc68040_mmu.hpp - the mc68040's two memory management units
// references: M68040 User's Manual sec. 3; M68000 Family Programmer's Reference Manual

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "happymac/core/types.hpp"

namespace happymac {

// the 68040's instruction and data mmus
// three fixed levels, two page sizes, 64-entry atcs
class Mc68040Mmu {
public:
    // the physical bus for table searches (3.2.5)
    struct PhysicalBus {
        std::function<bool(Address, uint32_t&)> readLong;
        /// A descriptor write-back: `locked` for the read-modify-write form.
        std::function<bool(Address, uint32_t, bool locked)> writeLong;
    };

    explicit Mc68040Mmu(PhysicalBus bus) : bus_(std::move(bus)) {}

    // --- registers (UM 3.1, figs 3-3 to 3-6) ---
    struct Registers {
        uint32_t urp = 0;
        uint32_t srp = 0;
        uint32_t tc = 0;      ///< sixteen bits, "word transfers"
        uint32_t itt0 = 0;
        uint32_t itt1 = 0;
        uint32_t dtt0 = 0;
        uint32_t dtt1 = 0;
        uint32_t mmusr = 0;
    };
    const Registers& registers() const { return r_; }

    /// UM 3.1.1: "Bits 8-0 of an address loaded into the URP or the SRP must
    /// be zero." MOVEC: "Unimplemented bits are read as zeros."
    static constexpr uint32_t kRootImplemented = 0xFFFFFE00u;
    // TC, figure 3-4: "E P 0 ... 0"; "Bits 13-0 are undefined (reserved)".
    static constexpr uint32_t kTcEnable = 1u << 15;
    static constexpr uint32_t kTcPage8K = 1u << 14;
    static constexpr uint32_t kTcImplemented = kTcEnable | kTcPage8K;
    // TTx, figure 3-5. "Bits 12-10, 7, 4, 3, 1, and 0 always read as zero."
    static constexpr uint32_t kTtEnable = 1u << 15;
    static constexpr uint32_t kTtWriteProtect = 1u << 2;
    static constexpr unsigned kTtSShift = 13;
    static constexpr unsigned kTtCmShift = 5;
    static constexpr unsigned kTtUShift = 8;
    static constexpr uint32_t kTtImplemented = 0xFFFFE364u;
    // MMUSR, figure 3-6: PA 31-12, B G U1 U0 S CM(2) M 0 W T R.
    static constexpr uint32_t kSrBusError = 1u << 11;
    static constexpr uint32_t kSrGlobal = 1u << 10;
    static constexpr unsigned kSrUShift = 8;
    static constexpr uint32_t kSrSupervisor = 1u << 7;
    static constexpr unsigned kSrCmShift = 5;
    static constexpr uint32_t kSrModified = 1u << 4;
    static constexpr uint32_t kSrWriteProtect = 1u << 2;
    static constexpr uint32_t kSrTransparent = 1u << 1;
    static constexpr uint32_t kSrResident = 1u << 0;
    static constexpr uint32_t kSrImplemented = 0xFFFFFFF7u;

    /// UM 3.3: "four-way set-associative caches that each store 64 logical-
    /// to-physical address translations".
    static constexpr unsigned kAtcSets = 16;
    static constexpr unsigned kAtcWays = 4;

    /// The cache modes of UM 3.1.3 and 3.2.2.3.
    enum class CacheMode : uint8_t {
        WriteThrough = 0,        ///< 00 = Cachable, Write-through
        Copyback = 1,            ///< 01 = Cachable, Copyback
        NoncachableSerialized = 2,
        Noncachable = 3,
    };

    /// UM 3.6.1: "the E-bits of the TCR and TTRs are cleared, disabling
    /// address translation"; "RSTI does not affect the P-bit"; "A reset of
    /// the processor does not invalidate any entries in the ATCs".
    void reset() {
        r_.tc &= ~kTcEnable;
        r_.itt0 &= ~kTtEnable;
        r_.itt1 &= ~kTtEnable;
        r_.dtt0 &= ~kTtEnable;
        r_.dtt1 &= ~kTtEnable;
        ++generation_;
    }

    // MOVEC. UM 3.7.4: "Reading or writing any of the MMU registers ... does
    // not flush the ATCs."
    void setTc(uint32_t v) { r_.tc = v & kTcImplemented; ++generation_; }
    void setUrp(uint32_t v) { r_.urp = v & kRootImplemented; ++generation_; }
    void setSrp(uint32_t v) { r_.srp = v & kRootImplemented; ++generation_; }
    void setMmusr(uint32_t v) { r_.mmusr = v & kSrImplemented; }
    void setItt(unsigned which, uint32_t v) {
        (which ? r_.itt1 : r_.itt0) = v & kTtImplemented;
        ++generation_;
    }
    void setDtt(unsigned which, uint32_t v) {
        (which ? r_.dtt1 : r_.dtt0) = v & kTtImplemented;
        ++generation_;
    }

    // --- translation ---
    enum class Access { Read, Write, ReadModifyWrite };
    enum class Unit { Instruction, Data };

    // eight bytes, so it comes back in a register
    struct Translation {
        Address physical = 0;
        bool fault = false;
        // the SSW ATC bit: every mmu fault (8.4.6.2)
        CacheMode cacheMode = CacheMode::WriteThrough;
        uint8_t userAttributes = 0;   ///< UPA1-UPA0
    };
    static_assert(sizeof(Translation) == 8);

    /// Translate one access. `supervisor` is FC2.
    Translation translate(Address logical, bool supervisor, Access access,
                          Unit unit) {
        // the last translation again: the same result and the same counter step
        const unsigned shift = pageShift();
        Memo& memo = memoFor(unit, logical >> shift);
        if (memo.generation == generation_ && memo.logicalPage == (logical >> shift) &&
            memo.supervisor == supervisor && (access == Access::Read || memo.writable)) {
            if (memo.throughAtc) {
                Atc& atc = atcFor(unit);
                atc.counter = (atc.counter + 1u) & (kAtcWays - 1u);
            }
            Translation t;
            t.physical = (memo.physicalPage << shift) | (logical & ((Address(1) << shift) - 1u));
            t.cacheMode = memo.cacheMode;
            t.userAttributes = memo.userAttributes;
            return t;
        }
        return translateUncached(logical, supervisor, access, unit);
    }

    // instrument: where `logical` goes, changing nothing
    bool peek(Address logical, bool supervisor, Unit unit,
              const std::function<uint32_t(Address)>& readPhysical,
              Address& physical) const;

    // --- the instructions (PRM, mc68040) ---

    /// PFLUSH (An) and PFLUSHN (An): "invalidates the entry in each address
    /// translation cache which matches the logical address in An and the
    /// specified function code" - both caches.
    void flushPage(Address logical, bool supervisor, bool nonGlobalOnly);
    /// PFLUSHA and PFLUSHAN.
    void flushAll(bool nonGlobalOnly);
    /// PTESTR and PTESTW. `fc` is the DFC; 1 and 5 name the data ATC, 2 and
    /// 6 the instruction ATC. Sets the MMUSR and leaves a fresh ATC entry.
    void test(Address logical, unsigned fc, bool write);

    // table search clocks: zero, not broken down by the UM
    unsigned takeTableSearchCycles() {
        const unsigned n = searchCycles_;
        searchCycles_ = 0;
        return n;
    }

    /// How many valid entries each ATC holds, for tests and the report.
    unsigned validEntries(Unit unit) const;
    unsigned long long tableSearches() const { return tableSearches_; }

    // --- idle passes ---
    // the replacement counters, which a pass of hits steps
    struct IdleCounters { unsigned instruction = 0, data = 0; };
    IdleCounters idleCounters() const { return {iatc_.counter, datc_.counter}; }
    // the state without counters, hints or memos, appended to `image`
    void idleImage(std::vector<uint8_t>& image) const;
    // n more passes like the one from `before`
    void repeatIdlePasses(const IdleCounters& before, uint64_t n);

private:
    /// UM figure 3-21: "U1 U0 S CM M W R PHYSICAL ADDRESS" and "V G FC2
    /// LOGICAL ADDRESS".
    struct AtcEntry {
        bool valid = false;
        bool global = false;
        bool supervisor = false;    ///< FC2 of the tag
        uint32_t logicalPage = 0;   ///< logical address >> page shift
        uint32_t physicalPage = 0;  ///< physical address >> page shift
        bool resident = false;      ///< R
        bool supervisorOnly = false;///< S
        bool writeProtect = false;  ///< W
        bool modified = false;      ///< M
        CacheMode cacheMode = CacheMode::WriteThrough;
        unsigned userAttributes = 0;
    };
    struct Atc {
        std::array<std::array<AtcEntry, kAtcWays>, kAtcSets> sets{};
        /// UM 3.3: "A 2-bit counter, which is incremented for each ATC
        /// access, points to the entry to replace when an access misses".
        unsigned counter = 0;
        // each set's way last used, checked before the set is scanned
        std::array<uint8_t, kAtcSets> hint{};
    };

    /// What a table search found, which becomes an ATC entry or the MMUSR.
    struct Search {
        bool busError = false;
        bool resident = false;
        bool global = false;
        bool supervisorOnly = false;
        bool writeProtect = false;
        bool modified = false;
        CacheMode cacheMode = CacheMode::WriteThrough;
        unsigned userAttributes = 0;
        uint32_t physicalPage = 0;
    };

    /// UM figures 3-9 and 3-10, with table 3-1's U and M updates.
    Search search(Address logical, bool supervisor, Access access);

    bool page8K() const { return (r_.tc & kTcPage8K) != 0; }
    unsigned pageShift() const { return page8K() ? 13u : 12u; }
    bool transparent(Address logical, bool supervisor, Unit unit,
                     uint32_t& matched) const;
    static bool ttMatches(uint32_t tt, Address logical, bool supervisor);

    Atc& atcFor(Unit unit) { return unit == Unit::Instruction ? iatc_ : datc_; }
    AtcEntry* lookup(Atc& atc, Address logical, bool supervisor);
    AtcEntry& insert(Atc& atc, Address logical, bool supervisor,
                     const Search& s);

    // the last successful atc translation per unit, repeated exactly while
    // nothing that decides it (registers, atc entries) has changed
    struct Memo {
        uint64_t generation = ~uint64_t(0);
        uint32_t logicalPage = 0;
        uint32_t physicalPage = 0;
        bool supervisor = false;
        bool writable = false;   ///< a write would hit without a search
        bool throughAtc = false; ///< steps the atc counter, as a lookup does
        CacheMode cacheMode = CacheMode::WriteThrough;
        unsigned userAttributes = 0;
    };
    Translation translateUncached(Address logical, bool supervisor,
                                  Access access, Unit unit);
    // recent pages per unit, by the page's low bits; one atc change clears all
    static constexpr unsigned kMemoPages = 16;
    Memo& memoFor(Unit unit, uint32_t page) {
        return (unit == Unit::Instruction ? imemo_ : dmemo_)[page & (kMemoPages - 1u)];
    }

    PhysicalBus bus_;
    Registers r_;
    uint64_t generation_ = 0;
    Memo imemo_[kMemoPages];
    Memo dmemo_[kMemoPages];
    Atc iatc_;
    Atc datc_;
    unsigned searchCycles_ = 0;
    unsigned long long tableSearches_ = 0;
};

}  // namespace happymac
