// mc68851.hpp - the mc68851 paged memory management unit
// references: MC68851 PMMU User's Manual, 3rd ed. 1988 (MC68851UM/AD), sec. 4-7, 11

#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "happymac/core/types.hpp"

namespace happymac {

// the 68020's paged mmu, a chip between the logical and physical buses
// a 64-entry atc tagged by task alias, an 8-entry root pointer table
class Mc68851 {
public:
    // the physical bus, as a table search sees it; false is a bus error
    struct PhysicalBus {
        std::function<bool(Address, uint32_t&)> readLong;
        std::function<bool(Address, uint32_t)> writeLong;
    };

    explicit Mc68851(PhysicalBus bus) : bus_(std::move(bus)) {}

    // --- registers (sec. 6.1) ---
    struct Registers {
        uint64_t crp = 0;
        uint64_t srp = 0;
        uint64_t drp = 0;    // the dma root pointer, fc3 = 1
        uint32_t tc = 0;
        uint8_t cal = 0;     // only bits 7-5 exist
        uint8_t val = 0;
        uint8_t scc = 0;
        uint16_t ac = 0;
        uint16_t psr = 0;
        uint16_t pcsr = 0;
        std::array<uint16_t, 8> bad{};
        std::array<uint16_t, 8> bac{};
    };
    const Registers& registers() const { return r_; }

    // tc, figure 6-3
    static constexpr uint32_t kTcEnable = 1u << 31;
    static constexpr uint32_t kTcSre = 1u << 25;
    static constexpr uint32_t kTcFcl = 1u << 24;
    static constexpr uint32_t kTcImplemented = 0x83FFFFFFu;

    // psr, figure 6-7
    static constexpr uint16_t kPsrBusError = 1u << 15;
    static constexpr uint16_t kPsrLimit = 1u << 14;
    static constexpr uint16_t kPsrSupervisor = 1u << 13;
    static constexpr uint16_t kPsrAccessLevel = 1u << 12;
    static constexpr uint16_t kPsrWriteProtect = 1u << 11;
    static constexpr uint16_t kPsrInvalid = 1u << 10;
    static constexpr uint16_t kPsrModified = 1u << 9;
    static constexpr uint16_t kPsrGate = 1u << 8;
    static constexpr uint16_t kPsrShared = 1u << 7;
    static constexpr uint16_t kPsrLevels = 7u;
    static constexpr uint16_t kPsrImplemented = 0xFF87u;

    // pcsr, figure 6-2
    static constexpr uint16_t kPcsrFlush = 1u << 15;
    static constexpr uint16_t kPcsrLockWarning = 1u << 14;
    static constexpr uint16_t kPcsrTaskAlias = 7u;

    // ac, figure 6-6: mc bit 7, alc bits 5-4, mds bits 1-0
    static constexpr uint16_t kAcModuleControl = 1u << 7;
    static constexpr uint16_t kAcLevelControl = 3u << 4;
    static constexpr uint16_t kAcImplemented = 0x00B3u;
    // a bac's breakpoint enable, figure 6-9
    static constexpr uint16_t kBacEnable = 1u << 15;

    // "there are 64 entries in the cam array" (5.2)
    static constexpr unsigned kAtcEntries = 64;
    // "eight recently-used values of the crp register" (5.3)
    static constexpr unsigned kRptEntries = 8;

    // reset clears tc's e, every bac's e and ac's alc (4.1.1)
    void reset();

    // --- translation ---
    enum class Access { Read, Write, ReadModifyWrite };
    struct Translation {
        Address physical = 0;
        bool fault = false;          // berr to the logical master
        bool cacheInhibit = false;   // cli
    };
    // one access; fc is four bits, fc3 the dma space
    Translation translate(Address logical, unsigned fc, Access access);
    bool enabled() const { return (r_.tc & kTcEnable) != 0; }

    // an instrument's read: the atc, then a search loading nothing
    bool peek(Address logical, unsigned fc,
              const std::function<bool(Address, uint32_t&)>& read, Address& physical);

    // table search clocks since the last call (11.2)
    unsigned takeTableSearchCycles() {
        const unsigned n = searchCycles_;
        searchCycles_ = 0;
        return n;
    }

    // --- the instructions (sec. 6.2, appendix a) ---
    enum class Root { Crp, Srp, Drp };
    // false: an mmu configuration exception (6.3.2.3)
    bool loadTc(uint32_t value);
    bool loadRoot(Root which, uint64_t value);
    uint64_t root(Root which) const {
        return which == Root::Crp ? r_.crp : which == Root::Srp ? r_.srp : r_.drp;
    }
    void loadCal(uint8_t v) { r_.cal = v & kLevelBits; }
    void loadVal(uint8_t v) { r_.val = v & kLevelBits; }
    void loadScc(uint8_t v) { r_.scc = v; }
    void loadAc(uint16_t v);
    void loadPsr(uint16_t v) { r_.psr = v & kPsrImplemented; }
    // pcsr is read only (6.1.2)
    void loadBad(unsigned n, uint16_t v) { r_.bad[n & 7u] = v; }
    void loadBac(unsigned n, uint16_t v);

    void flushAll();
    // pflush, or pflushs with shared: fc and mask are four bits
    void flush(unsigned fc, unsigned mask, bool shared);
    void flush(unsigned fc, unsigned mask, bool shared, Address logical);
    // pflushr: a task's entries and its rpt slot
    void flushRoot(uint64_t value);
    // pload; false with translation disabled (6.3.2.4)
    bool load(Address logical, unsigned fc, bool write);
    // ptest; false with translation disabled. last: the last descriptor read
    bool test(Address logical, unsigned fc, bool write, unsigned level, Address& last);
    // pvalid: true when the access level check passes (6.3.2.5)
    bool validate(uint32_t source, Address destination) const;
    // the psr condition a pbcc/pscc/pdbcc/ptrapcc names; false: undefined
    bool condition(unsigned cc, bool& result) const;

    // psave writes the breakpoint frame when any is enabled (6.2.7.3)
    bool breakpointsEnabled() const;
    uint8_t taskAlias() const { return currentTa_; }

    // what the instruments and tests ask
    unsigned validEntries() const;
    // set once a guest turns on what is not modelled: access levels, breakpoints
    bool unmodelledFeatureUsed() const { return unmodelledUsed_; }

private:
    static constexpr uint8_t kLevelBits = 0xE0u;

    struct AtcEntry {
        // the tag (figure 5-21): fc, task alias, sg, logical page
        bool valid = false;
        unsigned fc = 0;
        uint8_t ta = 0;
        bool shared = false;
        uint32_t logicalPage = 0;
        // the data (figure 5-22)
        uint32_t physicalPage = 0;
        bool busError = false;
        bool writeProtect = false;
        bool modified = false;
        bool cacheInhibit = false;
        bool gate = false;
        bool locked = false;
        bool history = false;
    };
    struct RptEntry {
        bool valid = false;
        uint64_t value = 0;
        bool history = false;
    };
    struct Search {
        bool invalid = false;
        bool busError = false;
        bool limit = false;
        bool supervisorViolation = false;
        bool writeProtect = false;
        bool cacheInhibit = false;
        bool modified = false;
        bool gate = false;
        bool locked = false;
        bool shared = false;
        bool found = false;          // a page descriptor ended it
        Address physical = 0;
        unsigned levels = 0;
        Address lastDescriptor = 0;
        // what the 11.2 script counts
        unsigned longDescriptors = 0;
        unsigned shortDescriptors = 0;
        unsigned shortToLong = 0;
        bool longIndirect = false;
        bool shortIndirect = false;
        unsigned longPointerUsedWrites = 0;
        unsigned shortPointerUsedWrites = 0;
        bool pageUsedWasSet = true;
        bool pageModifiedWasSet = true;
        bool earlyTermination = false;
        bool longPage = false;
        bool functionCodeLookup = false;
        bool write = false;
    };

    static unsigned searchClocks(const Search& s);
    Search search(Address logical, unsigned fc, bool write, bool updateHistory,
                  unsigned maxLevels);
    unsigned pageShift() const { return (r_.tc >> 20) & 0xFu; }
    bool matches(const AtcEntry& e, unsigned fc, uint32_t page) const {
        return e.valid && e.fc == fc && e.logicalPage == page &&
               (e.shared || e.ta == currentTa_);
    }
    AtcEntry* lookup(Address logical, unsigned fc);
    void insert(Address logical, unsigned fc, const Search& s);
    void invalidateTask(uint8_t ta);
    void updateLockWarning();
    bool readTable(Address a, uint32_t& v) {
        return peekRead_ ? (*peekRead_)(a, v) : bus_.readLong(a, v);
    }

    PhysicalBus bus_;
    const std::function<bool(Address, uint32_t&)>* peekRead_ = nullptr;
    Registers r_;
    std::array<AtcEntry, kAtcEntries> atc_{};
    std::array<RptEntry, kRptEntries> rpt_{};
    std::array<uint8_t, 16> lastHit_{};
    uint8_t currentTa_ = 0;
    unsigned searchCycles_ = 0;
    bool unmodelledUsed_ = false;
};

}  // namespace happymac
