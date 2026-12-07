// mc68030_mmu.hpp - the mc68030's memory management unit
// references: MC68030 User's Manual sec. 9, 11.7; M68000 Family Programmer's Reference Manual sec. 6

#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "happymac/core/types.hpp"

namespace happymac {

// the 68030 mmu: logical to physical, or a fault
// a 22-entry atc; table walks with real bus cycles
class Mc68030Mmu {
public:
    /// The physical bus, as a table search sees it. UM 9.5.2: "The table
    /// search procedure uses physical addresses to access the translation
    /// tables." A `false` return is a bus error on that cycle.
    struct PhysicalBus {
        std::function<bool(Address, uint32_t&)> readLong;
        std::function<bool(Address, uint32_t)> writeLong;
    };

    explicit Mc68030Mmu(PhysicalBus bus) : bus_(std::move(bus)) {}

    // --- registers (UM 9.7, figs 9-35 to 9-38) ---
    struct Registers {
        uint64_t crp = 0;    ///< CPU root pointer, 64 bits
        uint64_t srp = 0;    ///< supervisor root pointer, 64 bits
        uint32_t tc = 0;     ///< translation control
        uint32_t tt0 = 0;    ///< transparent translation 0
        uint32_t tt1 = 0;    ///< transparent translation 1
        uint16_t mmusr = 0;  ///< MMU status
    };
    const Registers& registers() const { return r_; }

    // TC fields, figure 9-36.
    static constexpr uint32_t kTcEnable = 1u << 31;
    static constexpr uint32_t kTcSre = 1u << 25;
    static constexpr uint32_t kTcFcl = 1u << 24;
    // unimplemented bits read 0
    static constexpr uint32_t kTcImplemented = 0x83FFFFFFu;

    // TTx fields, figure 9-37.
    static constexpr uint32_t kTtEnable = 1u << 15;
    static constexpr uint32_t kTtCacheInhibit = 1u << 10;
    static constexpr uint32_t kTtRead = 1u << 9;       ///< R/W: 1 = reads
    static constexpr uint32_t kTtRwMask = 1u << 8;
    /// Bits 14-11, 7 and 3 are zeros in the figure.
    static constexpr uint32_t kTtImplemented = 0xFFFF8777u;

    // MMUSR fields, figure 9-38.
    static constexpr uint16_t kSrBusError = 1u << 15;
    static constexpr uint16_t kSrLimit = 1u << 14;
    static constexpr uint16_t kSrSupervisor = 1u << 13;
    static constexpr uint16_t kSrWriteProtect = 1u << 11;
    static constexpr uint16_t kSrInvalid = 1u << 10;
    static constexpr uint16_t kSrModified = 1u << 9;
    static constexpr uint16_t kSrTransparent = 1u << 6;
    static constexpr uint16_t kSrLevels = 7u;
    static constexpr uint16_t kSrImplemented = 0xEE47u;

    /// UM 9.4: "The ATC is a 22-entry fully associative ... cache".
    static constexpr unsigned kAtcEntries = 22;

    /// UM 9.2.2: reset "clears the E bits of the TC and TTx registers ... A
    /// reset of the processor does not invalidate any entries in the ATC."
    void reset() {
        r_.tc &= ~kTcEnable;
        r_.tt0 &= ~kTtEnable;
        r_.tt1 &= ~kTtEnable;
    }

    // --- translation ---
    enum class Access { Read, Write, ReadModifyWrite };

    struct Translation {
        Address physical = 0;
        bool fault = false;          ///< take a bus error
        bool cacheInhibit = false;   ///< CLOUT
    };

    /// Translate one access. `fc` is the three-bit function code.
    Translation translate(Address logical, unsigned fc, Access access);

    // an instrument's read: the atc, then a search through `read` that
    // loads no entry and sets no history bit; false where an access faults
    bool peek(Address logical, unsigned fc,
              const std::function<bool(Address, uint32_t&)>& read, Address& physical);

    // table search clocks since the last call (11.7)
    unsigned takeTableSearchCycles() {
        const unsigned n = searchCycles_;
        searchCycles_ = 0;
        return n;
    }
    /// Every table search clock since the MMU was made. A diagnostic.
    unsigned long long tableSearchClocks() const { return totalSearchClocks_; }

    // --- the instructions (UM 9.8, PRM sec. 6) ---

    // PMOVE to TC; false: configuration exception (9.7.5.3)
    bool loadTc(uint32_t value, bool flush);
    /// PMOVE to CRP or SRP. False when "the new value of the DT field is zero
    /// (invalid). In this case, the register is loaded with the new value
    /// before the exception is taken."
    bool loadCrp(uint64_t value, bool flush);
    bool loadSrp(uint64_t value, bool flush);
    void loadTt(unsigned which, uint32_t value, bool flush);
    void loadMmusr(uint16_t value) { r_.mmusr = value & kSrImplemented; }

    /// PFLUSHA.
    void flushAll();
    /// PFLUSH fc,mask: "Ones in the mask correspond to applicable bits".
    void flush(unsigned fc, unsigned mask);
    /// PFLUSH fc,mask,<ea>.
    void flush(unsigned fc, unsigned mask, Address logical);

    /// PLOAD. PRM: "The instruction executes despite the value of the E-bit in
    /// the translation control register".
    void load(Address logical, unsigned fc, bool write);

    /// PTEST. Sets MMUSR; returns the physical address of the last descriptor
    /// fetched, for the optional address register.
    Address test(Address logical, unsigned fc, bool write, unsigned level);

    /// How many entries the ATC holds now, for tests and the report.
    unsigned validEntries() const;

private:
    struct AtcEntry {
        bool valid = false;
        unsigned fc = 0;
        uint32_t logicalPage = 0;   ///< logical address >> page shift
        uint32_t physicalPage = 0;  ///< physical address >> page shift
        bool busError = false;
        bool cacheInhibit = false;
        bool writeProtect = false;
        bool modified = false;
        bool history = false;       ///< recently used, for replacement
    };

    /// The outcome of a table search, which becomes an ATC entry or MMUSR.
    struct Search {
        bool invalid = false;       ///< invalid descriptor, S or limit
        bool busError = false;      ///< a physical bus error
        bool limit = false;
        bool supervisorViolation = false;
        bool writeProtect = false;
        bool cacheInhibit = false;
        bool modified = false;
        Address physical = 0;       ///< page frame base plus offset
        unsigned levels = 0;        ///< tables accessed
        Address lastDescriptor = 0;
        // what 11.7's timing depends on
        unsigned longDescriptors = 0;    ///< page and pointer, FC level too
        unsigned shortDescriptors = 0;
        bool longPage = false;
        bool longIndirect = false;
        bool shortIndirect = false;
        unsigned pointerUsedWrites = 0;  ///< U bits set in pointer descriptors
        bool pageHistoryWrite = false;   ///< U and/or M set in the page
        bool earlyTermination = false;   ///< a page met above the bottom
        bool functionCodeLookup = false;
    };

    /// MC68030UM 11.7, the table search time.
    static unsigned searchClocks(const Search& s);

    // UM 9.5.4; PTEST does not update history
    Search search(Address logical, unsigned fc, bool write,
                  bool updateHistory, unsigned maxLevels);

    bool transparent(Address logical, unsigned fc, Access access,
                     bool& cacheInhibit) const;
    static bool ttMatches(uint32_t tt, Address logical, unsigned fc,
                          Access access);

    unsigned pageShift() const { return (r_.tc >> 20) & 0xFu; }
    AtcEntry* lookup(Address logical, unsigned fc);
    void insert(Address logical, unsigned fc, const Search& s);
    void invalidate(Address logical, unsigned fc);

    PhysicalBus bus_;
    // an instrument's reader while it peeks, else the bus
    const std::function<bool(Address, uint32_t&)>* peekRead_ = nullptr;
    bool readTable(Address a, uint32_t& v) {
        return peekRead_ ? (*peekRead_)(a, v) : bus_.readLong(a, v);
    }
    Registers r_;
    std::array<AtcEntry, kAtcEntries> atc_{};
    // the entry last found for each function code, checked before the scan
    std::array<uint8_t, 8> lastHit_{};
    unsigned searchCycles_ = 0;
    unsigned long long totalSearchClocks_ = 0;
};

}  // namespace happymac
