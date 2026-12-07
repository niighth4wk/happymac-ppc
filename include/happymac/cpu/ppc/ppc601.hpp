// ppc601.hpp - the powerpc 601 processor core
// references: PowerPC 601 RISC Microprocessor User's Manual (MPC601UM/AD, "601UM")

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace happymac {

// machine state register bits; IBM numbering, bit 0 the msb (601UM table 2-9)
namespace msr601 {
constexpr uint32_t bit(unsigned n) { return 1u << (31 - n); }
inline constexpr uint32_t kEE  = bit(16);  ///< external and decrementer exceptions enabled
inline constexpr uint32_t kPR  = bit(17);  ///< user (problem) state
inline constexpr uint32_t kFP  = bit(18);  ///< floating point available
inline constexpr uint32_t kME  = bit(19);  ///< machine check enable
inline constexpr uint32_t kFE0 = bit(20);
inline constexpr uint32_t kSE  = bit(21);  ///< single-step trace
inline constexpr uint32_t kFE1 = bit(23);
inline constexpr uint32_t kEP  = bit(25);  ///< exception prefix: vectors at $FFFn_nnnn
inline constexpr uint32_t kIT  = bit(26);  ///< instruction translation
inline constexpr uint32_t kDT  = bit(27);  ///< data translation
// the bits the 601 has; the rest read zero (601UM table 2-9 note)
inline constexpr uint32_t kImplemented = kEE | kPR | kFP | kME | kFE0 | kSE | kFE1 | kEP | kIT | kDT;
// after a hard reset: ME and EP (601UM table 2-36)
inline constexpr uint32_t kHardReset = kME | kEP;
// what every exception clears (601UM tables 5-9 to 5-22)
inline constexpr uint32_t kClearedByException = kEE | kPR | kFP | kFE0 | kSE | kFE1 | kIT | kDT;
}  // namespace msr601

// integer exception register (601UM 2.2.4)
namespace xer601 {
inline constexpr uint32_t kSO = 1u << 31;
inline constexpr uint32_t kOV = 1u << 30;
inline constexpr uint32_t kCA = 1u << 29;
// bits 16-23 the lscbx compare byte, 25-31 the string byte count
inline constexpr uint32_t kImplemented = kSO | kOV | kCA | 0x0000FF7Fu;
}  // namespace xer601

// exception vector offsets (601UM table 5-2)
enum class Ppc601Vector : uint32_t {
    SystemReset = 0x00100,
    MachineCheck = 0x00200,
    DataAccess = 0x00300,
    InstructionAccess = 0x00400,
    External = 0x00500,
    Alignment = 0x00600,
    Program = 0x00700,
    FloatingPointUnavailable = 0x00800,
    Decrementer = 0x00900,
    IoControllerInterfaceError = 0x00A00,
    SystemCall = 0x00C00,
    RunMode = 0x02000,
};

// srr1 bits a program exception sets (601UM table 5-16)
namespace srr1601 {
inline constexpr uint32_t kFloatingPointEnabled = 1u << (31 - 11);
inline constexpr uint32_t kIllegalInstruction = 1u << (31 - 12);
inline constexpr uint32_t kPrivilegedInstruction = 1u << (31 - 13);
inline constexpr uint32_t kTrap = 1u << (31 - 14);
inline constexpr uint32_t kSubsequentAddress = 1u << (31 - 15);
// an instruction access exception's (601UM table 5-11)
inline constexpr uint32_t kNotFound = 1u << (31 - 1);
inline constexpr uint32_t kProtection = 1u << (31 - 4);
}  // namespace srr1601

// dsisr bits a data access exception sets (601UM table 5-10)
namespace dsisr601 {
inline constexpr uint32_t kNotFound = 1u << (31 - 1);       ///< no htab entry or bat
inline constexpr uint32_t kProtection = 1u << (31 - 4);
inline constexpr uint32_t kIoControllerSegment = 1u << (31 - 5);  ///< lwarx, stwcx., lscbx
inline constexpr uint32_t kStore = 1u << (31 - 6);
inline constexpr uint32_t kDataBreakpoint = 1u << (31 - 9);  ///< hid5 matched (601UM 2.3.3.13.4)
}  // namespace dsisr601

// the powerpc 601: instructions, mmu, unified cache and pipeline timing
class Ppc601 {
public:
    // the 601 as bus master, big endian; false is TEA (601UM 8.2.5)
    struct Bus {
        std::function<bool(uint32_t address, unsigned bytes, uint64_t& value)> read;
        std::function<bool(uint32_t address, unsigned bytes, uint64_t value)> write;
        // optional: a page of plain memory, kept while *generation holds
        std::function<const uint8_t*(uint32_t page)> readPage;
        const uint32_t* generation = nullptr;
        // optional: where a snoop's push lands; nullptr outside memory
        std::function<uint8_t*(uint32_t physical, unsigned bytes)> snoopMemory;
        // optional: each transaction's start and end (601UM 9.1)
        enum class Transfer : uint8_t { SingleRead, SingleWrite, BurstRead, BurstWrite, AddressOnly };
        std::function<void(Transfer, uint32_t address)> begin, end;
        // optional: brings a batched board up to this instruction
        std::function<void()> sync;
        // optional: an i/o controller interface operation; false is TEA (601UM 9.6)
        std::function<bool(uint32_t segment, uint32_t ea, unsigned bytes)> extendedTransfer;
    };

    // checkstop (601UM 5.4.2.2), a debug stop (hid1), or not built yet
    enum class State { Running, Checkstop, DebugStop, NotBuilt };

    Ppc601();

    void attachBus(Bus bus) { bus_ = std::move(bus); }

    // HRESET: registers as table 2-36, then fetch from $FFF0_0100
    void hardReset();

    // up to `instructions`; returns how many ran
    uint64_t run(uint64_t instructions);
    // the same, ending at untilCycles or once the board is touched
    uint64_t run(uint64_t instructions, uint64_t untilCycles);
    // the clocks taken when the last instruction began
    uint64_t stepCycles() const { return stepClock_; }
    uint64_t stepsThisRun() const { return stepsThisRun_; }
    // the last instruction reached the bus, rtc or dec
    bool touchedBoard() const { return boardTouched_; }
    // count an exactly repeating idle loop's passes instead of running them
    void setIdlePasses(bool on) { idleOn_ = on; }
    uint64_t idleInstructions() const { return idle_.repeated; }
    // one instruction, or the exception taken in its place
    void step();

    // --- state ---
    State state() const { return state_; }
    const std::string& stopReason() const { return stopReason_; }
    uint32_t pc() const { return pc_; }
    void setPc(uint32_t pc) { pc_ = pc; }
    uint32_t gpr(unsigned n) const { return r_[n & 31]; }
    void setGpr(unsigned n, uint32_t v) { r_[n & 31] = v; }
    uint32_t cr() const { return cr_; }
    void setCr(uint32_t v) { cr_ = v; }
    uint32_t xer() const { return xer_; }
    void setXer(uint32_t v) { xer_ = v & xer601::kImplemented; }
    uint32_t lr() const { return lr_; }
    void setLr(uint32_t v) { lr_ = v; }
    uint32_t ctr() const { return ctr_; }
    void setCtr(uint32_t v) { ctr_ = v; }
    uint32_t mq() const { return mq_; }
    uint32_t msr() const { return msr_; }
    void setMsr(uint32_t v) {
        msr_ = v & msr601::kImplemented;
        forgetTranslations();
    }
    uint32_t srr0() const { return srr0_; }
    uint32_t srr1() const { return srr1_; }
    uint32_t segment(unsigned n) const { return sr_[n & 15]; }
    void setSegment(unsigned n, uint32_t v) {
        sr_[n & 15] = v;
        forgetTranslations();
        purgeItlb();  // as mtsr would
    }
    bool reservation() const { return reserved_; }
    uint64_t fpr(unsigned n) const { return f_[n & 31]; }
    void setFpr(unsigned n, uint64_t v) { f_[n & 31] = v; }
    uint32_t fpscr() const { return fpscr_; }
    // as mfspr reads it in supervisor state; 0 if absent
    uint32_t spr(unsigned n) const;
    uint64_t instructions() const { return instructions_; }
    // pipeline clocks so far, bus stalls included (601UM ch. 7)
    uint64_t cycles() const { return timing_.clock; }
    // the board held the processor for its bus tenures
    void stall(uint64_t clocks);

    // --- pins ---
    // rising edges on RTC (601UM 8.2.11.4)
    void clockRtc(uint32_t edges);
    // INT, the external interrupt input (601UM 5.4.5)
    void setExternalInterrupt(bool asserted) { externalInterrupt_ = asserted; }
    bool decrementerRequested() const { return decrementerRequest_; }
    // rtc edges before the dec can next request an exception
    uint64_t rtcEdgesBeforeDecrementer() const;
    // another master's transfer, snooped (601UM 4.7.8, table 4-7)
    void snoop(uint32_t physical, unsigned bytes, bool write);
    static constexpr uint32_t kRtcHz = 7'812'500;  // 601UM 8.2.11.4

    // --- instruments ---
    static std::string disassemble(uint32_t word, uint32_t address);
    void onInstruction(std::function<void(uint32_t address, uint32_t word)> f) { trace_ = std::move(f); }
    // each exception taken: vector offset, srr0 and dar
    void onException(std::function<void(uint32_t vector, uint32_t srr0, uint32_t dar)> f) { exceptionTrace_ = std::move(f); }
    // a data address translated touching nothing; translated forces msr[dt]
    bool lookUp(uint32_t ea, uint32_t& physical, bool translated = false);
    // the cache's bytes laid over bytes read from memory
    void overlayCache(uint32_t physical, unsigned count, uint8_t* bytes) const;
    // 'I', 'S', 'E' or 'M', for tests
    char sectorState(uint32_t physical) const;

    // --- special-purpose register numbers (601UM tables 3-40, 3-41) ---
    static constexpr unsigned kSprMq = 0, kSprXer = 1, kSprRtcuRead = 4, kSprRtclRead = 5,
                              kSprDecRead = 6, kSprLr = 8, kSprCtr = 9, kSprDsisr = 18,
                              kSprDar = 19, kSprRtcu = 20, kSprRtcl = 21, kSprDec = 22,
                              kSprSdr1 = 25, kSprSrr0 = 26, kSprSrr1 = 27, kSprSprg0 = 272,
                              kSprEar = 282, kSprPvr = 287, kSprIbat0u = 528,
                              kSprHid0 = 1008, kSprHid1 = 1009, kSprHid2 = 1010,
                              kSprHid5 = 1013, kSprHid15 = 1023;
    // after a hard reset (601UM table 2-36)
    static constexpr uint32_t kPvr = 0x00010001u;
    static constexpr uint32_t kHid0Reset = 0x80010080u;
    // hid0[lm], little-endian mode (601UM table 2-22)
    static constexpr uint32_t kHid0Lm = 0x8u;
    static constexpr uint32_t kResetFetch = 0xFFF00100u;  // 601UM 2.7.1
    // dcbz's block, "an eight-word sector" (601UM ch. 1)
    static constexpr uint32_t kCacheSectorBytes = 32;

private:
    struct Abort {};  // an instruction ended in an exception or a stop

    // --- execution ---
    void execute(uint32_t w);
    void executeGroup19(uint32_t w);
    void executeGroup31(uint32_t w);
    void powerShift(uint32_t w);   // the 601's POWER shifts with MQ
    void executeLoadStoreD(uint32_t w);
    bool executeLoadStore31(uint32_t w);
    void executeFloatLoadStoreD(uint32_t w);
    void executeFloatLoadStore31(uint32_t w);
    void floatTransfer(unsigned kind, uint32_t ea, unsigned s);
    void executeGroup63(uint32_t w);
    // --- floating-point arithmetic (ppc601_fpu.cpp) ---
    void executeGroup59(uint32_t w);
    void floatArithmetic(uint32_t w, bool singleFormat);
    void floatRoundToSingle(uint32_t w);
    void floatConvertToInteger(uint32_t w, bool towardZero);
    void floatCompare(uint32_t w, bool ordered);
    void deliverFloat(unsigned d, uint64_t bits, uint32_t flags, uint32_t fprf, bool fr, bool fi, bool rc);
    void suppressFloat(uint32_t flags, bool rc);
    void requireFloatingPoint();

    // --- the fpscr (601UM 2.2.3) ---
    void setFpscr(uint32_t v, uint32_t exceptionsBefore);
    void checkFloatEnabledByMsr();
    void setCr1FromFpscr() { setCrField(1, fpscr_ >> 28); }
    void branchConditional(uint32_t w, uint32_t target);
    bool conditionPasses(unsigned bo, unsigned bi);
    void trap(unsigned to, uint32_t a, uint32_t b);
    void moveFromSpr(uint32_t w);
    void moveToSpr(uint32_t w);
    void setDecrementer(uint32_t v);

    // --- results ---
    void setCr0(uint32_t result);
    void setCrField(unsigned field, unsigned bits) {
        const unsigned shift = 28 - 4 * field;
        cr_ = (cr_ & ~(0xFu << shift)) | ((bits & 0xFu) << shift);
    }
    void setOverflow(bool ov) {
        if (ov) xer_ |= xer601::kOV | xer601::kSO;
        else xer_ &= ~xer601::kOV;
    }
    void setCarry(bool ca) { xer_ = ca ? (xer_ | xer601::kCA) : (xer_ & ~xer601::kCA); }
    bool carry() const { return (xer_ & xer601::kCA) != 0; }

    // --- memory ---
    uint32_t load(uint32_t ea, unsigned bytes);
    void store(uint32_t ea, unsigned bytes, uint32_t value);
    uint64_t readMisaligned(uint32_t ea, unsigned bytes);
    void writeMisaligned(uint32_t ea, unsigned bytes, uint64_t value);
    void checkDataAccess(uint32_t ea, unsigned bytes, bool string = false);
    [[noreturn]] void ioControllerOperation(uint32_t ea, unsigned bytes);
    void checkFloatAccess(uint32_t ea, unsigned bytes);
    // hid5's data address breakpoint, before translation (601UM 2.3.3.13.4)
    void dataBreakpoint(uint32_t ea, unsigned bytes, bool write);
    // hid0[lm]: an aligned access's flipped address bits (601UM table 2-28)
    bool littleEndian() const { return (hid0_ & kHid0Lm) != 0; }
    uint32_t endianFlip(unsigned bytes) const { return littleEndian() && bytes < 8 ? 8u - bytes : 0u; }
    uint64_t loadDouble(uint32_t ea);
    void storeDouble(uint32_t ea, uint64_t value);
    uint32_t fetch(uint32_t address);
    // one aligned access through the cache as wim says
    uint64_t readPhysical(uint32_t physical, unsigned bytes, uint32_t wim, bool fetch = false);
    void writePhysical(uint32_t physical, unsigned bytes, uint64_t value, uint32_t wim);

    // --- the cache (601UM ch. 4): 64 sets of eight lines, two 32-byte sectors a line ---
    enum class Mesi : uint8_t { I, S, E, M };
    struct CacheLine {
        uint32_t tag = 0;  // pa0-pa19
        std::array<Mesi, 2> state{Mesi::I, Mesi::I};
        std::array<uint8_t, 64> data{};
        bool valid() const { return state[0] != Mesi::I || state[1] != Mesi::I; }
    };
    static constexpr unsigned kCacheSets = 64, kCacheWays = 8;
    CacheLine* findLine(uint32_t physical, unsigned& way);
    const CacheLine* findLine(uint32_t physical) const;
    void touchLine(unsigned set, unsigned way);
    CacheLine& claimSector(uint32_t physical, Mesi state, bool fill, unsigned& way);
    void fillSector(CacheLine& line, uint32_t physical, Mesi state);
    void pushSector(CacheLine& line, uint32_t sectorBase);
    void pushBytes(const uint8_t* d, uint32_t sectorBase);
    void snoopPush(const uint8_t* d, uint32_t sectorBase);
    void holdCastout(const CacheLine& line, uint32_t sectorBase);
    void releaseCastouts();
    void beginTransfer(Bus::Transfer t, uint32_t physical) {
        touchBoard();
        if (bus_.begin) bus_.begin(t, physical);
    }
    void touchBoard() {
        if (boardTouched_) return;
        boardTouched_ = true;
        if (bus_.sync) bus_.sync();
    }
    void endTransfer(Bus::Transfer t, uint32_t physical) { if (bus_.end) bus_.end(t, physical); }
    void addressOnly(uint32_t physical) {
        beginTransfer(Bus::Transfer::AddressOnly, physical);
        endTransfer(Bus::Transfer::AddressOnly, physical);
    }
    void setSector(CacheLine& line, unsigned sector, Mesi state);
    void reloadAdjacent(CacheLine& line, uint32_t physical, bool fetch);
    void leaveCacheFor(uint32_t physical);  // a cache-inhibited access that hits
    void invalidateCache();
    void cacheInstruction(unsigned xo, uint32_t ea);
    bool touchTranslate(uint32_t ea, uint32_t& physical, uint32_t& wim);

    // --- translation (601UM ch. 6) ---
    struct BlockMatch {
        uint32_t physical = 0;
        uint32_t upper = 0;  // the matching batNu: wim, keys, pp
        uint32_t base = 0;   // brpn's address, or'd with the effective address' bits under span
        uint32_t span = 0;   // the block's bytes less one
    };
    // the itlb: four pages or blocks, least recently used replaced (601UM 6.2)
    struct ItlbEntry {
        bool valid = false;
        bool block = false;
        uint32_t ea = 0, span = 0;     // covers the addresses whose bits above span equal ea's
        uint32_t base = 0;             // physical: base | (address & span)
        uint32_t wim = 0;
        uint32_t protection = 0;       // a block's batNu, or a page's pte word 1
        uint32_t sr = 0;               // a page's segment register, for its keys
    };
    static constexpr unsigned kItlbEntries = 4;
    const ItlbEntry* findItlb(uint32_t ea);
    void loadItlb(const ItlbEntry& entry);
    void purgeItlb();
    enum class Access { Load, Store, Dcbz, Fetch };
    // one utlb entry: the vsid, la4-la12 and pte word 1 (601UM figure 6-11)
    struct TlbEntry {
        bool valid = false;
        uint32_t vsid = 0;
        uint32_t tag = 0;
        uint32_t word1 = 0;  // ppn, r, c, wim, pp
    };
    bool matchBlock(uint32_t ea, BlockMatch& match) const;
    static bool accessAllowed(bool key, uint32_t pp, bool write);
    bool blockAllows(uint32_t upper, bool write) const;
    uint32_t ptegAddress(uint32_t vsid, uint32_t ea, bool secondary) const;
    bool searchPageTable(uint32_t vsid, uint32_t ea, uint32_t& pteAddress, uint32_t& word1);
    void writeHistory(uint32_t pteAddress, uint32_t word1, unsigned bytes);
    uint32_t translatePage(uint32_t ea, uint32_t sr, Access access);
    void invalidateTlbSet(uint32_t ea);
    uint32_t translateData(uint32_t ea, Access access);
    uint32_t translateData(uint32_t ea, bool write) {
        return translateData(ea, write ? Access::Store : Access::Load);
    }
    uint32_t translateFetch(uint32_t ea);
    // the emulator's own: the last fetch page's and bat data page's translations
    void forgetTranslations() {
        fetchPageValid_ = false;
        dataBlockValid_ = false;
    }
    bool inIoControllerSegment(uint32_t ea) const;  // t=1, not memory-forced
    [[noreturn]] void dataAccess(uint32_t ea, uint32_t dsisrBits, bool write);
    [[noreturn]] void alignment(uint32_t ea);

    // --- exceptions ---
    [[noreturn]] void raise(Ppc601Vector v, uint32_t srr0, uint32_t srr1Bits);
    [[noreturn]] void program(uint32_t srr1Bit) { raise(Ppc601Vector::Program, pc_, srr1Bit); }
    [[noreturn]] void illegal() { program(srr1601::kIllegalInstruction); }
    [[noreturn]] void privileged() { program(srr1601::kPrivilegedInstruction); }
    [[noreturn]] void notBuilt(const std::string& what);
    [[noreturn]] void transferError();
    // hid1's run modes and msr[se]'s trace, around each instruction (601UM 5.4.12)
    void debugBeforeInstruction();
    void debugAfterInstruction(uint32_t w, uint32_t from);
    [[noreturn]] void debugBreak(uint32_t srr0);
    void requireSupervisor() { if (msr_ & msr601::kPR) privileged(); }
    uint32_t vectorAddress(Ppc601Vector v) const {
        return ((msr_ & msr601::kEP) ? 0xFFF00000u : 0u) | uint32_t(v);
    }

    Bus bus_;
    State state_ = State::Running;
    std::string stopReason_;

    std::array<uint32_t, 32> r_{};
    std::array<uint64_t, 32> f_{};  // ieee doubles, as bits
    uint32_t fpscr_ = 0;
    uint32_t pc_ = kResetFetch, nextPc_ = 0;
    uint32_t word_ = 0;  // the instruction being executed
    // a string's word was already checked against hid5 (the emulator's own)
    bool breakpointChecked_ = false;
    // the fp enabled exception taken once this instruction completes
    uint32_t floatEnabled_ = 0;
    uint32_t cr_ = 0, xer_ = 0, lr_ = 0, ctr_ = 0, mq_ = 0, msr_ = msr601::kHardReset;
    uint32_t srr0_ = 0, srr1_ = 0, dsisr_ = 0, dar_ = 0, sdr1_ = 0, ear_ = 0;
    uint32_t rtcu_ = 0, rtcl_ = 0, dec_ = 0;
    std::array<uint32_t, 4> sprg_{};
    std::array<uint32_t, 8> bat_{};  // ibat0u, ibat0l ... ibat3l
    uint32_t hid0_ = kHid0Reset, hid1_ = 0, hid2_ = 0, hid5_ = 0, hid15_ = 0;
    std::array<uint32_t, 16> sr_{};
    bool fetchPageValid_ = false;
    uint32_t fetchPage_ = 0, fetchPagePhysical_ = 0, fetchPageWim_ = 0;
    // the last translation's wim bits (601UM 6.3) and address
    uint32_t accessWim_ = 0, lastPhysical_ = 0;
    bool dataBlockValid_ = false;
    uint32_t dataBlockPage_ = 0, dataBlockPhysical_ = 0, dataBlockUpper_ = 0;
    // the bus's answers for physical pages, direct-mapped by the page's low bits
    struct MemoryPage {
        bool valid = false;
        uint32_t page = 0, generation = 0;
        const uint8_t* bytes = nullptr;
    };
    static constexpr unsigned kMemoryPages = 64;
    std::array<MemoryPage, kMemoryPages> memoryPages_{};
    const uint8_t* memoryPage(uint32_t physical);
    // 128 two-way sets by la13-la19, and each set's next way (601UM 6.8.1)
    std::array<TlbEntry, 256> utlb_{};
    std::array<uint8_t, 128> utlbReplace_{};
    std::array<ItlbEntry, kItlbEntries> itlb_{};
    std::array<uint8_t, kItlbEntries> itlbOrder_{0, 1, 2, 3};  // entries, most recent first
    uint32_t pageWord1_ = 0;  // the pte word 1 the last page translation used
    bool decrementerRequest_ = false, externalInterrupt_ = false;
    bool reserved_ = false;
    uint32_t reservationAddress_ = 0, reservationPhysical_ = 0;
    std::array<CacheLine, kCacheSets * kCacheWays> cache_{};
    // cast-outs held in the write queue while their line reloads (601UM 4.10.1)
    struct Castout {
        bool held = false;
        uint32_t base = 0;
        std::array<uint8_t, 32> data{};
    };
    std::array<Castout, 2> castouts_{};
    std::array<std::array<uint8_t, kCacheWays>, kCacheSets> lru_{};  // ways, most recent first
    // the emulator's own: the sector the last fetch read
    uint32_t cacheChanges_ = 0, fetchSectorChanges_ = 0, fetchSectorBase_ = 0;
    const uint8_t* fetchSector_ = nullptr;
    uint8_t fetchSectorWay_ = 0;

    // --- timing (ppc601_timing.cpp): each stage's next free cycle, in processor clocks ---
    struct Timing {
        uint64_t clock = 0;       // the clocks taken so far
        uint64_t ie = 0;          // the integer execute stage free
        uint64_t iwa = 0;         // the integer writeback stage free
        uint64_t next = 0;        // the instruction stream's next IE, after a redirect
        uint64_t lastBe = 0;      // the last branch's BE cycle
        uint64_t unresolved = 0;  // the predicted branch's resolution
        uint64_t fpu = 0;         // the fpu's execute stage free
        uint64_t fpscr = 0;       // the fpscr written by the iu
        uint64_t lr = 0, ctr = 0;
        // the gprs, an always-0 slot, a write-only slot, and the xer
        std::array<uint64_t, 35> gpr{};
        std::array<uint64_t, 32> fpr{};
        std::array<uint64_t, 9> crForBranch{}, crForIu{};  // the fields, then one never read
        // the last three dispatches' id cycles since a redirect, newest first
        uint64_t id1 = 0, id2 = 0, id3 = 0;
        std::array<uint64_t, 3> fpDone{};  // the last three fp instructions' completions
        unsigned fpNext = 0;
        enum class Kind : uint8_t { Other, Branch, Synced, Trap, SlowMtspr } kind = Kind::Other;
        Kind before = Kind::Other;
        bool linked = false, backward = false;
        uint8_t branchForm = 0, bo = 0, bi = 0;
    } timing_;
    // the emulator's own: each word's timing decoded once, for the common forms
    struct TimingOp {
        uint32_t word = 0;
        uint8_t form = 0;  // 0: through the full decode
        uint8_t cycles = 0, iwa = 0, use = 0, s1 = 0, s2 = 0, s3 = 0, dst = 0, update = 0, xer = 0, field = 0;
        uint8_t bytes = 0, base = 0, index = 0, flags = 0;
        int16_t displacement = 0;
    };
    // the emulator's own: decodes by physical sector, checked against the fetched word
    struct DecodedSector {
        uint32_t base = 1;  // the sector's physical address; 1 matches none
        uint16_t line = 0;  // its index in cache_
        std::array<TimingOp, kCacheSectorBytes / 4> ops{};
    };
    static constexpr unsigned kDecodedSectors = 1024;
    std::array<DecodedSector, kDecodedSectors> decoded_{};
    const TimingOp* fetchedOp_ = nullptr;  // the decode of the word fetch() returned
    static TimingOp describeTiming(uint32_t w);
    void timeInstruction(const TimingOp& op);
    void timeSlowly(uint32_t w);
    void timeBranch(bool taken);
    void timeException();
    uint64_t issueInteger(uint64_t ready, unsigned ieCycles, unsigned iwaCycles = 0);
    uint64_t issueFloat(uint64_t ready, unsigned cycles, bool rc);
    void synchronize(unsigned ieCycles, unsigned iwaCycles, unsigned refetch);
    uint64_t drained() const;
    void dispatched(uint64_t idCycle);
    void redirected();

    uint64_t instructions_ = 0;
    uint64_t stepClock_ = 0, stepsThisRun_ = 0;
    bool boardTouched_ = false;

    // --- idle passes (ppc601_idle.cpp; the emulator's own) ---
    enum class IdlePhase : uint8_t { Waiting, Seeking, Recording };
    // a head is tried after this many steps, doubled while none proves
    static constexpr unsigned kIdleFirstWait = 4096, kIdleLongestWait = 1u << 20;
    static constexpr unsigned kIdlePassLimit = 20000;  // a longer pass is not an idle loop's
    static constexpr unsigned kIdleTries = 3, kIdleFruitless = 8;
    struct Idle {
        IdlePhase phase = IdlePhase::Waiting;
        unsigned countdown = kIdleFirstWait, wait = kIdleFirstWait, stride = 1;
        uint32_t head = 0;
        unsigned tries = 0, fruitless = 0;
        uint64_t steps = 0, startClock = 0, startInstructions = 0, repeated = 0;
        uint32_t cacheChanges = 0, tlbWrites = 0;
        bool cacheWritten = false;  // a store changed a cached byte or a sector's state
        // the pass comes back to image, so it repeats
        bool proven = false;
        uint64_t passClocks = 0, passSteps = 0, passInstructions = 0;
        std::vector<uint8_t> image, scratch;
    } idle_;
    bool idleOn_ = true;
    uint32_t tlbWrites_ = 0;  // utlb entries written or invalidated
    bool idleRecording() const { return idle_.phase == IdlePhase::Recording || idle_.proven; }
    void idleImage(std::vector<uint8_t>& image) const;
    void idleBegin();
    void idleGiveUp();
    void idleRunBegins();
    void idleLook(uint64_t count, uint64_t untilCycles);
    void idleRepeat(uint64_t n);
    std::function<void(uint32_t, uint32_t)> trace_;
    std::function<void(uint32_t, uint32_t, uint32_t)> exceptionTrace_;
};

}  // namespace happymac
