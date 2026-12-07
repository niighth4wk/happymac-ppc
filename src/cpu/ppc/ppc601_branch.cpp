// ppc601_branch.cpp - the 601's branch, condition register and system-linkage instructions
// references: PowerPC 601 RISC Microprocessor User's Manual, 3.6 and ch. 10 (bcx, bclrx, bcctrx, crand..., rfi)

#include "happymac/cpu/ppc/ppc601.hpp"

#include "ppc601_internal.hpp"

namespace happymac {

using namespace ppc;

namespace {
// BO bits, IBM numbering within the five-bit field (601UM table 3-25)
constexpr unsigned kBoIgnoreCondition = 0x10;  // BO[0]
constexpr unsigned kBoConditionTrue = 0x08;    // BO[1]
constexpr unsigned kBoKeepCtr = 0x04;          // BO[2]
constexpr unsigned kBoCtrZero = 0x02;          // BO[3]
}  // namespace

// decrement ctr if asked, then test it and the cr bit (601UM bcx)
bool Ppc601::conditionPasses(unsigned bo, unsigned bi) {
    bool ctrOk = true;
    if (!(bo & kBoKeepCtr)) {
        --ctr_;
        ctrOk = (ctr_ != 0) != ((bo & kBoCtrZero) != 0);
    }
    const bool crBit = ((cr_ >> (31 - bi)) & 1u) != 0;
    const bool condOk = (bo & kBoIgnoreCondition) || crBit == ((bo & kBoConditionTrue) != 0);
    return ctrOk && condOk;
}

void Ppc601::branchConditional(uint32_t w, uint32_t target) {
    const bool taken = conditionPasses(rD(w), rA(w));
    if (lk(w)) lr_ = pc_ + 4;
    if (taken) nextPc_ = target;
}

// --- opcode 19 ---

void Ppc601::executeGroup19(uint32_t w) {
    const unsigned xo = xo10(w);
    auto crBit = [this](unsigned b) { return (cr_ >> (31 - b)) & 1u; };
    auto crLogic = [&](uint32_t (*f)(uint32_t, uint32_t)) {
        const unsigned d = rD(w), a = rA(w), b = rB(w);
        const uint32_t v = f(crBit(a), crBit(b)) & 1u;
        cr_ = (cr_ & ~(1u << (31 - d))) | (v << (31 - d));
    };
    switch (xo) {
    case 0:  // mcrf
        setCrField(crfD(w), (cr_ >> (28 - 4 * crfS(w))) & 0xF);
        return;
    case 16: {  // bclr: the target is LR as it was before LK writes it
        const uint32_t target = lr_ & ~3u;
        branchConditional(w, target);
        return;
    }
    case 528: {  // bcctr
        const uint32_t target = ctr_ & ~3u;
        // BO[2]=0, an invalid form: the decremented ctr is tested, the
        // undecremented one is the target (601UM bcctrx)
        const bool taken = conditionPasses(rD(w), rA(w));
        if (lk(w)) lr_ = pc_ + 4;
        if (taken) nextPc_ = target;
        return;
    }
    case 33: crLogic([](uint32_t a, uint32_t b) { return ~(a | b); }); return;  // crnor
    case 129: crLogic([](uint32_t a, uint32_t b) { return a & ~b; }); return;   // crandc
    case 193: crLogic([](uint32_t a, uint32_t b) { return a ^ b; }); return;    // crxor
    case 225: crLogic([](uint32_t a, uint32_t b) { return ~(a & b); }); return; // crnand
    case 257: crLogic([](uint32_t a, uint32_t b) { return a & b; }); return;    // crand
    case 289: crLogic([](uint32_t a, uint32_t b) { return ~(a ^ b); }); return; // creqv
    case 417: crLogic([](uint32_t a, uint32_t b) { return a | ~b; }); return;   // crorc
    case 449: crLogic([](uint32_t a, uint32_t b) { return a | b; }); return;    // cror
    case 50:  // rfi: MSR[16-31] from SRR1, then fetch at SRR0[0-29]
        requireSupervisor();
        msr_ = (msr_ & 0xFFFF0000u) | (srr1_ & 0x0000FFFFu);
        msr_ &= msr601::kImplemented;
        forgetTranslations();
        nextPc_ = srr0_ & ~3u;
        checkFloatEnabledByMsr();
        return;
    case 150:  // isync: nothing is prefetched past it here
        return;
    default:
        illegal();
    }
}

}  // namespace happymac
