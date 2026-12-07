// ppc601_idle.cpp - an idle loop's passes repeated without running them
// references: PowerPC 601 RISC Microprocessor User's Manual, ch. 4 (the cache), 6 (the utlb), 7 (timing)

// a pass that touched nothing outside the 601 and came back to its start repeats exactly

#include "happymac/cpu/ppc/ppc601.hpp"

#include <algorithm>
#include <cstring>

namespace happymac {

namespace {

// values' bytes, one after another, into a buffer sized once
struct ImageWriter {
    std::vector<uint8_t>& image;
    size_t at = 0;
    template <class T>
    void operator()(const T& value) {
        if (at + sizeof value > image.size()) image.resize(std::max<size_t>(image.size() * 2, at + sizeof value));
        std::memcpy(image.data() + at, &value, sizeof value);
        at += sizeof value;
    }
};

// below this no pipeline clock can delay anything
uint64_t floorOf(uint64_t ie, uint64_t next) {
    const uint64_t low = std::min(ie, next);
    return low > 2 ? low - 2 : 0;
}

}  // namespace

// --- the state a pass must come back to ---

// no dec or rtc: they move only between batches
void Ppc601::idleImage(std::vector<uint8_t>& buffer) const {
    if (buffer.empty()) buffer.resize(4096);  // then the image's own size, which never changes
    ImageWriter append{buffer};
    append(r_);
    append(f_);
    const uint32_t words[] = {fpscr_, pc_,   nextPc_, word_,  cr_,   xer_,   lr_,   ctr_,        mq_,
                              msr_,   srr0_, srr1_,   dsisr_, dar_,  sdr1_,  ear_,  hid0_,       hid1_,
                              hid2_,  hid5_, hid15_,  accessWim_, lastPhysical_, reservationAddress_,
                              reservationPhysical_, uint32_t(state_)};
    append(words);
    append(sprg_);
    append(bat_);
    append(sr_);
    const uint8_t flags[] = {uint8_t(reserved_), uint8_t(decrementerRequest_), uint8_t(externalInterrupt_)};
    append(flags);
    append(lru_);
    append(utlbReplace_);
    // the pipeline, relative to its clock
    const Timing& t = timing_;
    const uint64_t low = floorOf(t.ie, t.next);
    auto relative = [&](uint64_t clock) { append(int64_t(clock - t.clock)); };
    auto late = [&](uint64_t clock) { append(int64_t(std::max(clock, low) - t.clock)); };
    relative(t.ie);
    relative(t.next);
    for (uint64_t c : {t.iwa, t.lastBe, t.unresolved, t.fpu, t.fpscr, t.lr, t.ctr, t.id1, t.id2, t.id3}) late(c);
    for (uint64_t c : t.gpr) late(c);
    for (uint64_t c : t.fpr) late(c);
    for (uint64_t c : t.crForBranch) late(c);
    for (uint64_t c : t.crForIu) late(c);
    for (uint64_t c : t.fpDone) late(c);
    const uint8_t kinds[] = {uint8_t(t.fpNext), uint8_t(t.kind), uint8_t(t.before), uint8_t(t.linked),
                             uint8_t(t.backward), t.branchForm, t.bo, t.bi};
    append(kinds);
    buffer.resize(append.at);
}

// --- finding and proving a pass ---

void Ppc601::idleBegin() {
    idle_.phase = IdlePhase::Recording;
    idle_.proven = false;
    idle_.steps = 0;
    idle_.startClock = timing_.clock;
    idle_.startInstructions = instructions_;
    idle_.cacheChanges = cacheChanges_;
    idle_.tlbWrites = tlbWrites_;
    idle_.cacheWritten = false;
    idleImage(idle_.image);
}

void Ppc601::idleGiveUp() {
    idle_.phase = IdlePhase::Waiting;
    idle_.proven = false;
    idle_.countdown = idle_.wait;
    idle_.stride = 1;
    idle_.wait = std::min(idle_.wait * 2u, kIdleLongestWait);
}

void Ppc601::idleRunBegins() {
    // seek the head again; a pass cut every batch is not idle
    if (idle_.phase == IdlePhase::Waiting) return;
    idle_.countdown = idle_.stride = 1;
    if (idle_.phase != IdlePhase::Recording) return;
    if (!idle_.proven && ++idle_.tries >= kIdleTries) {
        idleGiveUp();
        return;
    }
    idle_.phase = IdlePhase::Seeking;
    idle_.steps = 0;
}

void Ppc601::idleLook(uint64_t count, uint64_t untilCycles) {
    const unsigned ran = idle_.stride;
    idle_.countdown = idle_.stride = 1;
    if (trace_ || exceptionTrace_) {  // an instrument sees every instruction
        idleGiveUp();
        return;
    }
    if (idle_.phase == IdlePhase::Waiting) {
        // the instruction about to run is the head to try
        idle_.head = pc_;
        idle_.tries = 0;
        idle_.fruitless = 0;
        idleBegin();
        return;
    }
    idle_.steps += ran;
    if (idle_.steps > kIdlePassLimit) {
        idleGiveUp();
        return;
    }
    if (pc_ != idle_.head) return;
    if (idle_.phase == IdlePhase::Seeking && !idle_.proven) {
        idleBegin();
        return;
    }
    // whole passes whose last instruction still ends before the batch's end, within the budget
    auto fits = [&](uint64_t clocks, uint64_t steps) -> uint64_t {
        if (untilCycles <= timing_.clock || count <= stepsThisRun_ + 1) return 0;
        return std::min((untilCycles - timing_.clock - 1) / clocks, (count - stepsThisRun_ - 1) / steps);
    };
    if (idle_.proven && fits(idle_.passClocks, idle_.passSteps) == 0) {
        // no room for a pass: the state is checked where one fits
        idle_.phase = IdlePhase::Recording;
        idle_.steps = 0;
        if (idle_.passSteps > 1) idle_.countdown = idle_.stride = unsigned(idle_.passSteps);
        return;
    }
    idleImage(idle_.scratch);
    const bool same = idle_.scratch == idle_.image && !idle_.cacheWritten && idle_.cacheChanges == cacheChanges_ &&
                      idle_.tlbWrites == tlbWrites_;
    if (!idle_.proven) {
        if (!same || timing_.clock <= idle_.startClock) {
            // the first pass may settle something; the head gets a few
            if (++idle_.tries >= kIdleTries) {
                idleGiveUp();
                return;
            }
            idleBegin();
            return;
        }
        idle_.proven = true;
        idle_.passClocks = timing_.clock - idle_.startClock;
        idle_.passSteps = idle_.steps;
        idle_.passInstructions = instructions_ - idle_.startInstructions;
    } else if (!same) {
        idle_.tries = 0;
        idleBegin();  // left the proven state; this may be a new one
        return;
    }
    idle_.phase = IdlePhase::Recording;
    idle_.tries = 0;
    idle_.steps = 0;
    const uint64_t n = fits(idle_.passClocks, idle_.passSteps);
    if (n) {
        idleRepeat(n);
        idle_.fruitless = 0;
        idle_.wait = kIdleFirstWait;
    } else {
        // too short a window to repeat any, too often: look less
        if (++idle_.fruitless >= kIdleFruitless) {
            idleGiveUp();
            return;
        }
    }
    // the next head is a pass away
    if (idle_.passSteps > 1) idle_.countdown = idle_.stride = unsigned(idle_.passSteps);
}

// n passes like the proven one: every clock the pipeline still waits on moves n passes on
void Ppc601::idleRepeat(uint64_t n) {
    Timing& t = timing_;
    const uint64_t low = floorOf(t.ie, t.next);
    const uint64_t by = n * idle_.passClocks;
    auto shift = [&](uint64_t& c) {
        if (c > low) c += by;
    };
    shift(t.ie);
    shift(t.next);
    for (uint64_t* c : {&t.iwa, &t.lastBe, &t.unresolved, &t.fpu, &t.fpscr, &t.lr, &t.ctr, &t.id1, &t.id2, &t.id3})
        shift(*c);
    for (uint64_t& c : t.gpr) shift(c);
    for (uint64_t& c : t.fpr) shift(c);
    for (uint64_t& c : t.crForBranch) shift(c);
    for (uint64_t& c : t.crForIu) shift(c);
    for (uint64_t& c : t.fpDone) shift(c);
    t.clock += by;
    instructions_ += n * idle_.passInstructions;
    stepsThisRun_ += n * idle_.passSteps;
    stepClock_ = t.clock;
    idle_.repeated += n * idle_.passSteps;
}

}  // namespace happymac
