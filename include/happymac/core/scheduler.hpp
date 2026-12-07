// scheduler.hpp - the master clock and the event queue
// references: Guide to the Macintosh Family Hardware (clock rates)

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <new>
#include <numeric>
#include <stdexcept>
#include <algorithm>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "happymac/core/types.hpp"

namespace happymac {

// --- an event's action ---

// a move-only callable held inline: no allocation per event
// a capture larger than the buffer is held on the heap instead
class EventAction {
public:
    static constexpr size_t kInlineBytes = 48;

    EventAction() noexcept = default;

    template <class F, class = std::enable_if_t<
                           !std::is_same_v<std::decay_t<F>, EventAction>>>
    EventAction(F&& f) {  // NOLINT: implicit, as std::function
        using T = std::decay_t<F>;
        if constexpr (sizeof(T) <= kInlineBytes &&
                      alignof(T) <= alignof(std::max_align_t) &&
                      std::is_nothrow_move_constructible_v<T>) {
            ::new (static_cast<void*>(buffer_)) T(std::forward<F>(f));
            invoke_ = [](void* p) { (*static_cast<T*>(p))(); };
            manage_ = [](void* to, void* from) {
                T* source = static_cast<T*>(from);
                if (to) ::new (to) T(std::move(*source));
                source->~T();
            };
        } else {
            T* held = new T(std::forward<F>(f));
            ::new (static_cast<void*>(buffer_)) T*(held);
            invoke_ = [](void* p) { (**static_cast<T**>(p))(); };
            manage_ = [](void* to, void* from) {
                T* h = *static_cast<T**>(from);
                if (to) ::new (to) T*(h);
                else delete h;
            };
        }
    }

    EventAction(EventAction&& o) noexcept { take(o); }
    EventAction& operator=(EventAction&& o) noexcept {
        if (this != &o) { reset(); take(o); }
        return *this;
    }
    EventAction(const EventAction&) = delete;
    EventAction& operator=(const EventAction&) = delete;
    ~EventAction() { reset(); }

    void operator()() { invoke_(buffer_); }
    explicit operator bool() const { return invoke_ != nullptr; }

private:
    void take(EventAction& o) noexcept {
        if (!o.manage_) return;
        o.manage_(buffer_, o.buffer_);
        invoke_ = o.invoke_;
        manage_ = o.manage_;
        o.invoke_ = nullptr;
        o.manage_ = nullptr;
    }
    void reset() noexcept {
        if (manage_) manage_(nullptr, buffer_);
        invoke_ = nullptr;
        manage_ = nullptr;
    }

    alignas(std::max_align_t) unsigned char buffer_[kInlineBytes];
    void (*invoke_)(void*) = nullptr;
    void (*manage_)(void* to, void* from) = nullptr;
};

// exact clock rates in whole hertz
using Hertz = uint64_t;

namespace rate {
inline constexpr Hertz kCpu68000Plus = 7'833'600;  // Plus, SE (GMFH)
inline constexpr Hertz kDotClock     = 15'667'200;  ///< classic video (IM Vol III)
inline constexpr Hertz kCpu68030Fast = 15'667'200;  ///< SE/30, Mac II class (GMFH)
inline constexpr Hertz kScc          = 3'672'000;   ///< SCC (GMFH)
}  // namespace rate

// the master tick: the lcm of the machine's clocks; never rounded
class MasterClock {
public:
    // the result must be representable
    void addDomain(Hertz hz) {
        if (hz == 0) return;
        if (!master_) { master_ = hz; return; }
        Hertz next = 0;
        if (__builtin_mul_overflow(master_ / std::gcd(master_, hz), hz, &next))
            throw std::overflow_error("the master clock cannot hold every clock domain");
        master_ = next;
    }

    Hertz masterRate() const { return master_; }

    // master ticks per cycle at hz; exact
    Tick ticksPerCycle(Hertz hz) const { return master_ / hz; }

    bool divides(Hertz hz) const { return hz != 0 && master_ % hz == 0; }

private:
    Hertz master_ = 0;
};

// a monotonic event queue; time passes during stalls too
class Scheduler {
public:
    using Action = EventAction;
    using Handle = uint64_t;

    Tick now() const { return now_; }

    // name is a string literal: events move often
    Handle schedule(Tick when, Action action, const char* name = "") {
        return add(when, std::move(action), name, false);
    }

    Handle scheduleAfter(Tick delay, Action action, const char* name = "") {
        return schedule(now_ + delay, std::move(action), name);
    }

    // an event that only asks the host for input (a cable's socket): the
    // machine cannot tell it running later from the host answering later
    Handle scheduleHostPollAfter(Tick delay, Action action, const char* name = "") {
        return add(now_ + delay, std::move(action), name, true);
    }

    // cancel an event: found by a scan and marked
    void cancel(Handle h) {
        if (!h) return;
        for (Event& e : queue_)
            if (e.handle == h) { e.cancelled = true; return; }
    }

    // run the next event; false when empty
    bool step() {
        while (!queue_.empty()) {
            Event e = popTop();
            if (e.cancelled) continue;
            now_ = e.when;
            if (!e.hostPoll) ++eventsRun_;
            e.action();
            return true;
        }
        return false;
    }

    // run every event due by the deadline, never past it
    // cancelled events are dropped, not stepped over
    void runUntil(Tick deadline) {
        // nothing due, the usual case: kept small enough to inline
        if (queue_.empty() || queue_.front().when > deadline) {
            if (now_ < deadline) now_ = deadline;
            return;
        }
        runDue(deadline);
    }

    bool empty() const { return queue_.empty(); }

    // the earliest event's time, cancelled or not; the far future when none
    Tick nextEventTime() const {
        return queue_.empty() ? ~Tick(0) : queue_.front().when;
    }
    // the earliest live event that is not a host poll; the far future when none
    Tick nextMachineEventTime() const {
        Tick next = ~Tick(0);
        for (const Event& e : queue_)
            if (!e.cancelled && !e.hostPoll && e.when < next) next = e.when;
        return next;
    }
    // host polls due before `to` wait until then, in their order
    void deferHostPolls(Tick to) {
        bool moved = false;
        for (Event& e : queue_)
            if (e.hostPoll && e.when < to) { e.when = to; moved = true; }
        if (moved) std::make_heap(queue_.begin(), queue_.end());
    }
    // events run so far, for telling whether any ran; a host poll counts
    // only when it brought input
    unsigned long long eventsRun() const { return eventsRun_; }
    void noteHostInput() { ++eventsRun_; }

private:
    [[gnu::noinline]] void runDue(Tick deadline) {
        for (;;) {
            // a cancelled event cannot hold the head
            while (!queue_.empty() && queue_.front().cancelled)
                popTop();
            if (queue_.empty() || queue_.front().when > deadline) break;
            Event e = popTop();
            now_ = e.when;
            if (hook_) hook_(std::string(e.name));
            if (!e.hostPoll) ++eventsRun_;
            e.action();
        }
        if (now_ < deadline) now_ = deadline;
    }

public:

    // an instrument: each event's name as it runs
    void onEvent(std::function<void(const std::string&)> hook) { hook_ = std::move(hook); }

private:
    struct Event {
        Tick when;
        Handle handle;
        Action action;
        const char* name;
        bool cancelled = false;
        bool hostPoll = false;
        // ties break on handle, for determinism
        bool operator<(const Event& o) const {
            if (when != o.when) return when > o.when;
            return handle > o.handle;
        }
    };

    Handle add(Tick when, Action action, const char* name, bool hostPoll) {
        const Handle h = nextHandle_++;
        queue_.push_back(Event{when, h, std::move(action), name, false, hostPoll});
        std::push_heap(queue_.begin(), queue_.end());
        return h;
    }

    // the earliest event, moved out, not copied
    Event popTop() {
        std::pop_heap(queue_.begin(), queue_.end());
        Event e = std::move(queue_.back());
        queue_.pop_back();
        return e;
    }

    std::function<void(const std::string&)> hook_;
    // a binary heap, earliest at the front
    std::vector<Event> queue_;
    Tick now_ = 0;
    Handle nextHandle_ = 1;
    unsigned long long eventsRun_ = 0;
};

}  // namespace happymac
