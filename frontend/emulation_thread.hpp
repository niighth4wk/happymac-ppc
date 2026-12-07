// emulation_thread.hpp - the machine runs on its own thread
// references: none (host-side)

#pragma once

// one lock around the machine: the emulation thread holds it for a slice,
// the gui thread for every event but painting, so drawing and presenting a
// frame never wait for the machine, nor the machine for them

#include <QAbstractEventDispatcher>
#include <QApplication>
#include <QEvent>
#include <QThread>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

#include "happymac/core/log.hpp"

namespace {

class MachineLock {
public:
    static MachineLock& instance() {
        static MachineLock lock;
        return lock;
    }

    // --- the gui thread ---
    void guiAcquire() {
        if (held_) return;
        waiting_.fetch_add(1, std::memory_order_relaxed);
        mutex_.lock();
        waiting_.fetch_sub(1, std::memory_order_relaxed);
        held_ = true;
    }
    void guiRelease() {
        if (!held_) return;
        held_ = false;
        mutex_.unlock();
    }
    bool guiHeld() const { return held_; }
    // events being handled, nested ones included
    int depth = 0;
    // let go because the gui thread waited, inside an event; taken back on waking
    bool releasedToWait = false;

    // let go while waiting on the emulation thread itself
    struct Released {
        bool was = MachineLock::instance().held_;
        Released() { MachineLock::instance().guiRelease(); }
        ~Released() { if (was) MachineLock::instance().guiAcquire(); }
    };

    // --- the emulation thread ---
    bool guiWaiting() const { return waiting_.load(std::memory_order_relaxed) != 0; }
    std::mutex& mutex() { return mutex_; }

private:
    std::mutex mutex_;
    std::atomic<int> waiting_{0};
    bool held_ = false;  // the gui thread's own
};

// drawing and presenting touch only the window's copy of the frame
inline bool onlyPaints(QEvent::Type type) {
    return type == QEvent::Paint || type == QEvent::UpdateRequest ||
           type == QEvent::UpdateLater || type == QEvent::Expose;
}

// a widget with this property only queues its pointer moves
inline constexpr const char* kLockFreeMoves = "happymacLockFreeMoves";

inline bool lockFreeMove(QObject* receiver, QEvent::Type type) {
    return type == QEvent::MouseMove && receiver->property(kLockFreeMoves).toBool();
}

// pointer input as it arrives, taken by the emulation thread each frame
class PointerQueue {
public:
    struct Packet {
        int dx = 0, dy = 0;
        bool button = false;   ///< a button change, not a move
        bool down = false;
    };
    void move(int dx, int dy) {
        std::lock_guard<std::mutex> hold(mutex_);
        // moves in a row add up; a button change keeps its place
        if (!packets_.empty() && !packets_.back().button) {
            packets_.back().dx += dx;
            packets_.back().dy += dy;
        } else {
            packets_.push_back({dx, dy, false, false});
        }
    }
    void button(bool down) {
        std::lock_guard<std::mutex> hold(mutex_);
        packets_.push_back({0, 0, true, down});
    }
    std::vector<Packet> take() {
        std::lock_guard<std::mutex> hold(mutex_);
        std::vector<Packet> out;
        out.swap(packets_);
        return out;
    }
    void clear() { take(); }

private:
    std::mutex mutex_;
    std::vector<Packet> packets_;
};

// the application whose gui-thread events hold the machine lock
class LockingApplication : public QApplication {
public:
    using QApplication::QApplication;

    bool notify(QObject* receiver, QEvent* event) override {
        if (!locking_ || QThread::currentThread() != thread())
            return QApplication::notify(receiver, event);
        MachineLock& lock = MachineLock::instance();
        // an event lets go only of what it took
        const bool take = !onlyPaints(event->type()) &&
                          !lockFreeMove(receiver, event->type()) && !lock.guiHeld();
        if (take) lock.guiAcquire();
        ++lock.depth;
        const bool result = QApplication::notify(receiver, event);
        --lock.depth;
        if (take) lock.guiRelease();
        return result;
    }

    // from now on; the caller holds the lock until the gui thread next waits
    void lockMachine() {
        MachineLock::instance().guiAcquire();
        if (locking_) return;
        locking_ = true;
        // waiting for events, even in a dialog's loop: the machine may run
        auto* dispatcher = QAbstractEventDispatcher::instance(thread());
        connect(dispatcher, &QAbstractEventDispatcher::aboutToBlock, this, [] {
            MachineLock& lock = MachineLock::instance();
            if (!lock.guiHeld()) return;
            lock.guiRelease();
            lock.releasedToWait = lock.depth > 0;
        }, Qt::DirectConnection);
        // back inside the event that was waiting: it holds the lock again
        connect(dispatcher, &QAbstractEventDispatcher::awake, this, [] {
            MachineLock& lock = MachineLock::instance();
            if (!lock.releasedToWait) return;
            lock.releasedToWait = false;
            lock.guiAcquire();
        }, Qt::DirectConnection);
    }

private:
    bool locking_ = false;
};

// a native dialog (a file picker) runs its own loop, which qt never sees wait
// the machine runs meanwhile; the caller holds the lock again after
template <class Dialog>
auto whileMachineRuns(Dialog dialog) {
    MachineLock::Released released;
    return dialog();
}

// runs slices while running; a slice returns false when the machine is ahead
class EmulationThread {
public:
    explicit EmulationThread(std::function<bool()> slice) : slice_(std::move(slice)) {
        thread_ = std::thread([this] { loop(); });
    }
    ~EmulationThread() { quit(); }

    // set with the lock held: the next slice sees it
    void setRunning(bool on) { running_.store(on); }
    bool running() const { return running_.load(); }

    void quit() {
        if (!thread_.joinable()) return;
        quit_.store(true);
        MachineLock::Released released;
        thread_.join();
    }

private:
    void loop() {
#ifdef _WIN32
        // 1 ms sleeps while paced, not the 15.6 ms default tick
        timeBeginPeriod(1);
        // full speed: windows would put a busy worker on a hybrid
        // processor's efficiency cores, at about 0.6 of the speed
        THREAD_POWER_THROTTLING_STATE throttling{};
        throttling.Version = THREAD_POWER_THROTTLING_CURRENT_VERSION;
        throttling.ControlMask = THREAD_POWER_THROTTLING_EXECUTION_SPEED;
        throttling.StateMask = 0;
        // looked up: older windows and headers lack it
        using SetInformation = BOOL(WINAPI*)(HANDLE, THREAD_INFORMATION_CLASS, LPVOID, DWORD);
        if (HMODULE kernel = GetModuleHandleW(L"kernel32.dll"))
            if (auto set = reinterpret_cast<SetInformation>(
                    reinterpret_cast<void*>(GetProcAddress(kernel, "SetThreadInformation"))))
                set(GetCurrentThread(), ThreadPowerThrottling, &throttling, sizeof throttling);
#endif
        MachineLock& lock = MachineLock::instance();
        while (!quit_.load()) {
            if (!running_.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            // the gui thread first, so its events are never starved
            while (lock.guiWaiting() && !quit_.load()) std::this_thread::yield();
            bool busy = false;
            {
                std::lock_guard<std::mutex> hold(lock.mutex());
                if (quit_.load() || !running_.load()) continue;
                try {
                    busy = slice_();
                } catch (const std::exception& e) {
                    running_.store(false);
                    happymac::Log::info("machine", std::string("Stopped: ") + e.what());
                }
            }
            // ahead of the host clock: wait for it
            if (!busy) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
#ifdef _WIN32
        timeEndPeriod(1);
#endif
    }

    std::function<bool()> slice_;
    std::atomic<bool> running_{false};
    std::atomic<bool> quit_{false};
    std::thread thread_;
};

}  // namespace
