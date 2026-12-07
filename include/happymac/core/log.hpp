// log.hpp - the console log, which must not flood
// references: none

#pragma once

#include <chrono>
#include <functional>
#include <cstdio>
#include <string>

namespace happymac {

// one line per event: "[operation] action"
// debug off by default; repeats collapsed; a lines-per-second budget
// host-side only; never touches emulated state
class Log {
public:
    // lines per second before the rest is suppressed
    static constexpr unsigned kLinesPerSecond = 8;
    static constexpr unsigned kDebugLinesPerSecond = 30;

    static bool& debugEnabled() {
        static bool enabled = false;
        return enabled;
    }

    // seen every time; keep it to rare events
    static void info(const char* operation, const std::string& action) {
        writeLine(operation, action, false);
    }

    // only with --debug
    static void debug(const char* operation, const std::string& action) {
        if (!debugEnabled()) return;
        writeLine(operation, action, true);
    }

    // at most once per interval; one static per call site
    struct Throttle {
        std::chrono::steady_clock::time_point last{};
        bool ready(unsigned intervalMs) {
            const auto now = std::chrono::steady_clock::now();
            if (last.time_since_epoch().count() != 0 &&
                now - last < std::chrono::milliseconds(intervalMs))
                return false;
            last = now;
            return true;
        }
    };

    static void flush() { reportRepeats(); std::fflush(stdout); }

    // where finished lines go; tests replace it
    using Sink = std::function<void(const std::string&)>;
    static Sink& sink() {
        static Sink s = [](const std::string& line) {
            std::printf("%s\n", line.c_str());
            std::fflush(stdout);
        };
        return s;
    }

    // reset every counter, for tests
    static void resetForTest() {
        lastLine().clear();
        repeatCount() = 0;
        previousWasDebug() = false;
        previousShown() = false;
        budgetState() = BudgetState{};
    }

private:
    // not emit: qt defines it as a macro
    static void writeLine(const char* operation, const std::string& action,
                          bool isDebug) {
        // collapse a line identical to the one before
        std::string& previous = lastLine();
        std::string line = std::string("[") + operation + "] " + action;
        if (line == previous) {
            ++repeatCount();
            return;
        }
        reportRepeats();
        previous = line;
        previousWasDebug() = isDebug;

        previousShown() = withinBudget(isDebug);
        if (!previousShown()) return;
        sink()(line);
    }

    // a count is a line too: under the budget, and only for a line shown
    static void reportRepeats() {
        if (repeatCount() == 0) return;
        const unsigned n = repeatCount();
        repeatCount() = 0;
        if (!previousShown() || !withinBudget(previousWasDebug())) return;
        sink()(std::string("[log] Previous line repeated ") + std::to_string(n) +
               (n == 1 ? " more time" : " more times"));
    }

    // the budget: one notice on the first line over
    struct BudgetState {
        std::chrono::steady_clock::time_point windowStart{};
        unsigned written = 0;
        bool announced = false;
    };
    static BudgetState& budgetState() {
        static BudgetState state;
        return state;
    }

    static bool withinBudget(bool isDebug) {
        using namespace std::chrono;
        BudgetState& b = budgetState();

        const auto now = steady_clock::now();
        if (b.windowStart.time_since_epoch().count() == 0 ||
            now - b.windowStart >= seconds(1)) {
            b.windowStart = now;
            b.written = 0;
            b.announced = false;
        }

        const unsigned limit =
            (isDebug || debugEnabled()) ? kDebugLinesPerSecond : kLinesPerSecond;
        if (b.written < limit) {
            ++b.written;
            return true;
        }
        if (!b.announced) {
            b.announced = true;
            sink()(std::string("[log] Output limit of ") + std::to_string(limit) +
                   " lines per second reached; quiet until the next second");
        }
        return false;
    }

    static std::string& lastLine() {
        static std::string line;
        return line;
    }
    static unsigned& repeatCount() {
        static unsigned n = 0;
        return n;
    }
    static bool& previousWasDebug() {
        static bool debug = false;
        return debug;
    }
    static bool& previousShown() {
        static bool shown = false;
        return shown;
    }
};

}  // namespace happymac
