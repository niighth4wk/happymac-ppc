// signal.hpp - named hardware lines with drivers and observers
// references: Guide to the Macintosh Family Hardware ch. 3, 4

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace happymac {

// how several drivers on one line resolve
enum class Combine {
    // any driver asserting asserts the line
    WiredOr,
    // all drivers must assert
    WiredAnd,
    // one driver only; a second is a wiring error
    Exclusive,
};

// a named line; devices wire to each other, many observers
class Signal {
public:
    using Observer = std::function<void(bool)>;

    // idle: the level a pull resistor gives an undriven net
    Signal(std::string name, Combine combine, bool idle = false)
        : name_(std::move(name)), combine_(combine), idle_(idle), level_(idle) {}

    const std::string& name() const { return name_; }

    // a new driver, enabled and low
    int addDriver() {
        levels_.push_back(false);
        enabled_.push_back(true);
        return static_cast<int>(levels_.size()) - 1;
    }

    void observe(Observer o) { observers_.push_back(std::move(o)); }

    // drive, always enabled
    void drive(int driver, bool asserted) { driveTristate(driver, asserted, true); }

    // drive only while enabled; released means idle
    void driveTristate(int driver, bool asserted, bool enabled) {
        const size_t i = static_cast<size_t>(driver);
        levels_[i] = asserted;
        enabled_[i] = enabled;
        const bool now = resolve();
        if (now != level_) {
            level_ = now;
            for (auto& o : observers_) o(level_);
        }
    }

    bool level() const { return level_; }
    bool idleLevel() const { return idle_; }
    // fit the pull resistor after construction
    void setIdleLevel(bool idle) {
        idle_ = idle;
        const bool now = resolve();
        if (now != level_) {
            level_ = now;
            for (auto& o : observers_) o(level_);
        }
    }
    // a net with no pull resistor: undriven, it keeps the level it last had on its
    // own capacitance (over the microseconds a handshake leaves it released)
    void setUnterminated() { unterminated_ = true; }
    bool unterminated() const { return unterminated_; }
    // no driver holds the net
    bool floating() const {
        for (size_t i = 0; i < enabled_.size(); ++i) if (enabled_[i]) return false;
        return true;
    }
    size_t driverCount() const { return levels_.size(); }

private:
    bool resolve() const {
        if (unterminated_ && floating()) return level_;
        bool any = false;
        switch (combine_) {
            case Combine::WiredOr:
            case Combine::Exclusive:
                for (size_t i = 0; i < levels_.size(); ++i) {
                    if (!enabled_[i]) continue;
                    any = true;
                    if (levels_[i]) return true;
                }
                return any ? false : idle_;
            case Combine::WiredAnd:
                for (size_t i = 0; i < levels_.size(); ++i) {
                    if (!enabled_[i]) continue;
                    any = true;
                    if (!levels_[i]) return false;
                }
                return any ? true : idle_;
        }
        return idle_;
    }

    std::string name_;
    Combine combine_;
    bool idle_ = false;
    bool unterminated_ = false;
    std::vector<bool> levels_;
    std::vector<bool> enabled_;
    std::vector<Observer> observers_;
    bool level_ = false;
};

}  // namespace happymac
