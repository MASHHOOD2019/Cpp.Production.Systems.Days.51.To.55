#pragma once

// Day 55: Industrial alarm manager (header-only, C++17).
//
// A small deterministic alarm engine in the spirit of ISA-18.2:
// deadband (hysteresis), on-delay and off-delay, priority ordering,
// operator shelving with automatic expiry, flood suppression by rate
// limit, acknowledgement states, and a NaN / bad-quality fail-safe.
//
// Time is supplied by the caller as seconds (double). The engine never
// reads a wall clock, so behaviour is fully reproducible in tests and
// the same code can sit behind a PLC scan, a SCADA poll, or a replay
// of historian data.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace alarm {

enum class Priority { Low = 0, Medium = 1, High = 2, Critical = 3 };
enum class Direction { High, Low };

// ISA-18.2 style states. Shelving is an overlay flag, not a state here,
// because the underlying condition keeps being evaluated while shelved
// and must be correct the moment the shelf expires.
enum class State { Normal, UnackActive, AckActive, RtnUnack };

inline const char* toString(Priority p) {
    switch (p) {
        case Priority::Low: return "low";
        case Priority::Medium: return "medium";
        case Priority::High: return "high";
        case Priority::Critical: return "critical";
    }
    return "unknown";
}

inline const char* toString(State s) {
    switch (s) {
        case State::Normal: return "normal";
        case State::UnackActive: return "unack-active";
        case State::AckActive: return "ack-active";
        case State::RtnUnack: return "rtn-unack";
    }
    return "unknown";
}

struct AlarmConfig {
    std::string id;
    double setpoint = 0.0;
    double deadband = 0.0;      // hysteresis band, same units as value
    Direction direction = Direction::High;
    Priority priority = Priority::Low;
    double onDelaySec = 0.0;    // condition must persist this long to trip
    double offDelaySec = 0.0;   // clear must persist this long to return
};

inline bool validConfig(const AlarmConfig& c) {
    return !c.id.empty() && std::isfinite(c.setpoint) &&
           std::isfinite(c.deadband) && c.deadband >= 0.0 &&
           std::isfinite(c.onDelaySec) && c.onDelaySec >= 0.0 &&
           std::isfinite(c.offDelaySec) && c.offDelaySec >= 0.0;
}

class Alarm {
public:
    explicit Alarm(AlarmConfig config) : config_(std::move(config)) {}

    const std::string& id() const { return config_.id; }
    Priority priority() const { return config_.priority; }
    State state() const { return state_; }
    bool badQuality() const { return badQuality_; }
    bool floodSuppressed() const { return floodSuppressed_; }

    bool active() const {
        return state_ == State::UnackActive || state_ == State::AckActive;
    }
    bool acknowledged() const { return state_ == State::AckActive; }
    bool needsAck() const {
        return state_ == State::UnackActive || state_ == State::RtnUnack;
    }

    bool shelved(double now) const {
        return shelved_ && now < shelvedUntil_;
    }

    // What the operator actually sees/hears right now.
    bool annunciated(double now) const {
        return active() && !shelved(now) && !floodSuppressed_;
    }

    // Shelve for a bounded time. Returns false on a non-positive or
    // non-finite duration: shelving must always expire, never be forever.
    bool shelve(double durationSec, double now) {
        if (!std::isfinite(durationSec) || durationSec <= 0.0 ||
            !std::isfinite(now)) {
            return false;
        }
        shelved_ = true;
        shelvedUntil_ = now + durationSec;
        return true;
    }

    void unshelve() { shelved_ = false; }

    // Acknowledge. Active alarm stays active but acked; a returned-to-
    // normal alarm goes fully normal. Acking a normal alarm is a no-op.
    bool acknowledge() {
        if (state_ == State::UnackActive) {
            state_ = State::AckActive;
            return true;
        }
        if (state_ == State::RtnUnack) {
            state_ = State::Normal;
            return true;
        }
        return false;
    }

    // Feed one sample. Returns true only on the scan where the alarm
    // newly becomes active (the annunciation edge), so the manager can
    // apply flood rate limiting to exactly that edge.
    bool update(double value, double now) {
        if (!std::isfinite(now)) {
            return false;
        }
        expireShelf(now);

        // Fail-safe: a non-finite reading (NaN or infinity) is bad
        // quality. Never treat it as "back to normal" - raise the alarm
        // immediately, bypassing the on-delay, until a finite in-range
        // value proves the loop is healthy again.
        if (!std::isfinite(value)) {
            badQuality_ = true;
            pendingTrip_ = false;
            pendingClear_ = false;
            condition_ = true;
            return trip();
        }
        badQuality_ = false;

        const bool raw = rawCondition(value);
        if (raw) {
            pendingClear_ = false;
            if (active()) {
                condition_ = true;
                return false;
            }
            if (!pendingTrip_) {
                pendingTrip_ = true;
                pendingSince_ = now;
            }
            if (now - pendingSince_ >= config_.onDelaySec) {
                pendingTrip_ = false;
                condition_ = true;
                return trip();
            }
            return false;
        }

        // Value is inside the deadband-clear zone.
        pendingTrip_ = false;
        if (!active()) {
            condition_ = false;
            pendingClear_ = false;
            return false;
        }
        if (!pendingClear_) {
            pendingClear_ = true;
            pendingSince_ = now;
        }
        if (now - pendingSince_ >= config_.offDelaySec) {
            pendingClear_ = false;
            condition_ = false;
            clear();
        }
        return false;
    }

    void setFloodSuppressed(bool suppressed) {
        floodSuppressed_ = suppressed;
    }

private:
    // Deadband logic: trip at the setpoint, clear only after moving
    // back past setpoint minus/plus deadband. Inside the band the
    // previous condition is held, which is what stops chattering.
    bool rawCondition(double value) const {
        if (config_.direction == Direction::High) {
            if (value >= config_.setpoint) return true;
            if (value < config_.setpoint - config_.deadband) return false;
            return condition_;
        }
        if (value <= config_.setpoint) return true;
        if (value > config_.setpoint + config_.deadband) return false;
        return condition_;
    }

    bool trip() {
        if (active()) {
            return false;
        }
        // Re-trip from RtnUnack or Normal always needs a fresh ack.
        state_ = State::UnackActive;
        floodSuppressed_ = false;
        return true;
    }

    void clear() {
        floodSuppressed_ = false;
        if (state_ == State::AckActive) {
            state_ = State::Normal;
        } else if (state_ == State::UnackActive) {
            state_ = State::RtnUnack;
        }
    }

    void expireShelf(double now) {
        if (shelved_ && now >= shelvedUntil_) {
            shelved_ = false;
        }
    }

    AlarmConfig config_;
    State state_ = State::Normal;
    bool condition_ = false;
    bool badQuality_ = false;
    bool floodSuppressed_ = false;
    bool pendingTrip_ = false;
    bool pendingClear_ = false;
    double pendingSince_ = 0.0;
    bool shelved_ = false;
    double shelvedUntil_ = 0.0;
};

struct FloodConfig {
    // ISA-18.2 calls more than 10 alarms in 10 minutes a flood. The
    // defaults match that line; sites tune them in the philosophy.
    std::size_t maxAnnunciations = 10;
    double windowSec = 600.0;
};

class AlarmManager {
public:
    explicit AlarmManager(FloodConfig flood = FloodConfig{})
        : flood_(flood) {}

    bool addAlarm(const AlarmConfig& config) {
        if (!validConfig(config) || alarms_.count(config.id) != 0) {
            return false;
        }
        order_.push_back(config.id);
        alarms_.emplace(config.id, Alarm(config));
        return true;
    }

    // Returns false for an unknown id. Flood suppression is decided on
    // the annunciation edge: once the window is full, new low/medium
    // alarms still become active and are recorded, but are not
    // annunciated. High and critical alarms always annunciate, because
    // suppressing the most serious alarm to save the rate is backwards.
    bool update(const std::string& id, double value, double now) {
        Alarm* a = find(id);
        if (a == nullptr || !std::isfinite(now)) {
            return false;
        }
        const bool edge = a->update(value, now);
        if (edge && !a->shelved(now)) {
            pruneWindow(now);
            const bool serious = a->priority() == Priority::High ||
                                 a->priority() == Priority::Critical;
            if (!serious && annunciations_.size() >= flood_.maxAnnunciations) {
                a->setFloodSuppressed(true);
                ++suppressedCount_;
            } else {
                annunciations_.push_back(now);
                ++annunciatedCount_;
            }
        }
        return true;
    }

    bool acknowledge(const std::string& id) {
        Alarm* a = find(id);
        return a != nullptr && a->acknowledge();
    }

    bool shelve(const std::string& id, double durationSec, double now) {
        Alarm* a = find(id);
        return a != nullptr && a->shelve(durationSec, now);
    }

    bool unshelve(const std::string& id) {
        Alarm* a = find(id);
        if (a == nullptr) return false;
        a->unshelve();
        return true;
    }

    const Alarm* get(const std::string& id) const {
        const auto it = alarms_.find(id);
        return it == alarms_.end() ? nullptr : &it->second;
    }

    // Active alarms, highest priority first, id as a stable tie-break.
    std::vector<const Alarm*> activeAlarms() const {
        std::vector<const Alarm*> out;
        for (const std::string& id : order_) {
            const Alarm& a = alarms_.at(id);
            if (a.active()) out.push_back(&a);
        }
        std::sort(out.begin(), out.end(),
                  [](const Alarm* lhs, const Alarm* rhs) {
                      if (lhs->priority() != rhs->priority()) {
                          return lhs->priority() > rhs->priority();
                      }
                      return lhs->id() < rhs->id();
                  });
        return out;
    }

    std::size_t annunciatedCount() const { return annunciatedCount_; }
    std::size_t suppressedCount() const { return suppressedCount_; }
    std::size_t size() const { return alarms_.size(); }

private:
    Alarm* find(const std::string& id) {
        const auto it = alarms_.find(id);
        return it == alarms_.end() ? nullptr : &it->second;
    }

    void pruneWindow(double now) {
        while (!annunciations_.empty() &&
               now - annunciations_.front() >= flood_.windowSec) {
            annunciations_.pop_front();
        }
    }

    FloodConfig flood_;
    std::unordered_map<std::string, Alarm> alarms_;
    std::vector<std::string> order_;
    std::deque<double> annunciations_;
    std::size_t annunciatedCount_ = 0;
    std::size_t suppressedCount_ = 0;
};

}  // namespace alarm
