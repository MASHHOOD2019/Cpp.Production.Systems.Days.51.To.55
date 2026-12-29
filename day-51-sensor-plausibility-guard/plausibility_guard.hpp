// plausibility_guard.hpp
// Safety-related sensor plausibility guard for a single analogue channel.
//
// Purpose: a raw sensor reading is never trusted directly by control or
// interlock logic. This guard validates every sample before it is released
// downstream and classifies its quality. It implements the checks that are
// standard in fail-safe instrumentation practice:
//   * finite check        - NaN / +/-inf are always rejected
//   * range check         - value must sit inside the configured span
//   * rate-of-change      - |dv/dt| above the physical limit is a spike
//   * spike confirmation  - a step change is only accepted after N
//                           consecutive samples agree at the new level
//   * stuck detection     - bit-identical values over a window mean a
//                           frozen transmitter / ADC, not a stable plant
//   * latched fault       - once Bad, the guard stays Bad until an explicit
//                           reset is requested AND enough healthy samples
//                           have been seen since; a single good sample
//                           never clears a fault on its own
//
// The guard is deterministic, allocation-free after construction, and has
// no dependency beyond the C++17 standard library. Timestamps are supplied
// by the caller (monotonic seconds) so behaviour is fully testable and no
// hidden clock is consulted.

#ifndef PLAUSIBILITY_GUARD_HPP
#define PLAUSIBILITY_GUARD_HPP

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace safety {

enum class Quality { Good, Suspect, Bad };

enum class Reason {
    None,
    NonFinite,
    OutOfRange,
    RateExceeded,       // spike candidate, awaiting confirmation
    StepConfirmed,      // informational: step accepted after confirmations
    StuckValue,
    LatchedFault,       // fault latched, healthy-sample count not yet met
    TimestampRegression,
};

struct Config {
    double range_low;               // inclusive lower bound of span
    double range_high;              // inclusive upper bound of span
    double max_rate_per_second;     // max plausible |dv/dt|
    std::size_t stuck_window;       // identical samples that mean "frozen"
    std::size_t spike_confirmations;// consecutive agreeing samples to accept a step
    double spike_agree_tolerance;   // samples within this band agree
    std::size_t healthy_samples_to_reset; // good samples required before reset works
};

struct Sample {
    double value;         // raw value as received
    double timestamp_s;   // monotonic seconds, caller supplied
};

struct Verdict {
    Quality quality;
    Reason reason;
    double released_value;  // value downstream logic may use (last good if rejected)
    bool has_released;      // false until the first accepted sample
};

class PlausibilityGuard {
public:
    explicit PlausibilityGuard(const Config& cfg) : cfg_(cfg) {
        if (!std::isfinite(cfg_.range_low) || !std::isfinite(cfg_.range_high)) {
            throw std::invalid_argument("range bounds must be finite");
        }
        if (!(cfg_.range_low < cfg_.range_high)) {
            throw std::invalid_argument("range_low must be < range_high");
        }
        if (!std::isfinite(cfg_.max_rate_per_second) ||
            cfg_.max_rate_per_second <= 0.0) {
            throw std::invalid_argument("max_rate_per_second must be > 0");
        }
        if (cfg_.stuck_window < 2) {
            throw std::invalid_argument("stuck_window must be >= 2");
        }
        if (cfg_.spike_confirmations < 1) {
            throw std::invalid_argument("spike_confirmations must be >= 1");
        }
        if (!std::isfinite(cfg_.spike_agree_tolerance) ||
            cfg_.spike_agree_tolerance < 0.0) {
            throw std::invalid_argument("spike_agree_tolerance must be >= 0");
        }
        if (cfg_.healthy_samples_to_reset < 1) {
            throw std::invalid_argument("healthy_samples_to_reset must be >= 1");
        }
    }

    Verdict submit(const Sample& s) {
        // Timestamp sanity: a regressing clock makes rate maths meaningless.
        if (have_last_ts_ && !(s.timestamp_s > last_ts_)) {
            latch(Reason::TimestampRegression);
            return verdict(Quality::Bad, Reason::TimestampRegression);
        }
        have_last_ts_ = true;
        last_ts_ = s.timestamp_s;

        if (!std::isfinite(s.value)) {
            latch(Reason::NonFinite);
            return verdict(Quality::Bad, Reason::NonFinite);
        }
        if (s.value < cfg_.range_low || s.value > cfg_.range_high) {
            latch(Reason::OutOfRange);
            return verdict(Quality::Bad, Reason::OutOfRange);
        }

        // Stuck detection runs on raw in-range values, before rate logic,
        // because a frozen transmitter produces perfectly "plausible" steps
        // of zero. Exact equality is intentional: real analogue channels
        // dither at least in the last bit; a frozen ADC does not.
        if (have_prev_raw_ && s.value == prev_raw_) {
            ++identical_run_;
        } else {
            identical_run_ = 1;
        }
        prev_raw_ = s.value;
        have_prev_raw_ = true;
        if (identical_run_ >= cfg_.stuck_window) {
            latch(Reason::StuckValue);
            return verdict(Quality::Bad, Reason::StuckValue);
        }

        // Rate check against the last accepted value.
        if (has_released_) {
            const double dt = s.timestamp_s - last_accepted_ts_;
            const double rate = std::fabs(s.value - released_) / dt;
            if (rate > cfg_.max_rate_per_second) {
                return handle_spike_candidate(s);
            }
        }

        // Ordinary in-range, plausible-rate sample.
        pending_count_ = 0;
        accept(s);
        return healthy_verdict(Reason::None);
    }

    // Explicit reset. Succeeds only while latched AND at least
    // healthy_samples_to_reset consecutive healthy samples have been seen
    // since the fault. Returns true when the latch cleared.
    bool request_reset() {
        if (!latched_) {
            return true;  // nothing to clear
        }
        if (healthy_since_fault_ >= cfg_.healthy_samples_to_reset) {
            latched_ = false;
            latch_reason_ = Reason::None;
            healthy_since_fault_ = 0;
            return true;
        }
        return false;
    }

    bool latched() const { return latched_; }
    Reason latch_reason() const { return latch_reason_; }
    std::size_t healthy_since_fault() const { return healthy_since_fault_; }

private:
    Verdict handle_spike_candidate(const Sample& s) {
        // A jump may be a genuine step (valve slammed, load shed) or a
        // glitch. Hold it as Suspect until enough consecutive samples agree
        // at the new level; only then release the new level.
        if (pending_count_ > 0 &&
            std::fabs(s.value - pending_value_) <= cfg_.spike_agree_tolerance) {
            ++pending_count_;
        } else {
            pending_value_ = s.value;
            pending_count_ = 1;
        }
        if (pending_count_ >= cfg_.spike_confirmations) {
            pending_count_ = 0;
            accept(s);
            return healthy_verdict(Reason::StepConfirmed);
        }
        // Not yet confirmed: downstream keeps the last good value.
        return verdict(Quality::Suspect, Reason::RateExceeded);
    }

    void accept(const Sample& s) {
        released_ = s.value;
        last_accepted_ts_ = s.timestamp_s;
        has_released_ = true;
    }

    // A sample that passed every check. While a fault is latched the
    // quality stays Bad (downstream must not resume on its own); the
    // sample only counts toward the reset precondition.
    Verdict healthy_verdict(Reason reason) {
        if (latched_) {
            ++healthy_since_fault_;
            return verdict(Quality::Bad, Reason::LatchedFault);
        }
        return verdict(Quality::Good, reason);
    }

    void latch(Reason reason) {
        latched_ = true;
        latch_reason_ = reason;
        healthy_since_fault_ = 0;
        pending_count_ = 0;
    }

    Verdict verdict(Quality q, Reason r) const {
        return Verdict{q, r, released_, has_released_};
    }

    Config cfg_;
    bool latched_ = false;
    Reason latch_reason_ = Reason::None;
    std::size_t healthy_since_fault_ = 0;

    bool has_released_ = false;
    double released_ = 0.0;
    double last_accepted_ts_ = 0.0;

    bool have_last_ts_ = false;
    double last_ts_ = 0.0;

    bool have_prev_raw_ = false;
    double prev_raw_ = 0.0;
    std::size_t identical_run_ = 0;

    double pending_value_ = 0.0;
    std::size_t pending_count_ = 0;
};

inline const char* to_string(Quality q) {
    switch (q) {
        case Quality::Good: return "Good";
        case Quality::Suspect: return "Suspect";
        case Quality::Bad: return "Bad";
    }
    return "?";
}

inline const char* to_string(Reason r) {
    switch (r) {
        case Reason::None: return "None";
        case Reason::NonFinite: return "NonFinite";
        case Reason::OutOfRange: return "OutOfRange";
        case Reason::RateExceeded: return "RateExceeded";
        case Reason::StepConfirmed: return "StepConfirmed";
        case Reason::StuckValue: return "StuckValue";
        case Reason::LatchedFault: return "LatchedFault";
        case Reason::TimestampRegression: return "TimestampRegression";
    }
    return "?";
}

}  // namespace safety

#endif  // PLAUSIBILITY_GUARD_HPP
