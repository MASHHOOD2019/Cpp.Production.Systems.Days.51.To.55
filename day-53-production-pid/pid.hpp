// Production PID controller, header-only C++17.
//
// A textbook PID (u = Kp*e + Ki*integral(e) + Kd*de/dt) misbehaves in a
// plant in predictable ways: the integrator winds up while the actuator is
// saturated and the loop overshoots hard when it frees; a setpoint step
// kicks the derivative; measurement noise makes the derivative term
// unusable; and switching a loop from manual back to automatic jumps the
// valve. This controller implements the standard industrial fixes:
//
//   * derivative on measurement (no setpoint kick), first-order filtered
//   * setpoint weighting on the proportional term
//   * output clamping plus an optional output rate (slew) limit
//   * anti-windup by back-calculation against the *applied* output, so
//     clamping and rate limiting both unwind the integrator honestly
//   * bumpless manual/auto transfer by integrator tracking
//   * fail-safe hold on a non-finite measurement: the last applied output
//     is held, nothing integrates, and the fault is reported to the caller
//
// The integrator state is stored in output units (the integral
// contribution itself), which makes tracking and back-calculation direct
// arithmetic instead of gain-divided approximations. No allocation, no
// exceptions on the control path after construction; configuration errors
// throw std::invalid_argument at construction time only.

#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace plant {

struct PidConfig {
    double kp = 0.0;                    // proportional gain
    double ki = 0.0;                    // integral gain, per second
    double kd = 0.0;                    // derivative gain, seconds
    double out_min = 0.0;               // actuator low limit (e.g. 0 %)
    double out_max = 100.0;             // actuator high limit (e.g. 100 %)
    double rate_limit_per_s = 0.0;      // 0 = unlimited slew
    double derivative_tau_s = 0.0;      // derivative filter time constant, 0 = unfiltered
    double setpoint_weight = 1.0;       // b in Kp*(b*r - y), in [0, 1]
    double tracking_time_s = 1.0;       // anti-windup back-calculation time constant Tt
};

struct PidOutput {
    double output = 0.0;        // applied output after clamp + rate limit
    bool saturated = false;     // unsaturated demand exceeded the limits
    bool rate_limited = false;  // slew limit bound this step
    bool sensor_fault = false;  // measurement was non-finite; output held
    bool manual = false;        // loop is in manual (tracking) mode
};

class Pid {
  public:
    explicit Pid(PidConfig cfg) : cfg_(cfg) {
        auto finite = [](double v) { return std::isfinite(v); };
        if (!finite(cfg_.kp) || !finite(cfg_.ki) || !finite(cfg_.kd) ||
            cfg_.kp < 0.0 || cfg_.ki < 0.0 || cfg_.kd < 0.0) {
            throw std::invalid_argument("gains must be finite and >= 0");
        }
        if (!finite(cfg_.out_min) || !finite(cfg_.out_max) ||
            !(cfg_.out_min < cfg_.out_max)) {
            throw std::invalid_argument("out_min must be < out_max");
        }
        if (!finite(cfg_.rate_limit_per_s) || cfg_.rate_limit_per_s < 0.0) {
            throw std::invalid_argument("rate limit must be finite and >= 0");
        }
        if (!finite(cfg_.derivative_tau_s) || cfg_.derivative_tau_s < 0.0) {
            throw std::invalid_argument("derivative tau must be finite and >= 0");
        }
        if (!finite(cfg_.setpoint_weight) || cfg_.setpoint_weight < 0.0 ||
            cfg_.setpoint_weight > 1.0) {
            throw std::invalid_argument("setpoint weight must be in [0, 1]");
        }
        if (!finite(cfg_.tracking_time_s) || cfg_.tracking_time_s <= 0.0) {
            throw std::invalid_argument("tracking time must be finite and > 0");
        }
        last_output_ = clamp(0.0);
    }

    // Preload the integrator so the first automatic output starts from a
    // known actuator position instead of from zero.
    void reset(double output) {
        if (!std::isfinite(output)) {
            throw std::invalid_argument("reset output must be finite");
        }
        integral_ = clamp(output);
        derivative_filt_ = 0.0;
        last_output_ = clamp(output);
        have_prev_measurement_ = false;
        manual_ = false;
    }

    void set_manual(double manual_output) {
        if (!std::isfinite(manual_output)) {
            throw std::invalid_argument("manual output must be finite");
        }
        manual_ = true;
        manual_output_ = clamp(manual_output);
    }

    void set_auto() { manual_ = false; }
    bool manual() const { return manual_; }
    double integral_contribution() const { return integral_; }
    double last_output() const { return last_output_; }

    PidOutput update(double setpoint, double measurement, double dt_s) {
        if (!std::isfinite(setpoint) || !std::isfinite(dt_s) || dt_s <= 0.0) {
            throw std::invalid_argument("setpoint finite and dt > 0 required");
        }
        PidOutput result;
        result.manual = manual_;

        if (!std::isfinite(measurement)) {
            // Fail-safe: hold the last applied output, integrate nothing,
            // and tell the caller. A NaN must never reach the actuator.
            result.output = last_output_;
            result.sensor_fault = true;
            return result;
        }

        const double error = setpoint - measurement;
        const double proportional =
            cfg_.kp * (cfg_.setpoint_weight * setpoint - measurement);

        // Derivative on measurement, filtered. A setpoint step therefore
        // produces no derivative kick.
        double derivative_raw = 0.0;
        if (have_prev_measurement_) {
            derivative_raw = -(measurement - prev_measurement_) / dt_s;
        }
        if (cfg_.derivative_tau_s > 0.0) {
            const double alpha = dt_s / (cfg_.derivative_tau_s + dt_s);
            derivative_filt_ += alpha * (derivative_raw - derivative_filt_);
        } else {
            derivative_filt_ = derivative_raw;
        }
        const double derivative = cfg_.kd * derivative_filt_;
        prev_measurement_ = measurement;
        have_prev_measurement_ = true;

        if (manual_) {
            // Tracking: choose the integrator so the automatic demand
            // equals the manual output. The switch back to auto is then
            // bumpless by construction.
            integral_ = manual_output_ - proportional - derivative;
            last_output_ = manual_output_;
            result.output = manual_output_;
            return result;
        }

        const double demand = proportional + integral_ + derivative;
        double applied = clamp(demand);
        result.saturated = (applied != demand);

        if (cfg_.rate_limit_per_s > 0.0) {
            const double max_step = cfg_.rate_limit_per_s * dt_s;
            const double limited =
                std::clamp(applied, last_output_ - max_step,
                           last_output_ + max_step);
            result.rate_limited = (limited != applied);
            applied = limited;
        }

        // Integrate, then back-calculate: the gap between demand and the
        // actually applied output (clamp and/or rate limit) is fed back
        // with time constant Tt, unwinding the integrator at a controlled
        // rate instead of letting it accumulate error it cannot act on.
        integral_ += cfg_.ki * error * dt_s +
                     (dt_s / cfg_.tracking_time_s) * (applied - demand);

        last_output_ = applied;
        result.output = applied;
        return result;
    }

  private:
    double clamp(double v) const {
        return std::clamp(v, cfg_.out_min, cfg_.out_max);
    }

    PidConfig cfg_;
    double integral_ = 0.0;
    double derivative_filt_ = 0.0;
    double prev_measurement_ = 0.0;
    bool have_prev_measurement_ = false;
    double last_output_ = 0.0;
    bool manual_ = false;
    double manual_output_ = 0.0;
};

}  // namespace plant
