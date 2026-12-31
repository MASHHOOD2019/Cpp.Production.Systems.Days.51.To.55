// Tests for the production PID. Build and run:
//   g++ -std=c++17 -Wall -Wextra -Werror -pedantic test_pid.cpp -o test_pid
//   ./test_pid
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

#include "pid.hpp"

namespace {
int checks = 0;
int failures = 0;

void check(bool ok, const char* name) {
    ++checks;
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

bool near(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) <= eps;
}

plant::PidConfig base() {
    plant::PidConfig c;
    c.kp = 2.0;
    c.ki = 0.5;
    c.kd = 0.0;
    c.out_min = 0.0;
    c.out_max = 100.0;
    return c;
}
}  // namespace

int main() {
    // Proportional + integral arithmetic on a known step.
    {
        plant::Pid pid(base());
        pid.reset(0.0);
        // error 10, P = 20, I starts 0 -> demand 20.
        auto o = pid.update(10.0, 0.0, 1.0);
        check(near(o.output, 20.0), "P term on first step");
        // I += 0.5*10*1 = 5, demand = 20 + 5 = 25.
        o = pid.update(10.0, 0.0, 1.0);
        check(near(o.output, 25.0), "integral accumulates per second");
    }

    // Output clamping reports saturation.
    {
        plant::Pid pid(base());
        pid.reset(90.0);
        auto o = pid.update(1000.0, 0.0, 1.0);
        check(near(o.output, 100.0) && o.saturated, "clamp + saturated flag");
    }

    // Anti-windup: while saturated with a huge error, the integrator must
    // stay near the value that produces the limit, not run away. Without
    // back-calculation it would reach thousands and overshoot for minutes.
    {
        auto cfg = base();
        cfg.tracking_time_s = 0.5;
        plant::Pid pid(cfg);
        pid.reset(0.0);
        for (int i = 0; i < 200; ++i) pid.update(1000.0, 0.0, 0.1);
        check(pid.integral_contribution() < 150.0,
              "back-calculation bounds integrator while saturated");
        // Error removed: output should come off the limit promptly.
        auto o = pid.update(0.0, 0.0, 0.1);
        check(o.output < 100.0, "no windup hangover after saturation clears");
    }

    // Rate limit bounds the slew and reports itself.
    {
        auto cfg = base();
        cfg.rate_limit_per_s = 10.0;  // 10 %/s
        plant::Pid pid(cfg);
        pid.reset(0.0);
        auto o = pid.update(100.0, 0.0, 0.5);  // demand 200, step cap 5
        check(near(o.output, 5.0) && o.rate_limited, "rate limit caps step");
        o = pid.update(100.0, 0.0, 0.5);
        check(near(o.output, 10.0), "rate limit slews at configured rate");
    }

    // Derivative on measurement: a setpoint step gives no derivative kick,
    // a measurement move does.
    {
        auto cfg = base();
        cfg.kp = 0.0;
        cfg.ki = 0.0;
        cfg.kd = 3.0;
        plant::Pid pid(cfg);
        pid.reset(50.0);
        pid.update(0.0, 10.0, 1.0);            // establish prev measurement
        auto o = pid.update(50.0, 10.0, 1.0);  // setpoint step only
        check(near(o.output, 50.0), "no derivative kick on setpoint step");
        o = pid.update(50.0, 12.0, 1.0);  // measurement +2 -> D = -3*2
        check(near(o.output, 44.0), "derivative acts on measurement");
    }

    // Derivative filter attenuates a one-sample noise spike.
    {
        auto cfg = base();
        cfg.kp = 0.0;
        cfg.ki = 0.0;
        cfg.kd = 1.0;
        cfg.derivative_tau_s = 1.0;
        plant::Pid pid(cfg);
        pid.reset(50.0);
        pid.update(0.0, 10.0, 0.1);
        auto o = pid.update(0.0, 11.0, 0.1);  // raw d = -10, alpha ~ 0.091
        check(o.output > 48.0 && o.output < 50.0,
              "filtered derivative attenuates noise spike");
    }

    // Setpoint weighting softens the proportional response to a step.
    {
        auto cfg = base();
        cfg.ki = 0.0;
        cfg.setpoint_weight = 0.0;  // P on measurement only
        plant::Pid pid(cfg);
        pid.reset(0.0);
        auto o = pid.update(100.0, 30.0, 1.0);
        check(near(o.output, 0.0), "b=0 removes setpoint from P term");
    }

    // Bumpless transfer: manual at 42, switch to auto, output stays 42
    // for the same process state.
    {
        plant::Pid pid(base());
        pid.reset(0.0);
        pid.set_manual(42.0);
        auto o = pid.update(10.0, 5.0, 1.0);
        check(near(o.output, 42.0) && o.manual, "manual output held");
        pid.set_auto();
        o = pid.update(10.0, 5.0, 1.0);
        check(std::fabs(o.output - 42.0) < 3.0,
              "bumpless manual-to-auto transfer");
    }

    // Sensor fault: NaN measurement holds output, flags, integrates
    // nothing.
    {
        plant::Pid pid(base());
        pid.reset(30.0);
        pid.update(10.0, 5.0, 1.0);
        const double before = pid.integral_contribution();
        auto o = pid.update(10.0, std::numeric_limits<double>::quiet_NaN(),
                            1.0);
        check(o.sensor_fault && near(o.output, pid.last_output()),
              "NaN measurement holds last output");
        check(near(pid.integral_contribution(), before),
              "no integration during sensor fault");
    }

    // Closed-loop sanity: first-order plant y' = (u - y)/tau reaches the
    // setpoint without wild overshoot under saturation.
    {
        auto cfg = base();
        cfg.kp = 3.0;
        cfg.ki = 0.8;
        cfg.tracking_time_s = 0.7;
        plant::Pid pid(cfg);
        pid.reset(0.0);
        double y = 0.0;
        double peak = 0.0;
        const double dt = 0.05;
        for (int i = 0; i < 4000; ++i) {  // 200 s
            auto o = pid.update(80.0, y, dt);
            y += dt * (o.output - y) / 10.0;
            peak = std::max(peak, y);
        }
        check(std::fabs(y - 80.0) < 0.5, "closed loop settles at setpoint");
        check(peak < 88.0, "closed loop overshoot bounded (<10%)");
    }

    // Configuration validation.
    {
        bool threw = false;
        try {
            auto cfg = base();
            cfg.out_min = 100.0;
            cfg.out_max = 0.0;
            plant::Pid pid(cfg);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "invalid output range rejected");

        threw = false;
        try {
            plant::Pid pid(base());
            pid.update(1.0, 1.0, 0.0);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "dt <= 0 rejected");
    }

    std::printf("%d/%d checks passed\n", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}
