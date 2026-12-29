// test_plausibility.cpp - deterministic tests for PlausibilityGuard.
// Tiny assert harness: each case prints PASS/FAIL, exit code is non-zero
// if any case fails. No framework dependency, runs anywhere g++ runs.

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "plausibility_guard.hpp"

namespace {

int g_failures = 0;
int g_cases = 0;

void check(bool condition, const char* case_name, const char* what) {
    if (!condition) {
        ++g_failures;
        std::cout << "  FAIL [" << case_name << "] " << what << '\n';
    }
}

void run_case(const char* name, void (*fn)(const char*)) {
    ++g_cases;
    const int before = g_failures;
    fn(name);
    std::cout << (g_failures == before ? "PASS " : "FAIL ") << name << '\n';
}

safety::Config base_config() {
    // Temperature channel, 0..200 degC, plant cannot move faster than
    // 5 degC/s, frozen after 4 identical samples, step needs 3 agreeing
    // samples within 0.5 degC, reset needs 3 healthy samples.
    return safety::Config{0.0, 200.0, 5.0, 4, 3, 0.5, 3};
}

using safety::Quality;
using safety::Reason;

void test_nominal_samples_are_good(const char* n) {
    safety::PlausibilityGuard g(base_config());
    auto v1 = g.submit({50.0, 0.0});
    auto v2 = g.submit({51.0, 1.0});
    auto v3 = g.submit({52.5, 2.0});
    check(v1.quality == Quality::Good && v1.has_released, n, "first sample good");
    check(v2.quality == Quality::Good && v2.released_value == 51.0, n, "second released");
    check(v3.quality == Quality::Good && v3.reason == Reason::None, n, "third clean");
    check(!g.latched(), n, "no latch on healthy channel");
}

void test_nan_and_inf_rejected_and_latched(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    auto v = g.submit({std::numeric_limits<double>::quiet_NaN(), 1.0});
    check(v.quality == Quality::Bad && v.reason == Reason::NonFinite, n, "NaN bad");
    check(v.released_value == 50.0, n, "last good value retained");
    check(g.latched() && g.latch_reason() == Reason::NonFinite, n, "fault latched");

    safety::PlausibilityGuard g2(base_config());
    auto v2 = g2.submit({std::numeric_limits<double>::infinity(), 0.0});
    check(v2.quality == Quality::Bad && v2.reason == Reason::NonFinite, n, "inf bad");
    check(!v2.has_released, n, "nothing released from inf");
}

void test_out_of_range_rejected(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    auto hi = g.submit({250.0, 1.0});
    check(hi.quality == Quality::Bad && hi.reason == Reason::OutOfRange, n, "above span");
    safety::PlausibilityGuard g2(base_config());
    auto lo = g2.submit({-1.0, 0.0});
    check(lo.quality == Quality::Bad && lo.reason == Reason::OutOfRange, n, "below span");
    // Bounds themselves are inclusive.
    safety::PlausibilityGuard g3(base_config());
    check(g3.submit({0.0, 0.0}).quality == Quality::Good, n, "low bound inclusive");
    safety::PlausibilityGuard g4(base_config());
    check(g4.submit({200.0, 0.0}).quality == Quality::Good, n, "high bound inclusive");
}

void test_single_spike_is_suspect_not_released(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    // 40 degC in 1 s against a 5 degC/s limit: classic glitch.
    auto v = g.submit({90.0, 1.0});
    check(v.quality == Quality::Suspect && v.reason == Reason::RateExceeded, n, "spike suspect");
    check(v.released_value == 50.0, n, "spike value not released");
    // Signal returns to normal: spike forgotten, channel healthy, no latch.
    auto back = g.submit({51.0, 2.0});
    check(back.quality == Quality::Good && back.released_value == 51.0, n, "recovery clean");
    check(!g.latched(), n, "unconfirmed spike does not latch");
}

void test_step_accepted_after_confirmations(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    auto s1 = g.submit({90.0, 1.0});
    auto s2 = g.submit({90.2, 2.0});
    auto s3 = g.submit({89.8, 3.0});
    check(s1.quality == Quality::Suspect, n, "1st at new level suspect");
    check(s2.quality == Quality::Suspect && s2.released_value == 50.0, n, "2nd still held");
    check(s3.quality == Quality::Good && s3.reason == Reason::StepConfirmed, n, "3rd confirms step");
    check(s3.released_value == 89.8, n, "new level released after confirmation");
    auto s4 = g.submit({91.0, 4.0});
    check(s4.quality == Quality::Good && s4.reason == Reason::None, n, "normal tracking resumes");
}

void test_disagreeing_spikes_never_confirm(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    // Each jump lands somewhere else: confirmation count keeps restarting.
    check(g.submit({90.0, 1.0}).quality == Quality::Suspect, n, "jump 1 suspect");
    check(g.submit({120.0, 2.0}).quality == Quality::Suspect, n, "jump 2 suspect");
    auto v = g.submit({90.0, 3.0});
    check(v.quality == Quality::Suspect && v.released_value == 50.0, n, "never released");
}

void test_stuck_sensor_detected(const char* n) {
    safety::PlausibilityGuard g(base_config());
    check(g.submit({50.0, 0.0}).quality == Quality::Good, n, "sample 1 ok");
    check(g.submit({50.0, 1.0}).quality == Quality::Good, n, "sample 2 ok");
    check(g.submit({50.0, 2.0}).quality == Quality::Good, n, "sample 3 ok");
    auto v = g.submit({50.0, 3.0});  // 4th identical = stuck_window
    check(v.quality == Quality::Bad && v.reason == Reason::StuckValue, n, "frozen flagged");
    check(g.latched(), n, "stuck latches");
    // Dithering values are not stuck.
    safety::PlausibilityGuard g2(base_config());
    g2.submit({50.0, 0.0});
    g2.submit({50.001, 1.0});
    g2.submit({49.999, 2.0});
    check(g2.submit({50.002, 3.0}).quality == Quality::Good, n, "dither is healthy");
}

void test_latched_fault_needs_healthy_samples_then_reset(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    g.submit({999.0, 1.0});  // out of range, latch
    check(g.latched(), n, "latched after fault");
    check(!g.request_reset(), n, "reset refused with no healthy samples");
    auto h1 = g.submit({51.0, 2.0});
    check(h1.quality == Quality::Bad && h1.reason == Reason::LatchedFault, n,
          "healthy sample still Bad while latched");
    g.submit({52.0, 3.0});
    check(!g.request_reset(), n, "reset refused at 2 of 3 healthy");
    g.submit({53.0, 4.0});
    check(g.healthy_since_fault() == 3, n, "healthy count reached");
    check(g.request_reset(), n, "reset accepted after precondition");
    check(!g.latched(), n, "latch cleared");
    auto after = g.submit({54.0, 5.0});
    check(after.quality == Quality::Good, n, "channel back in service");
}

void test_new_fault_resets_healthy_count(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    g.submit({999.0, 1.0});
    g.submit({51.0, 2.0});
    g.submit({52.0, 3.0});
    g.submit({std::numeric_limits<double>::quiet_NaN(), 4.0});
    check(g.healthy_since_fault() == 0, n, "second fault zeroes healthy count");
    check(!g.request_reset(), n, "reset refused again");
}

void test_timestamp_regression_is_fault(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 10.0});
    auto v = g.submit({51.0, 10.0});  // same timestamp: dt = 0
    check(v.quality == Quality::Bad && v.reason == Reason::TimestampRegression, n,
          "equal timestamp fault");
    safety::PlausibilityGuard g2(base_config());
    g2.submit({50.0, 10.0});
    auto v2 = g2.submit({51.0, 9.0});
    check(v2.quality == Quality::Bad && v2.reason == Reason::TimestampRegression, n,
          "backwards timestamp fault");
}

void test_rate_limit_boundary(const char* n) {
    safety::PlausibilityGuard g(base_config());
    g.submit({50.0, 0.0});
    // Exactly 5 degC in 1 s equals the limit: allowed (limit is exceeded, not met).
    auto at = g.submit({55.0, 1.0});
    check(at.quality == Quality::Good, n, "rate at limit allowed");
    // 5.1 degC in 1 s exceeds it.
    auto over = g.submit({60.1, 2.0});
    check(over.quality == Quality::Suspect && over.reason == Reason::RateExceeded, n,
          "rate over limit suspect");
    // Same delta over a longer interval is fine.
    safety::PlausibilityGuard g2(base_config());
    g2.submit({50.0, 0.0});
    check(g2.submit({60.0, 4.0}).quality == Quality::Good, n, "slow ramp allowed");
}

void test_invalid_config_throws(const char* n) {
    auto throws_invalid = [](safety::Config cfg) {
        try {
            safety::PlausibilityGuard g(cfg);
            (void)g;
            return false;
        } catch (const std::invalid_argument&) {
            return true;
        }
    };
    safety::Config c = base_config();
    c.range_low = 200.0; c.range_high = 0.0;
    check(throws_invalid(c), n, "inverted range throws");
    c = base_config(); c.max_rate_per_second = 0.0;
    check(throws_invalid(c), n, "zero rate throws");
    c = base_config(); c.max_rate_per_second = -1.0;
    check(throws_invalid(c), n, "negative rate throws");
    c = base_config(); c.stuck_window = 1;
    check(throws_invalid(c), n, "stuck_window 1 throws");
    c = base_config(); c.spike_confirmations = 0;
    check(throws_invalid(c), n, "zero confirmations throws");
    c = base_config(); c.spike_agree_tolerance = -0.1;
    check(throws_invalid(c), n, "negative tolerance throws");
    c = base_config(); c.healthy_samples_to_reset = 0;
    check(throws_invalid(c), n, "zero healthy-to-reset throws");
    c = base_config(); c.range_high = std::numeric_limits<double>::infinity();
    check(throws_invalid(c), n, "non-finite bound throws");
}

}  // namespace

int main() {
    run_case("nominal_samples_are_good", test_nominal_samples_are_good);
    run_case("nan_and_inf_rejected_and_latched", test_nan_and_inf_rejected_and_latched);
    run_case("out_of_range_rejected", test_out_of_range_rejected);
    run_case("single_spike_is_suspect_not_released", test_single_spike_is_suspect_not_released);
    run_case("step_accepted_after_confirmations", test_step_accepted_after_confirmations);
    run_case("disagreeing_spikes_never_confirm", test_disagreeing_spikes_never_confirm);
    run_case("stuck_sensor_detected", test_stuck_sensor_detected);
    run_case("latched_fault_needs_healthy_samples_then_reset",
             test_latched_fault_needs_healthy_samples_then_reset);
    run_case("new_fault_resets_healthy_count", test_new_fault_resets_healthy_count);
    run_case("timestamp_regression_is_fault", test_timestamp_regression_is_fault);
    run_case("rate_limit_boundary", test_rate_limit_boundary);
    run_case("invalid_config_throws", test_invalid_config_throws);

    std::cout << g_cases << " cases, " << g_failures << " failures\n";
    return g_failures == 0 ? 0 : 1;
}
