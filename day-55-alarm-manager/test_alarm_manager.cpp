#include "alarm_manager.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace {

int g_passed = 0;
int g_failed = 0;

void check(bool condition, const char* name) {
    if (condition) {
        ++g_passed;
        std::cout << "PASS: " << name << '\n';
    } else {
        ++g_failed;
        std::cout << "FAIL: " << name << '\n';
    }
}

using alarm::AlarmConfig;
using alarm::AlarmManager;
using alarm::Direction;
using alarm::FloodConfig;
using alarm::Priority;
using alarm::State;

AlarmConfig highAlarm(const std::string& id, double setpoint = 80.0) {
    AlarmConfig c;
    c.id = id;
    c.setpoint = setpoint;
    c.deadband = 5.0;
    c.direction = Direction::High;
    c.priority = Priority::Medium;
    return c;
}

void testDeadbandHigh() {
    AlarmManager m;
    check(m.addAlarm(highAlarm("temp")), "add high alarm");
    m.update("temp", 79.0, 0.0);
    check(!m.get("temp")->active(), "below setpoint stays normal");
    m.update("temp", 80.0, 1.0);
    check(m.get("temp")->active(), "at setpoint trips high alarm");
    check(m.get("temp")->state() == State::UnackActive,
          "new trip is unacknowledged");
    // Inside the deadband (75 to 80) the alarm must hold, not chatter.
    m.update("temp", 76.0, 2.0);
    check(m.get("temp")->active(), "deadband holds alarm at 76");
    m.update("temp", 79.9, 3.0);
    check(m.get("temp")->active(), "deadband holds alarm at 79.9");
    m.update("temp", 74.9, 4.0);
    check(!m.get("temp")->active(), "below setpoint minus deadband clears");
    check(m.get("temp")->state() == State::RtnUnack,
          "clear before ack is rtn-unack");
}

void testDeadbandLow() {
    AlarmManager m;
    AlarmConfig c = highAlarm("level", 20.0);
    c.direction = Direction::Low;
    c.deadband = 2.0;
    m.addAlarm(c);
    m.update("level", 21.0, 0.0);
    check(!m.get("level")->active(), "above low setpoint stays normal");
    m.update("level", 20.0, 1.0);
    check(m.get("level")->active(), "at low setpoint trips");
    m.update("level", 21.5, 2.0);
    check(m.get("level")->active(), "low deadband holds at 21.5");
    m.update("level", 22.1, 3.0);
    check(!m.get("level")->active(), "above setpoint plus deadband clears");
}

void testAckLifecycle() {
    AlarmManager m;
    m.addAlarm(highAlarm("pressure"));
    check(!m.acknowledge("pressure"), "ack of normal alarm is a no-op");
    m.update("pressure", 90.0, 0.0);
    check(m.acknowledge("pressure"), "ack of active alarm succeeds");
    check(m.get("pressure")->state() == State::AckActive,
          "acked alarm stays active");
    check(m.get("pressure")->acknowledged(), "acknowledged flag set");
    m.update("pressure", 0.0, 1.0);
    check(m.get("pressure")->state() == State::Normal,
          "acked alarm clears straight to normal");

    // Clear before ack, then ack, then re-trip needs a fresh ack.
    m.update("pressure", 90.0, 2.0);
    m.update("pressure", 0.0, 3.0);
    check(m.get("pressure")->needsAck(), "rtn-unack still needs ack");
    check(m.acknowledge("pressure"), "ack of rtn-unack succeeds");
    check(m.get("pressure")->state() == State::Normal,
          "ack of rtn-unack returns to normal");
    m.update("pressure", 90.0, 4.0);
    m.update("pressure", 0.0, 5.0);
    m.update("pressure", 90.0, 6.0);
    check(m.get("pressure")->state() == State::UnackActive,
          "re-trip from rtn-unack is unack again");
}

void testOnDelay() {
    AlarmManager m;
    AlarmConfig c = highAlarm("flow");
    c.onDelaySec = 15.0;
    m.addAlarm(c);
    m.update("flow", 90.0, 0.0);
    check(!m.get("flow")->active(), "on-delay blocks instant trip");
    m.update("flow", 90.0, 14.0);
    check(!m.get("flow")->active(), "on-delay blocks trip at 14s");
    m.update("flow", 90.0, 15.0);
    check(m.get("flow")->active(), "on-delay trips after 15s persistent");

    // A fleeting excursion resets the timer.
    AlarmManager m2;
    m2.addAlarm(c);
    m2.update("flow", 90.0, 0.0);
    m2.update("flow", 0.0, 10.0);
    m2.update("flow", 90.0, 11.0);
    m2.update("flow", 90.0, 25.0);
    check(!m2.get("flow")->active(), "fleeting excursion resets on-delay");
    m2.update("flow", 90.0, 26.0);
    check(m2.get("flow")->active(), "timer runs from second excursion");
}

void testOffDelay() {
    AlarmManager m;
    AlarmConfig c = highAlarm("tank");
    c.offDelaySec = 10.0;
    m.addAlarm(c);
    m.update("tank", 90.0, 0.0);
    check(m.get("tank")->active(), "off-delay alarm trips first");
    m.update("tank", 0.0, 1.0);
    check(m.get("tank")->active(), "off-delay holds alarm on first clear");
    m.update("tank", 0.0, 10.0);
    check(m.get("tank")->active(), "off-delay holds alarm at 9s clear");
    m.update("tank", 0.0, 11.0);
    check(!m.get("tank")->active(), "off-delay clears after 10s clear");

    // Returning into alarm during the off-delay cancels the clear.
    AlarmManager m2;
    m2.addAlarm(c);
    m2.update("tank", 90.0, 0.0);
    m2.update("tank", 0.0, 1.0);
    m2.update("tank", 90.0, 5.0);
    m2.update("tank", 0.0, 6.0);
    m2.update("tank", 0.0, 15.0);
    check(m2.get("tank")->active(), "re-alarm cancels pending clear");
}

void testShelving() {
    AlarmManager m;
    m.addAlarm(highAlarm("nuisance"));
    m.update("nuisance", 90.0, 0.0);
    check(m.get("nuisance")->annunciated(0.0), "active alarm annunciates");
    check(m.shelve("nuisance", 60.0, 0.0), "shelve for 60s succeeds");
    check(!m.get("nuisance")->annunciated(30.0),
          "shelved alarm does not annunciate");
    check(m.get("nuisance")->active(),
          "shelved alarm condition still tracked");
    check(m.get("nuisance")->shelved(59.0), "still shelved at 59s");
    m.update("nuisance", 90.0, 60.0);
    check(!m.get("nuisance")->shelved(60.0), "shelf expires automatically");
    check(m.get("nuisance")->annunciated(60.0),
          "expired shelf annunciates again if still active");
    check(!m.shelve("nuisance", 0.0, 61.0), "zero shelf duration rejected");
    check(!m.shelve("nuisance", -5.0, 61.0),
          "negative shelf duration rejected");
    check(m.shelve("nuisance", 30.0, 61.0), "re-shelve succeeds");
    check(m.unshelve("nuisance"), "manual unshelve succeeds");
    check(m.get("nuisance")->annunciated(61.0),
          "unshelved alarm annunciates");
}

void testPriorityOrder() {
    AlarmManager m;
    AlarmConfig low = highAlarm("b-low");
    low.priority = Priority::Low;
    AlarmConfig crit = highAlarm("z-critical");
    crit.priority = Priority::Critical;
    AlarmConfig high = highAlarm("a-high");
    high.priority = Priority::High;
    AlarmConfig med = highAlarm("m-medium");
    med.priority = Priority::Medium;
    m.addAlarm(low);
    m.addAlarm(crit);
    m.addAlarm(high);
    m.addAlarm(med);
    m.update("b-low", 90.0, 0.0);
    m.update("z-critical", 90.0, 0.0);
    m.update("a-high", 90.0, 0.0);
    m.update("m-medium", 90.0, 0.0);
    const auto active = m.activeAlarms();
    check(active.size() == 4, "all four alarms active");
    check(active[0]->id() == "z-critical", "critical sorts first");
    check(active[1]->id() == "a-high", "high sorts second");
    check(active[2]->id() == "m-medium", "medium sorts third");
    check(active[3]->id() == "b-low", "low sorts last");
}

void testFloodSuppression() {
    FloodConfig flood;
    flood.maxAnnunciations = 3;
    flood.windowSec = 600.0;
    AlarmManager m(flood);
    for (int i = 0; i < 5; ++i) {
        AlarmConfig c = highAlarm("alm-" + std::to_string(i));
        c.priority = Priority::Low;
        m.addAlarm(c);
        m.update(c.id, 90.0, static_cast<double>(i));
    }
    check(m.annunciatedCount() == 3, "flood limit annunciates first three");
    check(m.suppressedCount() == 2, "flood limit suppresses the rest");
    check(m.get("alm-4")->active(), "suppressed alarm is still active");
    check(m.get("alm-4")->floodSuppressed(), "suppressed flag is set");
    check(!m.get("alm-4")->annunciated(5.0),
          "suppressed alarm does not annunciate");
    check(m.get("alm-0")->annunciated(5.0),
          "early alarm still annunciates");

    // High priority bypasses the flood limit.
    AlarmConfig serious = highAlarm("serious");
    serious.priority = Priority::Critical;
    m.addAlarm(serious);
    m.update("serious", 90.0, 6.0);
    check(m.get("serious")->annunciated(6.0),
          "critical alarm bypasses flood limit");

    // After the window passes, new alarms annunciate again.
    AlarmConfig later = highAlarm("later");
    later.priority = Priority::Low;
    m.addAlarm(later);
    m.update("later", 90.0, 700.0);
    check(m.get("later")->annunciated(700.0),
          "annunciation resumes after flood window");
}

void testNanFailSafe() {
    AlarmManager m;
    AlarmConfig c = highAlarm("sensor");
    c.onDelaySec = 60.0;
    m.addAlarm(c);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    m.update("sensor", nan, 0.0);
    check(m.get("sensor")->active(), "NaN raises alarm fail-safe");
    check(m.get("sensor")->badQuality(), "NaN marks bad quality");
    check(m.get("sensor")->state() == State::UnackActive,
          "NaN alarm needs acknowledgement");
    m.update("sensor", std::numeric_limits<double>::infinity(), 1.0);
    check(m.get("sensor")->active(), "infinity also fail-safe active");
    m.update("sensor", 50.0, 2.0);
    check(!m.get("sensor")->badQuality(),
          "finite value clears bad quality");
    check(!m.get("sensor")->active(),
          "finite in-range value clears NaN alarm");

    // NaN must never clear an already active alarm.
    AlarmManager m2;
    m2.addAlarm(highAlarm("sensor2"));
    m2.update("sensor2", 90.0, 0.0);
    m2.acknowledge("sensor2");
    m2.update("sensor2", nan, 1.0);
    check(m2.get("sensor2")->active(), "NaN never clears an active alarm");
}

void testValidation() {
    AlarmManager m;
    check(m.addAlarm(highAlarm("dup")), "first add succeeds");
    check(!m.addAlarm(highAlarm("dup")), "duplicate id rejected");
    AlarmConfig bad = highAlarm("bad");
    bad.deadband = -1.0;
    check(!m.addAlarm(bad), "negative deadband rejected");
    bad = highAlarm("bad2");
    bad.setpoint = std::numeric_limits<double>::quiet_NaN();
    check(!m.addAlarm(bad), "NaN setpoint rejected");
    bad = highAlarm("");
    check(!m.addAlarm(bad), "empty id rejected");
    check(!m.update("missing", 1.0, 0.0), "update of unknown id fails");
    check(!m.acknowledge("missing"), "ack of unknown id fails");
    check(!m.shelve("missing", 10.0, 0.0), "shelve of unknown id fails");
    check(m.get("missing") == nullptr, "get of unknown id is null");
    check(m.size() == 1, "only the valid alarm was stored");
}

}  // namespace

int main() {
    testDeadbandHigh();
    testDeadbandLow();
    testAckLifecycle();
    testOnDelay();
    testOffDelay();
    testShelving();
    testPriorityOrder();
    testFloodSuppression();
    testNanFailSafe();
    testValidation();

    std::cout << "Tests: " << g_passed << '/' << (g_passed + g_failed)
              << " passing\n";
    return g_failed == 0 ? 0 : 1;
}
