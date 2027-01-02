#include "alarm_manager.hpp"

#include <iostream>
#include <limits>

int main() {
    using namespace alarm;

    AlarmManager manager;

    AlarmConfig temp;
    temp.id = "reactor-temp-high";
    temp.setpoint = 80.0;
    temp.deadband = 5.0;
    temp.direction = Direction::High;
    temp.priority = Priority::High;
    temp.onDelaySec = 15.0;
    manager.addAlarm(temp);

    AlarmConfig level;
    level.id = "tank-level-low";
    level.setpoint = 20.0;
    level.deadband = 2.0;
    level.direction = Direction::Low;
    level.priority = Priority::Critical;
    manager.addAlarm(level);

    // Reactor heats up and stays hot past the on-delay.
    manager.update("reactor-temp-high", 85.0, 0.0);
    manager.update("reactor-temp-high", 86.0, 15.0);
    // Tank drains below its low setpoint.
    manager.update("tank-level-low", 18.0, 16.0);
    // A failed transmitter reports NaN and must fail safe, not clear.
    manager.update("reactor-temp-high",
                   std::numeric_limits<double>::quiet_NaN(), 17.0);

    std::cout << "Active alarms, highest priority first:\n";
    for (const Alarm* a : manager.activeAlarms()) {
        std::cout << "  " << a->id() << " [" << toString(a->priority())
                  << "] " << toString(a->state())
                  << (a->badQuality() ? " bad-quality" : "") << '\n';
    }

    manager.acknowledge("tank-level-low");
    manager.shelve("reactor-temp-high", 60.0, 17.0);
    std::cout << "After ack and a 60s shelf, reactor annunciated: "
              << (manager.get("reactor-temp-high")->annunciated(20.0)
                      ? "yes"
                      : "no")
              << '\n';
    std::cout << "Annunciated: " << manager.annunciatedCount()
              << ", flood-suppressed: " << manager.suppressedCount()
              << '\n';
    return 0;
}
