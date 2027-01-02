# C++ Production Systems - Days 51 to 55

Safety-critical C++ for industrial and plant systems: deterministic, allocation-free, fail-safe by design.

## Day 51: Sensor Plausibility Guard

[`day-51-sensor-plausibility-guard/`](day-51-sensor-plausibility-guard/) -
a safety interlock is only as honest as its sensor. A frozen transmitter,
a spike from electrical noise, or a drifting element can each make a
healthy-looking value lie. This header-only C++17 guard sits between the
raw reading and any safety decision.

Research basis: IEC 61508 functional-safety thinking - fail-safe default,
defensive validation of every input, and a defined safe state on fault
rather than trusting a bad value. Sources:
https://adhdecode.com/edge-computing/industrial-edge-iiot/industrial-edge-safety-reliability/
and https://www.engineermaxxing.com/micro/lessons/pai-fw-08-fail-safe-and-functional-safety.html

Design: inclusive range check, rate-of-change limit per second, stuck
sensor detection over an identical-value window, spike rejection that
requires N consecutive agreeing samples before a step change is released
(the last good value is held meanwhile, quality `Suspect`), NaN/infinity
rejection, timestamp-regression fault, and a latched fault that clears
only through an explicit reset after consecutive healthy samples. Every
verdict carries a quality (`Good`/`Suspect`/`Bad`) and a reason code, so
an operator log can explain itself. Configuration is validated at
construction; there is no allocation and no hidden clock.

Tests: 12/12 cases pass, compiled clean with
`g++ -std=c++17 -Wall -Wextra -Werror -pedantic`.

```bash
cd day-51-sensor-plausibility-guard
g++ -std=c++17 -Wall -Wextra -Werror -pedantic test_plausibility.cpp -o test_plausibility
./test_plausibility
```

![Day 51 actual test output](docs/screenshots/day-51-output.svg)

## Day 53: Production PID Controller (C++)

[`day-53-production-pid/`](day-53-production-pid/) - a textbook PID
misbehaves in a plant in predictable ways: the integrator winds up while
the actuator is saturated and the loop overshoots hard when it frees, a
setpoint step kicks the derivative, measurement noise makes the
derivative term unusable, and switching a loop from manual back to
automatic jumps the valve.

Research basis: production PID implementations layer five fixes on the
textbook form - anti-windup by back-calculation against the actual
applied output, derivative on measurement with a first-order filter,
setpoint weighting, output clamping with an optional slew-rate limit,
and bumpless manual/auto transfer by integrator tracking. Industrial
controllers (for example Allen-Bradley PIDE) expose exactly these as
CV limits, CV rate-of-change limit and hand-control tracking. Sources:
https://tutorialscenter.com/control-systems/practical-pid-implementation
and https://industrialmonitordirect.com/blogs/knowledgebase/configuring-allen-bradley-pide-enhanced-pid-modes-windup-tuning

Design: header-only C++17, no allocation, integrator state stored in
output units so tracking and back-calculation are direct arithmetic.
Back-calculation feeds the gap between demand and applied output
(clamping and rate limiting both) back with a tracking time constant,
so the integrator never accumulates error it cannot act on. A
non-finite measurement holds the last applied output, integrates
nothing and reports a sensor fault instead of sending NaN to an
actuator. Configuration errors throw at construction; the control path
does not throw.

Tests: 19/19 checks pass, compiled clean with
`g++ -std=c++17 -Wall -Wextra -Werror -pedantic`, including a
closed-loop first-order plant simulation that settles at setpoint with
bounded overshoot after saturation.

```bash
cd day-53-production-pid
g++ -std=c++17 -Wall -Wextra -Werror -pedantic test_pid.cpp -o test_pid
./test_pid
```

![Day 53 actual test output](docs/screenshots/day-53-output.svg)

## Day 55: Industrial Alarm Manager (C++)

[`day-55-alarm-manager/`](day-55-alarm-manager/) - A header-only C++17 alarm engine for process values, with deadband hysteresis, on-delay and off-delay timers, priority ordering, operator shelving with automatic expiry, flood suppression by annunciation rate limit, ISA-18.2 style acknowledgement states, and a NaN fail-safe that raises the alarm instead of silently clearing it. Time is passed in by the caller, so the same code runs deterministically in tests, in a scan loop, or against replayed historian data.

Research basis: ANSI/ISA-18.2, Management of Alarm Systems for the Process Industries, treats an alarm as a condition that needs a timely operator response, calls more than 10 new alarms in 10 minutes an alarm flood, and fixes chattering and fleeting alarms with deadbands and on/off delays rather than shelving, as summarised at https://rayluxscada.com/insights/alarm-floods-isa-18-2/ . The standard also defines the alarm states used here (normal, unacknowledged, acknowledged, return-to-normal unacknowledged, and shelved) and keeps shelving as a controlled, time-limited operator action, as explained at https://plccode.ai/alarm-management-isa-18-2-explained .

Design: Each `Alarm` holds its setpoint, deadband, direction, priority and delays, trips at the setpoint, and clears only after the value moves back past the deadband, which is what stops a noisy signal near the limit from chattering. On-delay requires the condition to persist before tripping and off-delay requires the clear to persist before returning, with either timer reset by a fleeting excursion. Shelving is an expiry-timestamped overlay, so the underlying condition keeps being evaluated and annunciation resumes on its own when the shelf lapses. `AlarmManager` applies flood suppression on the annunciation edge with a sliding window (10 per 600 seconds by default), still recording suppressed low and medium alarms as active while always letting high and critical alarms through, and sorts active alarms by priority. A non-finite reading is bad quality and fails safe to an unacknowledged active alarm, bypassing the on-delay, until a finite in-range value proves the loop healthy again.

Tests: 73/73 passing, covering high and low deadband hold and clear, the full ack lifecycle including return-to-normal unacknowledged and re-trip, on-delay and off-delay timing with timer resets, shelving expiry and rejection of non-positive durations, priority sort order, flood suppression with critical bypass and window recovery, NaN and infinity fail-safe behaviour, and config validation.

```bash
cd day-55-alarm-manager
g++ -std=c++17 -Wall -Wextra -Werror -pedantic test_alarm_manager.cpp -o test_alarm_manager
./test_alarm_manager
g++ -std=c++17 -Wall -Wextra -Werror -pedantic main.cpp -o alarm_demo
./alarm_demo
```

![Day 55 actual test output](docs/screenshots/day-55-output.svg)

## Contributors

- **Mashhood Ali** ([@MASHHOOD2019](https://github.com/MASHHOOD2019)) - author and maintainer.

## License

MIT. See [LICENSE](LICENSE).
