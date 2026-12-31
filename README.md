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

## Contributors

- **Mashhood Ali** ([@MASHHOOD2019](https://github.com/MASHHOOD2019)) - author and maintainer.

## License

MIT. See [LICENSE](LICENSE).
