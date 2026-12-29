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

## Contributors

- **Mashhood Ali** ([@MASHHOOD2019](https://github.com/MASHHOOD2019)) - author and maintainer.

## License

MIT. See [LICENSE](LICENSE).
