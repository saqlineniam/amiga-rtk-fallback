# Changelog

## 0.2.0 (2026-12-21)

Tested on 22 real recorded drives (6.0 km, two robots, onion and broccoli fields, grass): see [docs/results.md](docs/results.md).

- **Wheel slip:** the GPS's own velocity (Doppler; no RTK needed) is compared with the wheels; where they disagree by more than 6 cm/s its metres are counted instead. Headland slip had put 0.1.0 up to 1 m off within a few metres.
- **RTK only when fixed:** the Brain's filter is believed only while the GPS says RTK *fixed*, and on its return only after 1 s of fixed. A float solution had moved the filter's place 1.2 m, then 2.7–3.8 m, while it still said "converged". `fix()` takes the GPS velocity too (`vel=`); the service and `Fallback` pass it on by themselves.
- **Unsure after turns:** the sideways sigma grows by 10 cm for every radian turned since RTK was lost.
- **Missed wheel speeds:** up to 3 s without wheel speeds is counted from the speeds either side, and doubted; longer while moving makes it stop.
- **A heading set anew is not a turn:** a jump in the Brain's heading of more than 8° at more than 60°/s is not followed.
- New estimator tests: `tests/test_gap.py` (10).

## 0.1.0 (2026-12-20)

First public version: the service, the in-app `Fallback` class, the Kivy card, the position estimate, the demo and the stand-in Brain.
The service and the in-app version have only been tested against the stand-in Brain, not yet on a robot.
