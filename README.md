# PHOENIX

**Closed-loop precision landing guidance in C++17.**

PHOENIX is a deterministic GNC simulation of a planar lander: point-mass dynamics, noisy navigation, a nadir camera model, a guidance law, and a supervisor that can abort an unsafe site.

Not flight-qualified. Does not command hardware.

## Build

    make
    make test
    make eval
    make demo

Requires C++17 (`clang++` or `g++`) and GNU Make. No third-party libraries.

## Architecture

    Plant --> Sensors --> Estimator --> Guidance --> Plant
                  ^              |
              Vision (pad)   Supervisor: LAND / HOVER / ABORT

| Module | Header |
| --- | --- |
| Plant | `include/phoenix/plant.hpp` |
| Sensors | `include/phoenix/sensors.hpp` |
| Estimator | `include/phoenix/estimator.hpp` |
| Perception | `include/phoenix/perception.hpp` |
| Control | `include/phoenix/control.hpp` |
| Safety | `include/phoenix/safety.hpp` |
| Executive | `include/phoenix/sim.hpp` |

## Programs

| Binary | Purpose |
| --- | --- |
| `build/run_drop` | Free-fall vs analytic sqrt(2h/g) |
| `build/run_hover` | PID hold at 20 m |
| `build/run_landing` | Perfect-state landing |
| `build/run_nav` | Noisy fused navigation |
| `build/run_vision` | Pad / hazard + vision-in-the-loop |
| `build/run_safety` | Abort on obstructed pad |
| `build/run_eval` | 100-trial campaign |
| `build/run_demo` | CSV + `artifacts/traj.svg` |

## Verification

| Case | n | Criterion | Last local run |
| --- | --- | --- | --- |
| Nominal | 40 | Grounded, \|vz\| <= 2.5 m/s, \|x\| <= 3.5 m | 40 / 40 |
| Wind | 20 | Same | 20 / 20 |
| Engine-out | 20 | Grounded, \|vz\| < 4 m/s | 20 / 20 |
| Unsafe pad | 20 | Supervisor ABORT | 20 / 20 |

Re-run `make eval` before quoting these numbers.

## Design

- C++17 only. No Python in the control loop.
- Vision is threshold + centroid, not a neural net.
- Abort is a scored outcome, not a crash.
- Trials are seeded. Eval writes `artifacts/eval.csv`.

## Scope

Planar trainer: two translational axes, commanded gimbal, generated camera, hand-tuned gains. Not a vehicle flight program.

## License

MIT. See LICENSE.
