# Initial validation

Locally verified on Windows, Python 3.14, MuJoCo 3.14.0, and NumPy 2.5.3 (the
initial run; the currently pinned versions are verified below). These
measurements describe this simplified simulation, not hardware accuracy.

| Check | Outcome |
|---|---|
| Nominal assembly | Success at 9.76 simulated seconds |
| Final nominal insertion depth | 39.992 mm |
| Final nominal lateral error | Less than 0.001 mm with exact state and idealized tooling |
| Randomized workspace seeds 0–19 | 20/20 successful |
| Deliberate 12 mm target bias | Force abort at 7.962 s, peak 36.016 N |
| Deliberate 3.5 mm target bias | Timeout; rejected by success criteria |
| Repeat after reset | Identical result for the same seed |
| Python tests | 16 passed in the initial run; the current suite has 20 tests (see below) |
| Ruff lint / formatting | Passed |
| Wheel and source distribution | Built successfully |
| Passive desktop viewer | Opened, synchronized, and closed successfully |
| Offscreen recording | Overview and close-up GIF/PNG generated and inspected |

Re-verified on Linux, Python 3.11, MuJoCo 3.14.0, and NumPy 2.4.6: 19 tests
passed at that time (the suite now has 20; see below), the randomized benchmark
succeeded 20/20 with median and maximum peak contact force of 0.00 N, and the
deliberate 12 mm bias aborted at the same 7.962 s with a 36.016 N peak, matching
the Windows run exactly. Offscreen OSMesa recording produced the annotated MP4
and GIF, and `summary.json` now carries per-status counts and
lateral-error/axis-error/peak-force statistics.

## Locked-dependency verification

Dependencies are pinned in [`constraints.txt`](../constraints.txt)
(`mujoco==3.17.0`, `numpy==2.4.6`, plus the dev/record and transitive pins) and
the build backend is pinned to `setuptools==84.2.1`. Installing with
`-c constraints.txt` and running the current 20-test suite gave:

| Environment | pytest | ruff check / format | `python -m build` |
|---|---|---|---|
| Windows, Python 3.14 | 20 passed | passed | wheel + sdist built |
| Ubuntu 22.04, Python 3.11 | 20 passed | passed | wheel + sdist built |
| Ubuntu 22.04, Python 3.13 | 20 passed | passed | wheel + sdist built |

On Linux/Python 3.11 with these pins, `benchmark --seed 0 --trials 20` succeeded
20/20 with median and maximum peak contact force of 0.00 N, and
`run --offset-mm 12` still ended in `force_limit` (peak contact force 35.879 N
with MuJoCo 3.17.0). Exact peak-force and abort-time values can shift slightly
between MuJoCo versions; compare against the `result.json` written by a run
rather than treating the historical 36.016 N figure as a lock invariant.

The tests include a regression check that the nominal arm posture stays above the
table and the insertion wrist stays above the peg. This geometric check is not a
general collision detector. Only peg/socket collisions participate in dynamics.

Run these commands to reproduce the experiment logs:

```bash
python -m dual_arm_assembly run --output runs/baseline
python -m dual_arm_assembly benchmark --seed 0 --trials 20
python -m dual_arm_assembly run --offset-mm 12 --output runs/jam
```

The final command intentionally exits with code 1. Each trial writes its config,
metrics, and dependency versions to `result.json`, plus `trace.csv` and `report.html`.
The benchmark's `summary.json` aggregates all trial results.

CI is configured for Python 3.11/3.13 on Linux and Windows. The local checks above
do not constitute evidence that the remote CI matrix has completed.
