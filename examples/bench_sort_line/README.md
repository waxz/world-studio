# Sorting line benchmark: straight and curved belts at 2 m/s, a wheel diverter, chutes

113 m of the library's belts at 2 m/s: three straight lanes of 32 m, curves to the left and to the right (1.5 m radius) and, at the end, a 2 m
wheel diverter. A parcel comes every 0.3 s, 0.6 m apart. `plc.py` sends ten to the left chute, then ten to the right one, and so on; a third chute,
straight on, takes what the wheels miss (nothing so far). Parcels taken by a chute go back to the source.

![The line](line.png)
![Its end: the photo-eye, the wheels, the chutes](wheels.png)

```bash
worldstudio/run.sh project examples/bench_sort_line                                                # look at it
~/.venv/bin/python tools/bench_line.py examples/bench_sort_line                                    # measure it in MuJoCo and Steel, 3-4 minutes
~/.venv/bin/python tools/bench_line.py examples/bench_long_line examples/bench_sort_line           # beside the loop, 6-7 minutes
```

## Results (2026-12-29, WSL, RTX 5060 laptop, 4 ms steps, a scan every step)

After 100 s of filling, two runs each (with the C code of 2026-12-29, below). [bench_long_line](../bench_long_line/README.md) is the loop of the same length, speed and parcels, without wheels.

| | MuJoCo, the loop | MuJoCo, this line | Steel, the loop | Steel, this line |
|---|---|---|---|---|
| Parcels on the line | 182 | 180 | 186 | 186 |
| **Time a step, mean (ms)** | **0.97, 0.97** | **1.04, 1.01** | **1.17, 1.13** | **1.51, 1.63** |
| 99 % of steps under (ms) | 1.7-1.9 | 2.2-2.3 | 2.3-2.5 | 3.3-3.7 |
| As fast as it goes | x4.1 | x3.8-4.0 | x3.4-3.5 | x2.5-2.7 |
| **Paced at real time** | **x1.000** | **x1.000** | **x1.000** | **x1.000** |
| Steps over 4 ms at real time | 0-0.01 % | 0.01-0.04 % | 0.03-0.4 % | 0.2-0.3 % |
| Latest at real time (ms) | 1.4 | 1 | 7 | 2 |
| Processor at real time (one core) | 24-26 % | 28-29 % | 35-40 % | 41-45 % |
| Parcels in the chutes after 160 s: left, right, missed | | 170, 163, 0 | | 177, 170, 0 |
| Fallen to the floor | 0 | 0 | 0 | 0 |

![The time a step takes against the parcels on the line](results/step_time.png)

**Both keep up with real time.** MuJoCo has about three quarters of its time to spare, Steel about 60 %.

**The wheels cost next to nothing in MuJoCo.** They did until 2026-12-29: one parcel on the library's wheel sorter sent the whole line's carrying from C
to Python. Now the wheels are in C as well (`robotnode/src/robotnode/flow/flowkern.c`), with the same result (velocities within 1e-12, a test):

| This line, MuJoCo, two runs each | Wheels in Python | Wheels in C |
|---|---|---|
| Time a step (ms) | 1.65, 1.82 | 1.04, 1.01 |
| of it, carrying the parcels | 0.62, 0.70 | 0.09, 0.09 |
| 99 % of steps under (ms) | 3.0, 3.8 | 2.3, 2.2 |

The loop, which the change does not touch, was 7-13 % faster in the second set of runs: that much of the difference is the computer's.
The runs before are in `results/wheels_in_python/`.

**Steel's scan is in C too** (2026-12-29): the photo-eyes' beams against the parcels, and which parcel touches which conveyor. The second is also worked out
only when a program or an elevator asks (`io.parcels_on`): until then the contacts stay on the card; reading them back took 0.2-0.4 ms a scan. A line whose
program asks every scan still pays for the reading.

| This line, Steel | Before (three runs) | Now (two runs) |
|---|---|---|
| Time a step (ms) | 2.30, 2.45, 2.53 | 1.51, 1.63 |
| of it, the scan on the processor, measured apart | 1.19 (the third run) | 0.42, 0.40 |
| 99 % of steps under (ms) | 4.2-4.9 | 3.3-3.7 |

The third run is the old code within minutes of the new one's. The chutes' counts are the same. Runs before: `results/steel_scan_in_python/`.

**Every parcel went down the right chute** in both simulators: the counts are those of whole tens, less the three parcels between the eye and the chutes.

## What it takes at 2 m/s

Tried in MuJoCo, 90-100 s each:

| | |
|---|---|
| wheels 1.5 m long, chutes beside them | the last parcel of a ten is still on the wheels when they turn: it leaves at the corner, 7 of 130 fell to the floor |
| wheels 2 m, turned 0.15-0.25 s after the eye | none falls, but now and then one goes the wrong way |
| **wheels 2 m, turned 0.35-0.45 s after the eye** (`DELAY = 0.4`) | every one right (two parcel sequences at 0.35 s, one at 0.45 s) |

The wheels turn from 50° left to 50° right at 360°/s, in 0.28 s: a round number, not a maker's. So the parcels are sorted in tens, not one by one.

## Limits

One computer, one layout, one end for the whole line, no robots, fieldbus or page open. The chutes take a parcel away as it lands: none is ever full.
