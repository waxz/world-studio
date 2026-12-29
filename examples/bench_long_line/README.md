# Long line benchmark: MuJoCo and Steel

`examples/long_line`'s loop (113 m of belts and curves at 2 m/s, a parcel every 0.3 s, an eye, a chute) in two projects that
differ only in the simulator: `examples/bench_long_line` (MuJoCo, one processor core) and `examples/bench_long_line_steel` (Steel, the
graphics card; it needs Newton 1.9, see `examples/steel_conveyor_line`).

```bash
worldstudio/run.sh project examples/bench_long_line          # look at it (or bench_long_line_steel)
~/.venv/bin/python tools/bench_line.py                       # measure both, about 3 minutes
~/.venv/bin/python tools/bench_line.py --loops 1 2 3 --out r.json   # also with 2 and 3 loops side by side, about 11 minutes
~/.venv/bin/python tools/bench_line.py --help                # the stages, --timestep, --simulators
```

Run nothing else heavy meanwhile. What is timed is the simulator's own loop (physics, sources, chute, eye, topics published); the studio's
page is another process and is not in it.

**Newer code is faster** (2026-12-29: part of Steel's scan in C, the contacts read back only when asked for). One loop, two runs: Steel 1.13 and 1.17 ms a
step instead of 2.1-2.3, MuJoCo 0.97 in both (`../bench_sort_line/README.md`). The tables below are from before; 2 and 3 loops were not measured again.

## Results (2026-12-28, WSL, RTX 5060 laptop 8 GB, MuJoCo 4.1.0, Newton 1.9.0)

4 ms steps, a scan every step, after 100 s of filling. Each cell gives the range of the runs: MuJoCo three for one loop, two for 2 and 3
loops; Steel two each, with the seam fix below (`results/pc_rtx5060_fixed*.json`; the other files' Steel runs are from before it).

| | MuJoCo, 1 loop | Steel, 1 loop | MuJoCo, 2 | Steel, 2 | MuJoCo, 3 | Steel, 3 |
|---|---|---|---|---|---|---|
| Parcels on the line | 182 | 186 | 364 | 374 | 546 | 562 |
| **Time a step, mean (ms)** | **0.77-0.88** | **2.14-2.28** | **1.46-1.47** | **3.56-3.60** | **2.09-2.20** | **4.92-5.09** |
| 99 % of steps under (ms) | 1.5-2.1 | 3.5-3.7 | 2.7 | 5.5-6.1 | 3.7-4.0 | 7.4-7.7 |
| Worst step (ms) | 2.4-4.3 | 6.8-8.9 | 6.7-9.4 | 13-18 | 6.0-10.9 | 19-23 |
| As fast as it goes | x4.6-5.2 | x1.8-1.9 | x2.7 | x1.1 | x1.8-1.9 | x0.8 |
| **Paced at real time** | **x1.000** | **x1.000** | **x1.000** | **x1.000**, little reserve | **x1.000** | **x0.77-0.81** |
| Steps over 4 ms at real time | 0.01-0.04 % | 0.2 % | 0.2-1.1 % | 15-22 % | 0.4-4.8 % | 100 % |
| Latest at real time (ms) | 1 | 4-6 | 10-74 | 90-99 | 9-320 | 7-9 s and growing |
| Processor at real time (one core) | 19-22 % | 49-51 % | 37-39 % | 86-87 % | 50-57 % | 94 % |
| Card: load, power | - | 22 %, 31 W | - | 39 %, 36 W | - | 43 %, 36 W |
| RAM, card memory (MB) | 92, 0 | 544, 212 | 110, 0 | 557, 288 | 132, 0 | 569, 428 |

![The time a step takes against the parcels on the line](results/step_time.png)

With 2 ms steps (one loop, one run, Steel before the fix): MuJoCo 0.69 ms a step (x2.9), Steel 1.59 ms (x1.25). Both keep up.

**MuJoCo is the one to use for this line.** It takes about 0.4 of Steel's time a step, on one core and without the card. Steel keeps real time with
one loop, is near its limit with two (about 400 parcels) and falls behind with three. Its extra time a parcel does not get smaller up to 600.

**Where Steel's time goes** (one loop): about 0.9 ms on the card and 0.9-1.0 ms on the processor (poses and contacts read back,
the flow's rules).

## Do they carry the parcels alike?

| One loop, 160 s | MuJoCo | Steel |
|---|---|---|
| Parcels put on | 514 | 533 |
| Laps counted by the eye | 392 | 408 |
| Taken by the chute | 332 | 346 |
| Parcels' speed on the straight belts, of the belt's | 1.000 | 1.000 |
| Sunk into the belt (median) | 0.11 mm | 0.003 mm |
| Deepest a parcel was inside another | 15 mm (4 mm with 2 ms steps) | 0 mm |
| Most tilt, all runs | 2.5 deg | 1.6 deg |
| Parcels fallen to the floor, all runs | 0 (8 runs) | 0 (6 runs) |

Steel puts about 4 % more parcels on: a new parcel clears the source a little sooner, so the source waits less often. Its laps and its
chute's count are higher by the same share. Compare times at the same number of parcels (the chart), not only by column.

## Why Steel dropped parcels (found and fixed 2026-12-28)

Before the fix 4 parcels fell off in 3 of 8 runs. **The cause: false contacts at the seams of a curve.** A curve's belt is 18 flat boxes that
overlap at one height. A parcel sliding over a seam should feel only the top. Newton's collision step also reports a contact with the next box's
end face, which is hidden inside the belt (its normal points sideways, not up), and Steel's stiff contacts act on it. Then:

1. the parcel stubbed against the seam, jumped about 6 mm and twisted (11 degrees in 20 ms in one record);
2. seam after seam it drifted to the outside of the curve and climbed the side frame, which stands only 20 mm above the belt;
3. on the frame it touched no belt, so nothing carried it, and the next parcel could push it over the edge.

The fix (`steel_line.py`, the kernel `seams`): a contact that pushes sideways on a parcel resting at a conveying surface's top (its underside
no more than 6 mm below it) is taken out before the solver sees it. `line: {seam_filter: false}` leaves these contacts in, to compare.
100 s with three loops, two runs in Steel each way, one in MuJoCo:

| | Steel before | Steel fixed | MuJoCo |
|---|---|---|---|
| Parcels that rode on a side frame, of 990 | 458, 468 | 0, 0 | 0 |
| Parcels fallen | 1, 1 | 0, 0 | 0 |
| Off the curve's centre line (99 %) | 212, 211 mm | 21, 21 mm | 21 mm |
| Laps | 583, 590 | 615, 615 | 598 |

## Limits

One computer, one line shape, no robots, no PLC program or fieldbus, the page not open. Lateness comes from the whole computer: WSL and Windows
now and then hold a program up (the 320 ms with three MuJoCo loops was one slow spell, caught up again; the second run had 9 ms). Falls are
looked for in the first 130 s of each run. This says nothing about many copies of a robot at once, which is what Steel is made for.
