# Long line of machines: model-crafter's against the library's

One layout twice: 100 m of belts at 1 m/s with 10 push diverters, 10 wheel diverters, 20 photo-eyes and a laser banner.
`bench_crafted_line` has the machines of [crafted_line](../crafted_line/README.md) (CAD, made into assets by model-crafter),
`../bench_library_line` the library's own, with the same sizes, places, speeds and program (`plc.py`). A parcel comes every 1.6 s; each
diverter takes every 20th it sees.

```bash
~/.venv/bin/python tools/bench_line.py examples/bench_library_line examples/bench_crafted_line --fill 110 --steady 20 --realtime 20   # 12 minutes
worldstudio/run.sh project examples/bench_crafted_line              # look at it
~/.venv/bin/python examples/bench_crafted_line/make.py 5            # both projects again, 5 modules of 10 m (10 by default)
```

## Results (2026-12-29, WSL, RTX 5060 laptop, 2 ms steps, a scan every second one)

After 110 s of filling. MuJoCo two runs, Steel one.

| | MuJoCo, library | MuJoCo, crafted | Steel, library | Steel, crafted |
|---|---|---|---|---|
| Parcels on the line | 40 | 40 | 40 | 40 |
| Joints that a motor moves | 10 | 250 | 0 | 0 |
| **Time a step, mean (ms)** | **1.34, 1.34** | **0.96, 1.05** | **2.68** | **2.79** |
| ... physics (ms) | 0.42 | 0.46-0.50 | | |
| ... carrying the parcels (ms) | 0.73 | 0.31-0.34 | | |
| As fast as it goes | x1.50 | x1.9-2.1 | x0.74 | x0.72 |
| Paced at real time | x1.00 | x1.00 | x0.77 | x0.75 |
| Build and first steps (s) | 1.1-1.6 | 3.0 | 6.1 | 8.4 |
| RAM (MB) | 92 | 93 | 538 | 544 |
| Parcels in the bins | 52 | 53 | 55 | 55 |

![The time a step takes against the parcels on the line](results/step_time.png)

**In MuJoCo the crafted line takes about a quarter less time a step than the library's; in Steel the two cost about the same.** Its 240 wheels, each a
body on a joint with a motor, still make its physics a little slower; carrying the parcels, in C for the crafted wheels and in Python for the
library's wheel sorter, more than makes up for it. MuJoCo keeps up with real time with a third (library) to a half (crafted) of the time to
spare on average, though 3 % of the scans take longer than their 4 ms. Steel does not keep up with either.

**Only what a parcel can touch collides** in the crafted machines (the wheel diverter 26 shapes, not 57). The runs before that, with every part
colliding, are in `results/all_parts_collide/`:

| MuJoCo, time a step (ms) | library | crafted | crafted / library |
|---|---|---|---|
| every part collides | 1.47, 1.48 | 1.31, 1.67 | 1.01 |
| only the chosen parts | 1.34, 1.34 | 0.96, 1.05 | 0.75 |

The library's machines did not change, yet ran 9 % faster the second time: that much is the computer. Side by side at the same moment, on a
line still filling, the chosen parts alone made a step 11 % faster (1.05 and 1.04 ms, then 0.92 and 0.94).

## What this line showed (fixed 2026-12-29)

Before, the crafted line did not start, and was slow:

| | before | now |
|---|---|---|
| Starting | failed: the state message was 95 KB, a topic takes 64 KB | the parts of equal machines are sent once |
| Building it (s) | 74: every machine read its files again, twice | 2-3: each file read once |
| A step, the first 6 s (ms) | 2.48 (library: 1.10) | 1.21 (library: 0.91) |

A machine whose motors and joints are at rest is now passed over (robotnode/flow/flow.py, `Unit.rest`). With that alone five example lines gave
the same numbers to the last bit in MuJoCo. A second change, which lets a joint creep by 0.001 deg before its machine is worked out
again, moved parcels by 2.5 mm at most in three lines checked; their counts stayed the same.

## Limits

One computer, one layout, no robots, fieldbus or page open. The crafted machines are plain shapes: real CAD with many collision parts costs
more. The bodies message (every moving part drawn) still has the 64 KB limit: with this layout 18 modules (180 m) start, 20 do not.
