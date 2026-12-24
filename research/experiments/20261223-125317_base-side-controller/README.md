# base-side-controller

**Question:** Is the shorter stop of the base-side elbow motor caused by the mechanics or by a stiffer controller?

## What it says

- Ideal controller without delay; joint end stops and collisions are not in it. Losses are assumed.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Stop, 90 % of the poses | reBot RS, gains at the motors, x 0.5 | 106.1 | mm | +6.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | reBot RS, gains at the motors, x 1 | 100.1 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | reBot RS, gains at the motors, x 2 | 97.62 | mm | -2.4 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | reBot RS, gains at the motors, x 4 | 96.9 | mm | -3.2 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | reBot RS, stiff joints, x 1 | 93.65 | mm | -6.4 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, gains at the motors, x 1 | 61.52 | mm | -38.5 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, losses, gains at the motors, x 1 | 67.29 | mm | -32.7 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, equal gains in the joints, x 0.5 | 91.33 | mm | -8.7 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, equal gains in the joints, x 1 | 70.45 | mm | -29.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, equal gains in the joints, x 2 | 64.74 | mm | -35.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, equal gains in the joints, x 4 | 65 | mm | -35.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, losses, equal gains in the joints, x 0.5 | 92.42 | mm | -7.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, losses, equal gains in the joints, x 1 | 73.35 | mm | -26.7 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, losses, equal gains in the joints, x 2 | 69.71 | mm | -30.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the poses | base side, losses, equal gains in the joints, x 4 | 69.37 | mm | -30.7 % | p90 of `stops.stop_mm` |
| Stop, typical pose | reBot RS, gains at the motors, x 0.5 | 71.65 | mm | +28.9 % | median of `stops.stop_mm` |
| Stop, typical pose | reBot RS, gains at the motors, x 1 | 55.58 | mm | +0.0 % | median of `stops.stop_mm` |
| Stop, typical pose | reBot RS, gains at the motors, x 2 | 50.43 | mm | -9.3 % | median of `stops.stop_mm` |
| Stop, typical pose | reBot RS, gains at the motors, x 4 | 48.79 | mm | -12.2 % | median of `stops.stop_mm` |
| Stop, typical pose | reBot RS, stiff joints, x 1 | 52.52 | mm | -5.5 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, gains at the motors, x 1 | 44.17 | mm | -20.5 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, losses, gains at the motors, x 1 | 46.33 | mm | -16.6 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, equal gains in the joints, x 0.5 | 67.61 | mm | +21.6 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, equal gains in the joints, x 1 | 48.95 | mm | -11.9 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, equal gains in the joints, x 2 | 38.82 | mm | -30.2 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, equal gains in the joints, x 4 | 37.26 | mm | -33.0 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, losses, equal gains in the joints, x 0.5 | 68.05 | mm | +22.4 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, losses, equal gains in the joints, x 1 | 50.39 | mm | -9.3 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, losses, equal gains in the joints, x 2 | 41.89 | mm | -24.6 % | median of `stops.stop_mm` |
| Stop, typical pose | base side, losses, equal gains in the joints, x 4 | 41.37 | mm | -25.6 % | median of `stops.stop_mm` |

## Record

- **Run:** 20261223-125317_base-side-controller
- **Question:** Is the shorter stop of the base-side elbow motor caused by the mechanics or by a stiffer controller?
- **Started:** 2026-12-23T12:53:17-05:00
- **Duration:** 9.3 s
- **Command:** tools/controller_fairness.py
- **Code:** commit becb512c62, 17 of 24 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "poses": 6000,
 "pose_seed": 1,
 "load_kg": 2.0,
 "speed_m_s": 1.0,
 "step_s": 0.0005,
 "kp": [
  300.0,
  450.0,
  300.0,
  60.0,
  60.0,
  30.0
 ],
 "kd": [
  15.0,
  22.0,
  15.0,
  3.0,
  3.0,
  1.5
 ],
 "scales": [
  0.5,
  1,
  2,
  4
 ],
 "losses": {
  "torque": 0.1,
  "mass_kg": 0.3
 },
 "jobs": [
  [
   "reBot RS",
   "motors",
   0.5
  ],
  [
   "reBot RS",
   "motors",
   1
  ],
  [
   "reBot RS",
   "motors",
   2
  ],
  [
   "reBot RS",
   "motors",
   4
  ],
  [
   "reBot RS",
   "stiff",
   1
  ],
  [
   "base side",
   "motors",
   1
  ],
  [
   "base side, losses",
   "motors",
   1
  ],
  [
   "base side",
   "joints",
   0.5
  ],
  [
   "base side",
   "joints",
   1
  ],
  [
   "base side",
   "joints",
   2
  ],
  [
   "base side",
   "joints",
   4
  ],
  [
   "base side, losses",
   "joints",
   0.5
  ],
  [
   "base side, losses",
   "joints",
   1
  ],
  [
   "base side, losses",
   "joints",
   2
  ],
  [
   "base side, losses",
   "joints",
   4
  ]
 ],
 "rule": "only starts that every arm can make (all speeds below 10 rad/s at joints and motors)"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-125317_base-side-controller
python tools/exprec.py rerun 20261223-125317_base-side-controller
```
