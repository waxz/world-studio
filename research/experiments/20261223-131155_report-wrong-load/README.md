# report-wrong-load

**Question:** How much longer is the stop when the controller assumes a wrong load?

## What it says

- The tool sags to a new rest pose when the load is wrong; that way is counted. No integrator, no delay.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Stop, 90 % of the tasks | reBot RS, assumes 0 kg | 110.1 | mm | +16.1 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 1 kg | 99.4 | mm | +4.9 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 1.5 kg | 97.2 | mm | +2.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 2 kg | 94.78 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 2.5 kg | 92.42 | mm | -2.5 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 3 kg | 90.73 | mm | -4.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 0 kg | 103.6 | mm | +9.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 1 kg | 91.5 | mm | -3.5 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 1.5 kg | 88.73 | mm | -6.4 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 2 kg | 86.48 | mm | -8.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 2.5 kg | 84.49 | mm | -10.9 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | arm 1, assumes 3 kg | 84.05 | mm | -11.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 0 kg | 101.3 | mm | +6.9 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 1 kg | 83.79 | mm | -11.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 1.5 kg | 77.78 | mm | -17.9 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 2 kg | 73.72 | mm | -22.2 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 2.5 kg | 74.72 | mm | -21.2 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 3 kg | 80.13 | mm | -15.5 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 0 kg | 102.6 | mm | +8.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 1 kg | 85.45 | mm | -9.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 1.5 kg | 80.03 | mm | -15.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 2 kg | 77.02 | mm | -18.7 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 2.5 kg | 76.82 | mm | -19.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 3 kg | 81.14 | mm | -14.4 % | p90 of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 0 kg | 74.39 | mm | +29.4 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 1 kg | 64.47 | mm | +12.1 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 1.5 kg | 60.38 | mm | +5.0 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 2 kg | 57.49 | mm | +0.0 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 2.5 kg | 57.3 | mm | -0.3 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 3 kg | 60.04 | mm | +4.4 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 0 kg | 68.12 | mm | +18.5 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 1 kg | 59.28 | mm | +3.1 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 1.5 kg | 55.96 | mm | -2.7 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 2 kg | 52.98 | mm | -7.8 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 2.5 kg | 52.77 | mm | -8.2 % | median of `stops.stop_mm` |
| Stop, typical task | arm 1, assumes 3 kg | 55.61 | mm | -3.3 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 0 kg | 68.93 | mm | +19.9 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 1 kg | 57.37 | mm | -0.2 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 1.5 kg | 53.44 | mm | -7.0 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 2 kg | 50.25 | mm | -12.6 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 2.5 kg | 52 | mm | -9.6 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 3 kg | 55.82 | mm | -2.9 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 0 kg | 69.48 | mm | +20.9 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 1 kg | 59.09 | mm | +2.8 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 1.5 kg | 55.48 | mm | -3.5 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 2 kg | 52.97 | mm | -7.9 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 2.5 kg | 54.34 | mm | -5.5 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 3 kg | 57.02 | mm | -0.8 % | median of `stops.stop_mm` |

## Record

- **Run:** 20261223-131155_report-wrong-load
- **Question:** How much longer is the stop when the controller assumes a wrong load?
- **Started:** 2026-12-23T13:11:55-05:00
- **Duration:** 9.4 s
- **Command:** tools/report_load_error.py
- **Code:** commit becb512c62, 21 of 28 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "poses": 3000,
 "pose_seed": 1,
 "true_load_kg": 2.0,
 "assumed_kg": [
  0,
  1,
  1.5,
  2,
  2.5,
  3
 ],
 "speed_m_s": 1.0,
 "kp_joint": [
  300.0,
  450.0,
  300.0,
  60.0,
  60.0,
  30.0
 ],
 "kd_joint": [
  15.0,
  22.0,
  15.0,
  3.0,
  3.0,
  1.5
 ],
 "arms": {
  "reBot RS": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs00",
    "m5": "robstride_rs00",
    "m6": "robstride_rs00",
    "elbow_at": "elbow",
    "wrist_at": "joints",
    "tu": 1.0,
    "tf": 1.0,
    "lu": 1.0,
    "lf": 1.0,
    "la": 1.0,
    "lb": 1.0
   }
  },
  "arm 1": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs00",
    "m5": "robstride_rs00",
    "m6": "damiao_dm_j4310_2ec",
    "elbow_at": "elbow",
    "wrist_at": "joints",
    "tu": 1.0,
    "tf": 1.0,
    "lu": 0.9005255015081735,
    "lf": 1.0317010353372125,
    "la": 0.7658870006699546,
    "lb": 1.277596114920293
   }
  },
  "base side": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs00",
    "m5": "robstride_rs00",
    "m6": "robstride_rs00",
    "elbow_at": "shoulder",
    "wrist_at": "joints",
    "tu": 1.0,
    "tf": 1.0,
    "lu": 1.0,
    "lf": 1.0,
    "la": 1.0,
    "lb": 1.0
   },
   "ground": true
  },
  "base side, losses": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs00",
    "m5": "robstride_rs00",
    "m6": "robstride_rs00",
    "elbow_at": "shoulder",
    "wrist_at": "joints",
    "tu": 1.0,
    "tf": 1.0,
    "lu": 1.0,
    "lf": 1.0,
    "la": 1.0,
    "lb": 1.0
   },
   "ground": true,
   "loss": true
  }
 }
}
```

## Do it again

```
python tools/exprec.py verify 20261223-131155_report-wrong-load
python tools/exprec.py rerun 20261223-131155_report-wrong-load
```
