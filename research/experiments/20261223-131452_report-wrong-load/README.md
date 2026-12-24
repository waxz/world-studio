# report-wrong-load

**Question:** How much longer is the stop when the controller assumes a wrong load?

## What it says

- The tool sags to a new rest pose when the load is wrong; that way is counted. No integrator, no delay.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Stop, 90 % of the tasks | reBot RS, assumes 0 kg | 111.9 | mm | +15.2 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 1 kg | 101.8 | mm | +4.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 1.5 kg | 99.33 | mm | +2.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 2 kg | 97.09 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 2.5 kg | 95.06 | mm | -2.1 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | reBot RS, assumes 3 kg | 93.93 | mm | -3.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 0 kg | 100.1 | mm | +3.1 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 1 kg | 81.9 | mm | -15.6 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 1.5 kg | 75.97 | mm | -21.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 2 kg | 70.1 | mm | -27.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 2.5 kg | 72.52 | mm | -25.3 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, assumes 3 kg | 78.87 | mm | -18.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 0 kg | 100.7 | mm | +3.7 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 1 kg | 84.09 | mm | -13.4 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 1.5 kg | 77.59 | mm | -20.1 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 2 kg | 74.25 | mm | -23.5 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 2.5 kg | 74.94 | mm | -22.8 % | p90 of `stops.stop_mm` |
| Stop, 90 % of the tasks | base side, losses, assumes 3 kg | 79.56 | mm | -18.1 % | p90 of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 0 kg | 71.02 | mm | +28.3 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 1 kg | 60.04 | mm | +8.4 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 1.5 kg | 57.33 | mm | +3.5 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 2 kg | 55.36 | mm | +0.0 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 2.5 kg | 55.38 | mm | +0.0 % | median of `stops.stop_mm` |
| Stop, typical task | reBot RS, assumes 3 kg | 57.18 | mm | +3.3 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 0 kg | 66.24 | mm | +19.6 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 1 kg | 54.41 | mm | -1.7 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 1.5 kg | 51.43 | mm | -7.1 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 2 kg | 48.67 | mm | -12.1 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 2.5 kg | 49.76 | mm | -10.1 % | median of `stops.stop_mm` |
| Stop, typical task | base side, assumes 3 kg | 52.7 | mm | -4.8 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 0 kg | 66.55 | mm | +20.2 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 1 kg | 55.14 | mm | -0.4 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 1.5 kg | 52.27 | mm | -5.6 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 2 kg | 49.94 | mm | -9.8 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 2.5 kg | 50.92 | mm | -8.0 % | median of `stops.stop_mm` |
| Stop, typical task | base side, losses, assumes 3 kg | 53.42 | mm | -3.5 % | median of `stops.stop_mm` |

## Record

- **Run:** 20261223-131452_report-wrong-load
- **Question:** How much longer is the stop when the controller assumes a wrong load?
- **Started:** 2026-12-23T13:14:52-05:00
- **Duration:** 5.9 s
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
python tools/exprec.py verify 20261223-131452_report-wrong-load
python tools/exprec.py rerun 20261223-131452_report-wrong-load
```
