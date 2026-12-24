# study-demand

**Question:** How much torque, heat and speed does the job ask of every joint of the reBot, which joint limits what, and how much reserve has each?

## What it says

- Calculated; the cycle's times and turn are assumed; rated torque holds with the maker's cooling plate.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| RMS torque in the cycle, 2 kg | joint 1 | 1.097 | N m |  | median of `cycle.rms_nm` |
| RMS torque in the cycle, 2 kg | joint 2 | 12.24 | N m |  | median of `cycle.rms_nm` |
| RMS torque in the cycle, 2 kg | joint 3 | 11.64 | N m |  | median of `cycle.rms_nm` |
| RMS torque in the cycle, 2 kg | joint 4 | 4.839 | N m |  | median of `cycle.rms_nm` |
| RMS torque in the cycle, 2 kg | joint 5 | 0.415 | N m |  | median of `cycle.rms_nm` |
| RMS torque in the cycle, 2 kg | joint 6 | 0.02262 | N m |  | median of `cycle.rms_nm` |

## Record

- **Run:** 20261223-145538_study-demand
- **Question:** How much torque, heat and speed does the job ask of every joint of the reBot, which joint limits what, and how much reserve has each?
- **Started:** 2026-12-23T14:55:38-05:00
- **Duration:** 28.7 s
- **Command:** tools/study_demand.py
- **Code:** commit becb512c62, 24 of 31 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "job": {
  "name": "default pick-and-place job (report version 3)",
  "places": {
   "radius_m": [
    0.3,
    0.65
   ],
   "outer_m": 0.55,
   "height_m": [
    0.0,
    0.7
   ]
  },
  "directions_deg": {
   "down": 90,
   "45 down": 45,
   "forward": 0
  },
  "spread_deg": 15,
  "tasks": 3000,
  "seed": 12,
  "load_kg": 2.0,
  "speed_m_s": 1.0,
  "accel_m_s2": 2.0,
  "torque_share": 0.85,
  "cycle": {
   "count": 200,
   "seed": 21,
   "turn_deg": [
    30,
    120
   ],
   "hold_pick_s": 0.5,
   "hold_place_s": 0.5,
   "rest_s": 1.0
  }
 },
 "arm": {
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
 },
 "cuts": [
  0.3,
  0.4,
  0.5,
  0.6,
  0.7,
  0.8,
  0.9
 ],
 "raised": 1.5,
 "speed_limit": "rated speed at rated voltage"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-145538_study-demand
python tools/exprec.py rerun 20261223-145538_study-demand
```
