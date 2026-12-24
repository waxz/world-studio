# report-job-tasks

**Question:** What does the base-side elbow motor give on tasks drawn from the job, and how many of them does a 125 degree elbow keep?

## What it says

- Calculated; losses assumed; ideal controller without delay; no collisions. This set of tasks was fixed before the run and decides the main claim of research/report.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 90 % of the outer tasks | reBot RS | 3.06 | kg | +0.0 % | p10 of `outer.load_100_kg` |
| Load, 90 % of the outer tasks | on the upper arm | 3.21 | kg | +4.9 % | p10 of `outer.load_100_kg` |
| Load, 90 % of the outer tasks | base side | 3.462 | kg | +13.2 % | p10 of `outer.load_100_kg` |
| Load, 90 % of the outer tasks | base side, losses | 3.462 | kg | +13.2 % | p10 of `outer.load_100_kg` |
| Load, 90 % of the outer tasks | base, losses, motor 4 J4340P | 3.581 | kg | +17.0 % | p10 of `outer.load_100_kg` |
| Load at 85 % torque | reBot RS | 2.31 | kg | +0.0 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | on the upper arm | 2.464 | kg | +6.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side | 2.843 | kg | +23.1 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side, losses | 2.83 | kg | +22.5 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base, losses, motor 4 J4340P | 2.825 | kg | +22.3 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque, typical | reBot RS | 2.752 | kg | +0.0 % | median of `outer.load_85_kg` |
| Load at 85 % torque, typical | on the upper arm | 2.827 | kg | +2.7 % | median of `outer.load_85_kg` |
| Load at 85 % torque, typical | base side | 2.959 | kg | +7.5 % | median of `outer.load_85_kg` |
| Load at 85 % torque, typical | base side, losses | 2.933 | kg | +6.6 % | median of `outer.load_85_kg` |
| Load at 85 % torque, typical | base, losses, motor 4 J4340P | 3.297 | kg | +19.8 % | median of `outer.load_85_kg` |
| Stop, 90 % of the tasks | reBot RS | 98.44 | mm | +0.0 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | on the upper arm | 90.97 | mm | -7.6 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side | 82.05 | mm | -16.6 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side, losses | 85.11 | mm | -13.5 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base, losses, motor 4 J4340P | 84.06 | mm | -14.6 % | p90 of `tasks.stop_100_mm` |
| Stop, typical | reBot RS | 71.75 | mm | +0.0 % | median of `tasks.stop_100_mm` |
| Stop, typical | on the upper arm | 71.6 | mm | -0.2 % | median of `tasks.stop_100_mm` |
| Stop, typical | base side | 65.84 | mm | -8.2 % | median of `tasks.stop_100_mm` |
| Stop, typical | base side, losses | 69.09 | mm | -3.7 % | median of `tasks.stop_100_mm` |
| Stop, typical | base, losses, motor 4 J4340P | 63.1 | mm | -12.1 % | median of `tasks.stop_100_mm` |
| Stop at 85 % torque | reBot RS | 144.5 | mm | +0.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque | on the upper arm | 132.1 | mm | -8.6 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque | base side | 118.5 | mm | -18.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque | base side, losses | 124.4 | mm | -13.9 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque | base, losses, motor 4 J4340P | 125.2 | mm | -13.4 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot RS | 100.8 | mm | +0.0 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | on the upper arm | 99.97 | mm | -0.8 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side | 84.05 | mm | -16.6 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side, losses | 97.01 | mm | -3.7 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base, losses, motor 4 J4340P | 82.23 | mm | -18.4 % | median of `tasks.stop_85_mm` |
| Floor of the gains | reBot RS | 69.29 | mm | +0.0 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains | on the upper arm | 68.99 | mm | -0.4 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains | base side | 69.49 | mm | +0.3 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains | base side, losses | 69.55 | mm | +0.4 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains | base, losses, motor 4 J4340P | 64.93 | mm | -6.3 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot RS | 57.71 | mm | +0.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | on the upper arm | 57.69 | mm | -0.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side | 58.07 | mm | +0.6 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side, losses | 58.07 | mm | +0.6 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base, losses, motor 4 J4340P | 52.77 | mm | -8.6 % | median of `tasks.stop_floor_mm` |

## Record

- **Run:** 20261223-134224_report-job-tasks
- **Question:** What does the base-side elbow motor give on tasks drawn from the job, and how many of them does a 125 degree elbow keep?
- **Started:** 2026-12-23T13:42:24-05:00
- **Duration:** 59.6 s
- **Command:** tools/report_job.py
- **Code:** commit becb512c62, 22 of 29 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "tasks": 9000,
 "seed": 11,
 "starts_per_task": 16,
 "reach_m": [
  0.3,
  0.65
 ],
 "outer_m": [
  0.55,
  0.65
 ],
 "height_m": [
  0,
  0.7
 ],
 "directions": {
  "down": 90,
  "45 down": 45,
  "forward": 0
 },
 "spread_deg": 15,
 "posture": "farthest from the joints' end stops",
 "load_kg": 2.0,
 "speed_m_s": 1.0,
 "step_s": 0.0005,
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
 "losses": {
  "torque": 0.1,
  "mass_kg": 0.3
 },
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
  "on the upper arm": {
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
  },
  "base, losses, motor 4 J4340P": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "damiao_dm_j4340p_2ec_24v",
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
 },
 "rule": "counted: tasks that are reached and directions that every arm can start"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-134224_report-job-tasks
python tools/exprec.py rerun 20261223-134224_report-job-tasks
```
