# report-equal-reach

**Question:** Are the new arms still better at the same tool tasks, at equal reach and at 85 % torque, and how much of the stop comes from the gains alone?

## What it says

- Calculated; ideal controller without delay; losses assumed; no collisions, no end stops. The J4340P turns at most 5.4 rad/s at 24 V: its speed limit is not in the stop.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load in 90 % of the outer tasks | reBot RS | 2.959 | kg | +0.0 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot, upper arm cut | 2.985 | kg | +0.9 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | arm 1 | 3.026 | kg | +2.3 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | arm 2 | 3.66 | kg | +23.7 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | on the upper arm | 3.154 | kg | +6.6 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base side | 3.621 | kg | +22.4 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base side, losses | 3.621 | kg | +22.4 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot, motor 4 RS06 | 2.745 | kg | -7.2 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base, losses, motor 4 J4340P | 3.851 | kg | +30.2 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base, losses, motor 4 RS06 | 3.73 | kg | +26.1 % | p10 of `outer.load_100_kg` |
| Load at 85 % torque | reBot RS | 2.18 | kg | +0.0 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot, upper arm cut | 2.21 | kg | +1.4 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | arm 1 | 2.244 | kg | +2.9 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | arm 2 | 2.797 | kg | +28.3 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | on the upper arm | 2.391 | kg | +9.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side | 2.975 | kg | +36.4 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side, losses | 2.958 | kg | +35.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot, motor 4 RS06 | 1.974 | kg | -9.5 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base, losses, motor 4 J4340P | 3.045 | kg | +39.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base, losses, motor 4 RS06 | 2.924 | kg | +34.1 % | p10 of `outer.load_85_kg` |
| Stop, 90 % of the tasks | reBot RS | 89.91 | mm | +0.0 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot, upper arm cut | 86.38 | mm | -3.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | arm 1 | 81.14 | mm | -9.7 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | arm 2 | 69.23 | mm | -23.0 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | on the upper arm | 82.79 | mm | -7.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side | 72.12 | mm | -19.8 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side, losses | 76.28 | mm | -15.2 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot, motor 4 RS06 | 97.03 | mm | +7.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base, losses, motor 4 J4340P | 74.3 | mm | -17.4 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base, losses, motor 4 RS06 | 80.19 | mm | -10.8 % | p90 of `tasks.stop_100_mm` |
| Stop, typical task | reBot RS | 56.04 | mm | +0.0 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot, upper arm cut | 55.19 | mm | -1.5 % | median of `tasks.stop_100_mm` |
| Stop, typical task | arm 1 | 52.51 | mm | -6.3 % | median of `tasks.stop_100_mm` |
| Stop, typical task | arm 2 | 50.13 | mm | -10.6 % | median of `tasks.stop_100_mm` |
| Stop, typical task | on the upper arm | 54.68 | mm | -2.4 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base side | 49.88 | mm | -11.0 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base side, losses | 53.36 | mm | -4.8 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot, motor 4 RS06 | 58.95 | mm | +5.2 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base, losses, motor 4 J4340P | 52.29 | mm | -6.7 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base, losses, motor 4 RS06 | 56.21 | mm | +0.3 % | median of `tasks.stop_100_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot RS | 134.6 | mm | +0.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot, upper arm cut | 128.3 | mm | -4.7 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | arm 1 | 120.7 | mm | -10.3 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | arm 2 | 96.08 | mm | -28.6 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | on the upper arm | 121.3 | mm | -9.8 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base side | 99.64 | mm | -26.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base side, losses | 108.5 | mm | -19.4 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot, motor 4 RS06 | 152.4 | mm | +13.3 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base, losses, motor 4 J4340P | 104.8 | mm | -22.1 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base, losses, motor 4 RS06 | 116.5 | mm | -13.4 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot RS | 70.98 | mm | +0.0 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot, upper arm cut | 69.11 | mm | -2.6 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | arm 1 | 63.95 | mm | -9.9 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | arm 2 | 58.94 | mm | -17.0 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | on the upper arm | 69 | mm | -2.8 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side | 58.19 | mm | -18.0 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side, losses | 66.57 | mm | -6.2 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot, motor 4 RS06 | 73.89 | mm | +4.1 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base, losses, motor 4 J4340P | 64.78 | mm | -8.7 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base, losses, motor 4 RS06 | 70.67 | mm | -0.4 % | median of `tasks.stop_85_mm` |
| Floor of the gains, 90 % of the tasks | reBot RS | 62.79 | mm | +0.0 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot, upper arm cut | 63 | mm | +0.3 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | arm 1 | 60.59 | mm | -3.5 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | arm 2 | 59.25 | mm | -5.6 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | on the upper arm | 62.09 | mm | -1.1 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base side | 62.74 | mm | -0.1 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base side, losses | 62.87 | mm | +0.1 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot, motor 4 RS06 | 62.62 | mm | -0.3 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base, losses, motor 4 J4340P | 58.52 | mm | -6.8 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base, losses, motor 4 RS06 | 62.65 | mm | -0.2 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot RS | 47.07 | mm | +0.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot, upper arm cut | 47.07 | mm | -0.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | arm 1 | 44.5 | mm | -5.5 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | arm 2 | 43.5 | mm | -7.6 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | on the upper arm | 46.59 | mm | -1.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side | 47.03 | mm | -0.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side, losses | 47.09 | mm | +0.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot, motor 4 RS06 | 46.91 | mm | -0.3 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base, losses, motor 4 J4340P | 43.34 | mm | -7.9 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base, losses, motor 4 RS06 | 47.06 | mm | -0.0 % | median of `tasks.stop_floor_mm` |

## Record

- **Run:** 20261223-131113_report-equal-reach
- **Question:** Are the new arms still better at the same tool tasks, at equal reach and at 85 % torque, and how much of the stop comes from the gains alone?
- **Started:** 2026-12-23T13:11:13-05:00
- **Duration:** 19.8 s
- **Command:** tools/report_reach.py
- **Code:** commit becb512c62, 21 of 28 source files not committed (copies in code/)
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
 "torque_shares": [
  1,
  0.85,
  "unlimited"
 ],
 "upper_arm_factor_equal_reach": 0.8868584965025093,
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
  "reBot, upper arm cut": {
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
    "lu": 0.8868584965025093,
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
  "arm 2": {
   "design": {
    "m1": "cubemars_ak80_9_v3_kv100",
    "m2": "damiao_dm_j8009p_2ec",
    "m3": "robstride_rs06",
    "m4": "robstride_rs00",
    "m5": "cubemars_ake60_8_kv80",
    "m6": "cubemars_ak45_10_v3_kv75",
    "elbow_at": "elbow",
    "wrist_at": "joints",
    "tu": 1.0,
    "tf": 1.0,
    "lu": 0.9253242279026508,
    "lf": 0.9638610763401164,
    "la": 0.7930863746161407,
    "lb": 1.2536855670196374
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
  "reBot, motor 4 RS06": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs06",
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
  },
  "base, losses, motor 4 RS06": {
   "design": {
    "m1": "robstride_rs06",
    "m2": "robstride_rs06",
    "m3": "robstride_rs06",
    "m4": "robstride_rs06",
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
 "losses": {
  "torque": 0.1,
  "mass_kg": 0.3
 },
 "rule": "tasks that every arm reaches, starts that every arm can make"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-131113_report-equal-reach
python tools/exprec.py rerun 20261223-131113_report-equal-reach
```
