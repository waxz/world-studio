# report-equal-reach

**Question:** Are the new arms still better at the same tool tasks, at equal reach and at 85 % torque, and how much of the stop comes from the gains alone?

## What it says

- Calculated; ideal controller without delay; losses assumed; no collisions, no end stops. The J4340P turns at most 5.4 rad/s at 24 V: its speed limit is not in the stop.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load in 90 % of the outer tasks | reBot RS (lengths as now) | 2.63 | kg | +0.0 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | on the upper arm (lengths as now) | 2.879 | kg | +9.5 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base side (lengths as now) | 3.772 | kg | +43.4 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base side, losses (lengths as now) | 3.756 | kg | +42.8 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot, motor 4 RS06 (lengths as now) | 2.409 | kg | -8.4 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base, losses, motor 4 J4340P (lengths as now) | 4.086 | kg | +55.3 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | base, losses, motor 4 RS06 (lengths as now) | 3.965 | kg | +50.8 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot RS (equal reach) | 2.938 | kg | +11.7 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot, upper arm cut (equal reach) | 2.967 | kg | +12.8 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | arm 1 (equal reach) | 2.993 | kg | +13.8 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | reBot RS (strong) | 2.936 | kg | +11.6 % | p10 of `outer.load_100_kg` |
| Load in 90 % of the outer tasks | arm 2 (strong) | 3.635 | kg | +38.2 % | p10 of `outer.load_100_kg` |
| Load at 85 % torque | reBot RS (lengths as now) | 1.87 | kg | +0.0 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | on the upper arm (lengths as now) | 2.126 | kg | +13.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side (lengths as now) | 3.105 | kg | +66.0 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base side, losses (lengths as now) | 3.058 | kg | +63.5 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot, motor 4 RS06 (lengths as now) | 1.661 | kg | -11.2 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base, losses, motor 4 J4340P (lengths as now) | 3.243 | kg | +73.4 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | base, losses, motor 4 RS06 (lengths as now) | 3.119 | kg | +66.8 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot RS (equal reach) | 2.164 | kg | +15.7 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot, upper arm cut (equal reach) | 2.194 | kg | +17.3 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | arm 1 (equal reach) | 2.222 | kg | +18.8 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | reBot RS (strong) | 2.163 | kg | +15.6 % | p10 of `outer.load_85_kg` |
| Load at 85 % torque | arm 2 (strong) | 2.776 | kg | +48.4 % | p10 of `outer.load_85_kg` |
| Stop, 90 % of the tasks | reBot RS (lengths as now) | 100.1 | mm | +0.0 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | on the upper arm (lengths as now) | 90.27 | mm | -9.8 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side (lengths as now) | 70.45 | mm | -29.6 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base side, losses (lengths as now) | 73.35 | mm | -26.7 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot, motor 4 RS06 (lengths as now) | 115.7 | mm | +15.6 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base, losses, motor 4 J4340P (lengths as now) | 72.12 | mm | -27.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | base, losses, motor 4 RS06 (lengths as now) | 77.21 | mm | -22.8 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot RS (equal reach) | 89.62 | mm | -10.4 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot, upper arm cut (equal reach) | 86.14 | mm | -13.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | arm 1 (equal reach) | 81.25 | mm | -18.8 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | reBot RS (strong) | 90.12 | mm | -9.9 % | p90 of `tasks.stop_100_mm` |
| Stop, 90 % of the tasks | arm 2 (strong) | 69.4 | mm | -30.6 % | p90 of `tasks.stop_100_mm` |
| Stop, typical task | reBot RS (lengths as now) | 55.58 | mm | +0.0 % | median of `tasks.stop_100_mm` |
| Stop, typical task | on the upper arm (lengths as now) | 54.26 | mm | -2.4 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base side (lengths as now) | 48.95 | mm | -11.9 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base side, losses (lengths as now) | 50.39 | mm | -9.3 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot, motor 4 RS06 (lengths as now) | 58.14 | mm | +4.6 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base, losses, motor 4 J4340P (lengths as now) | 49.86 | mm | -10.3 % | median of `tasks.stop_100_mm` |
| Stop, typical task | base, losses, motor 4 RS06 (lengths as now) | 52.33 | mm | -5.9 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot RS (equal reach) | 56 | mm | +0.8 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot, upper arm cut (equal reach) | 55.18 | mm | -0.7 % | median of `tasks.stop_100_mm` |
| Stop, typical task | arm 1 (equal reach) | 52.57 | mm | -5.4 % | median of `tasks.stop_100_mm` |
| Stop, typical task | reBot RS (strong) | 56.03 | mm | +0.8 % | median of `tasks.stop_100_mm` |
| Stop, typical task | arm 2 (strong) | 50.28 | mm | -9.5 % | median of `tasks.stop_100_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot RS (lengths as now) | 168.5 | mm | +0.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | on the upper arm (lengths as now) | 141.3 | mm | -16.2 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base side (lengths as now) | 89.27 | mm | -47.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base side, losses (lengths as now) | 99.14 | mm | -41.2 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot, motor 4 RS06 (lengths as now) | 209.8 | mm | +24.5 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base, losses, motor 4 J4340P (lengths as now) | 96.17 | mm | -42.9 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | base, losses, motor 4 RS06 (lengths as now) | 106 | mm | -37.1 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot RS (equal reach) | 133.5 | mm | -20.8 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot, upper arm cut (equal reach) | 128.1 | mm | -24.0 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | arm 1 (equal reach) | 120.8 | mm | -28.3 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | reBot RS (strong) | 135.3 | mm | -19.7 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, 90 % of the tasks | arm 2 (strong) | 96.15 | mm | -42.9 % | p90 of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot RS (lengths as now) | 69.05 | mm | +0.0 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | on the upper arm (lengths as now) | 66.22 | mm | -4.1 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side (lengths as now) | 52.66 | mm | -23.7 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base side, losses (lengths as now) | 56.69 | mm | -17.9 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot, motor 4 RS06 (lengths as now) | 72.66 | mm | +5.2 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base, losses, motor 4 J4340P (lengths as now) | 56.27 | mm | -18.5 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | base, losses, motor 4 RS06 (lengths as now) | 60.35 | mm | -12.6 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot RS (equal reach) | 70.74 | mm | +2.4 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot, upper arm cut (equal reach) | 68.94 | mm | -0.2 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | arm 1 (equal reach) | 63.79 | mm | -7.6 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | reBot RS (strong) | 70.91 | mm | +2.7 % | median of `tasks.stop_85_mm` |
| Stop at 85 % torque, typical | arm 2 (strong) | 58.98 | mm | -14.6 % | median of `tasks.stop_85_mm` |
| Floor of the gains, 90 % of the tasks | reBot RS (lengths as now) | 62.21 | mm | +0.0 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | on the upper arm (lengths as now) | 61.7 | mm | -0.8 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base side (lengths as now) | 62.24 | mm | +0.1 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base side, losses (lengths as now) | 62.23 | mm | +0.0 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot, motor 4 RS06 (lengths as now) | 62.46 | mm | +0.4 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base, losses, motor 4 J4340P (lengths as now) | 58.94 | mm | -5.2 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | base, losses, motor 4 RS06 (lengths as now) | 62.52 | mm | +0.5 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot RS (equal reach) | 62.73 | mm | +0.8 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot, upper arm cut (equal reach) | 63 | mm | +1.3 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | arm 1 (equal reach) | 60.58 | mm | -2.6 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | reBot RS (strong) | 62.76 | mm | +0.9 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, 90 % of the tasks | arm 2 (strong) | 59.29 | mm | -4.7 % | p90 of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot RS (lengths as now) | 46.78 | mm | +0.0 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | on the upper arm (lengths as now) | 46.41 | mm | -0.8 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side (lengths as now) | 46.69 | mm | -0.2 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base side, losses (lengths as now) | 46.71 | mm | -0.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot, motor 4 RS06 (lengths as now) | 47.41 | mm | +1.3 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base, losses, motor 4 J4340P (lengths as now) | 44.59 | mm | -4.7 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | base, losses, motor 4 RS06 (lengths as now) | 47.32 | mm | +1.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot RS (equal reach) | 46.87 | mm | +0.2 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot, upper arm cut (equal reach) | 46.85 | mm | +0.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | arm 1 (equal reach) | 44.42 | mm | -5.1 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | reBot RS (strong) | 47.04 | mm | +0.6 % | median of `tasks.stop_floor_mm` |
| Floor of the gains, typical | arm 2 (strong) | 43.5 | mm | -7.0 % | median of `tasks.stop_floor_mm` |

## Record

- **Run:** 20261223-131409_report-equal-reach
- **Question:** Are the new arms still better at the same tool tasks, at equal reach and at 85 % torque, and how much of the stop comes from the gains alone?
- **Started:** 2026-12-23T13:14:09-05:00
- **Duration:** 25.6 s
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
 "groups": {
  "lengths as now": [
   "reBot RS",
   "on the upper arm",
   "base side",
   "base side, losses",
   "reBot, motor 4 RS06",
   "base, losses, motor 4 J4340P",
   "base, losses, motor 4 RS06"
  ],
  "equal reach": [
   "reBot RS",
   "reBot, upper arm cut",
   "arm 1"
  ],
  "strong": [
   "reBot RS",
   "arm 2"
  ]
 },
 "rule": "in each group: tasks that every arm reaches, starts that every arm can make"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-131409_report-equal-reach
python tools/exprec.py rerun 20261223-131409_report-equal-reach
```
