# study-case-draws-1

**Question:** Does the answer for this job hold when motor values, friction and losses are wrong?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-154629_study-case-draws-1
- **Question:** Does the answer for this job hold when motor values, friction and losses are wrong?
- **Started:** 2026-12-23T15:46:29-05:00
- **Duration:** 45.1 s
- **Command:** tools/study_case.py draws 1
- **Code:** commit becb512c62, 29 of 36 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "job": {
  "name": "light items up to 2 kg, two shifts",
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
  "load_kg": 3.0,
  "gripper_kg": 1.0,
  "items": {
   "products": "research/papers/requirements/olist_products.csv",
   "orders": "research/papers/requirements/olist_order_items.csv",
   "max_kg": 2.0
  },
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
   "rest_s": 1.0,
   "totals_s": [
    0,
    6,
    15,
    20
   ]
  }
 },
 "changes": {
  "reBot": {},
  "spring + J4 N12.5 + J1 RS00": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "robstride_rs00@12.5",
    "m1": "robstride_rs00"
   }
  },
  "spring + J4 J4340P + J1 RS00": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   }
  },
  "wrist + spring + J4 N12.5 + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "m4": "robstride_rs00@12.5",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  },
  "wrist + spring + J4 J4340P + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  }
 },
 "part": 1,
 "draws": 15,
 "cycles": 60,
 "stop": "every 5th task"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-154629_study-case-draws-1
python tools/exprec.py rerun 20261223-154629_study-case-draws-1
```
