# study-mounts-sure

**Question:** How far may the motor data be wrong on the new mounts?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-171216_study-mounts-sure
- **Question:** How far may the motor data be wrong on the new mounts?
- **Started:** 2026-12-23T17:12:16-05:00
- **Duration:** 88.1 s
- **Command:** tools/study_mounts.py sure
- **Code:** commit becb512c62, 33 of 40 source files not committed (copies in code/)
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
   ],
   "base_m": 0.2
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
 "arms": {
  "old motors | long": {
   "base": 0.3,
   "bend": 75,
   "j6": "before",
   "jaw": 1,
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "usd": 0.0
  },
  "set A | long": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.3,
    "lf": 1.3
   },
   "base": 0.3,
   "bend": 75,
   "j6": "before",
   "jaw": 1
  },
  "set B | long": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.3,
    "lf": 1.3
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "base": 0.3,
   "bend": 75,
   "j6": "before",
   "jaw": 1
  },
  "old motors | seven": {
   "base": 0.3,
   "bend": 90,
   "j6": "extra",
   "j7": [
    0.31,
    0.05
   ],
   "usd": 125.0,
   "d": {}
  },
  "set A | seven": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 165.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "base": 0.3,
   "bend": 90,
   "j6": "extra",
   "j7": [
    0.31,
    0.05
   ]
  },
  "set B | seven": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "usd": 255.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "base": 0.3,
   "bend": 90,
   "j6": "extra",
   "j7": [
    0.31,
    0.05
   ]
  },
  "old motors | turned": {
   "base": 0.3,
   "bend": 90,
   "j6": "before",
   "d": {},
   "usd": 0.0
  },
  "set A | turned": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "base": 0.3,
   "bend": 90,
   "j6": "before"
  },
  "set B | turned": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "base": 0.3,
   "bend": 90,
   "j6": "before"
  },
  "old motors | straight": {
   "base": 0.2,
   "d": {},
   "usd": 0.0
  },
  "set A | straight": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "base": 0.2
  },
  "set B | straight": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "base": 0.2
  }
 },
 "seed": null,
 "ranges": {
  "peak 0.9-1.1, rated 0.8-1.1": [
   0.9,
   0.8
  ],
  "peak 0.8-1.1, rated 0.7-1.1": [
   0.8,
   0.7
  ],
  "peak 0.8-1.1, rated 0.6-1.1": [
   0.8,
   0.6
  ],
  "peak 0.7-1.1, rated 0.6-1.1": [
   0.7,
   0.6
  ]
 },
 "draws": 1000,
 "names": [
  "set A | long",
  "set A | seven",
  "set B | long",
  "set B | seven"
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261223-171216_study-mounts-sure
python tools/exprec.py rerun 20261223-171216_study-mounts-sure
```
