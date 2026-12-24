# study-dir-heat

**Question:** What does each arm do in each direction of the tool?

## What it says

- Calculated. Collisions are not checked; the gripper's turn is a mount that has not been drawn.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-163214_study-dir-heat
- **Question:** What does each arm do in each direction of the tool?
- **Started:** 2026-12-23T16:32:14-05:00
- **Duration:** 43.1 s
- **Command:** tools/study_dir.py heat
- **Code:** commit becb512c62, 30 of 37 source files not committed (copies in code/)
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
  "as sold": {
   "d": {}
  },
  "as sold | gripper 90 deg, base +0.3": {
   "bend": 90,
   "base": 0.3,
   "d": {}
  },
  "as sold | gripper 60 deg, base +0.3, links x 1.1": {
   "bend": 60,
   "base": 0.3,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "as sold | links x 1.1": {
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "set A": {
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
  "set A | gripper 90 deg, base +0.3": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   },
   "bend": 90,
   "base": 0.3
  },
  "set A | gripper 60 deg, base +0.3, links x 1.1": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.1,
    "lf": 1.1
   },
   "bend": 60,
   "base": 0.3
  },
  "set A | links x 1.1": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "set B": {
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
  },
  "set B | gripper 90 deg, base +0.3": {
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
   "bend": 90,
   "base": 0.3
  },
  "set B | gripper 60 deg, base +0.3, links x 1.1": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.1,
    "lf": 1.1
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "bend": 60,
   "base": 0.3
  },
  "set B | links x 1.1": {
   "d": {
    "wrist_at": "elbow",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00",
    "lu": 1.1,
    "lf": 1.1
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  }
 },
 "seed": null
}
```

## Do it again

```
python tools/exprec.py verify 20261223-163214_study-dir-heat
python tools/exprec.py rerun 20261223-163214_study-dir-heat
```
