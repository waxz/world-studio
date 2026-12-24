# study-jaw-job

**Question:** What do the mounts that pass reach in the whole job, with a given jaw angle?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-170319_study-jaw-job
- **Question:** What do the mounts that pass reach in the whole job, with a given jaw angle?
- **Started:** 2026-12-23T17:03:19-05:00
- **Duration:** 56.4 s
- **Command:** tools/study_jaw.py job
- **Code:** commit becb512c62, 25 of 32 source files not committed (copies in code/)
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
 "seed": null,
 "changes": {
  "base +0.2, gripper 0 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {},
   "points": 0
  },
  "base +0.3, gripper 90 deg, J6 before, links x 1.0": {
   "base": 0.3,
   "bend": 90,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.4, gripper 0 deg, J6 before, links x 1.3": {
   "base": 0.4,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 2
  },
  "base +0.4, gripper 60 deg, J6 before, links x 1.0": {
   "base": 0.4,
   "bend": 60,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.4, gripper 45 deg, J6 before, links x 1.2": {
   "base": 0.4,
   "bend": 45,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.3, gripper 60 deg, J6 behind, links x 1.0": {
   "base": 0.3,
   "bend": 60,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.4, gripper 45 deg, J6 behind, links x 1.0": {
   "base": 0.4,
   "bend": 45,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.3, gripper 60 deg, J6 behind, links x 1.1": {
   "base": 0.3,
   "bend": 60,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.4, gripper 45 deg, J6 behind, links x 1.1": {
   "base": 0.4,
   "bend": 45,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.4, gripper 30 deg, J6 behind, links x 1.1": {
   "base": 0.4,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.4, gripper 30 deg, J6 behind, links x 1.2": {
   "base": 0.4,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.3, gripper 90 deg, J6 extra, links x 1.0": {
   "base": 0.3,
   "bend": 90,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.4, gripper 75 deg, J6 extra, links x 1.0": {
   "base": 0.4,
   "bend": 75,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.4, gripper 90 deg, J6 extra, links x 1.0": {
   "base": 0.4,
   "bend": 90,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.3, gripper 0 deg, J6 before, links x 1.2": {
   "base": 0.3,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 2
  },
  "base +0.3, gripper 0 deg, J6 before, links x 1.3": {
   "base": 0.3,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 2
  },
  "base +0.4, gripper 0 deg, J6 before, links x 1.2": {
   "base": 0.4,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 2
  },
  "base +0.5, gripper 0 deg, J6 before, links x 1.2": {
   "base": 0.5,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 2
  },
  "base +0.5, gripper 0 deg, J6 before, links x 1.3": {
   "base": 0.5,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 2
  }
 },
 "angles_deg": [
  0.0,
  29.999999999999996,
  59.99999999999999,
  90.0,
  119.99999999999999,
  150.0
 ],
 "motor7_m": 0.05
}
```

## Do it again

```
python tools/exprec.py verify 20261223-170319_study-jaw-job
python tools/exprec.py rerun 20261223-170319_study-jaw-job
```
