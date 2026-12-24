# study-reach-sets

**Question:** Which change lets the arm reach the places where the tool must point down?

## What it says

- Reach by joint ranges only; collisions with the table, the arm itself or a bin are not checked.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-161320_study-reach-sets
- **Question:** Which change lets the arm reach the places where the tool must point down?
- **Started:** 2026-12-23T16:13:20-05:00
- **Duration:** 32.6 s
- **Command:** tools/study_reach.py sets
- **Code:** commit becb512c62, 24 of 31 source files not committed (copies in code/)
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
 "changes": {
  "base +0.2 m, gripper 0 deg, links x 1.0": {
   "base": 0.2,
   "bend": 0,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.2 m, gripper 0 deg, links x 1.1": {
   "base": 0.2,
   "bend": 0,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.2 m, gripper 0 deg, links x 1.2": {
   "base": 0.2,
   "bend": 0,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.2 m, gripper 45 deg, links x 1.0": {
   "base": 0.2,
   "bend": 45,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.2 m, gripper 45 deg, links x 1.1": {
   "base": 0.2,
   "bend": 45,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.2 m, gripper 45 deg, links x 1.2": {
   "base": 0.2,
   "bend": 45,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.2 m, gripper 60 deg, links x 1.0": {
   "base": 0.2,
   "bend": 60,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.2 m, gripper 60 deg, links x 1.1": {
   "base": 0.2,
   "bend": 60,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.2 m, gripper 60 deg, links x 1.2": {
   "base": 0.2,
   "bend": 60,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.2 m, gripper 90 deg, links x 1.0": {
   "base": 0.2,
   "bend": 90,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.2 m, gripper 90 deg, links x 1.1": {
   "base": 0.2,
   "bend": 90,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.2 m, gripper 90 deg, links x 1.2": {
   "base": 0.2,
   "bend": 90,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.3 m, gripper 0 deg, links x 1.0": {
   "base": 0.3,
   "bend": 0,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.3 m, gripper 0 deg, links x 1.1": {
   "base": 0.3,
   "bend": 0,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.3 m, gripper 0 deg, links x 1.2": {
   "base": 0.3,
   "bend": 0,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.3 m, gripper 45 deg, links x 1.0": {
   "base": 0.3,
   "bend": 45,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.3 m, gripper 45 deg, links x 1.1": {
   "base": 0.3,
   "bend": 45,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.3 m, gripper 45 deg, links x 1.2": {
   "base": 0.3,
   "bend": 45,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.3 m, gripper 60 deg, links x 1.0": {
   "base": 0.3,
   "bend": 60,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.3 m, gripper 60 deg, links x 1.1": {
   "base": 0.3,
   "bend": 60,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.3 m, gripper 60 deg, links x 1.2": {
   "base": 0.3,
   "bend": 60,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.3 m, gripper 90 deg, links x 1.0": {
   "base": 0.3,
   "bend": 90,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.3 m, gripper 90 deg, links x 1.1": {
   "base": 0.3,
   "bend": 90,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.3 m, gripper 90 deg, links x 1.2": {
   "base": 0.3,
   "bend": 90,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.4 m, gripper 0 deg, links x 1.0": {
   "base": 0.4,
   "bend": 0,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.4 m, gripper 0 deg, links x 1.1": {
   "base": 0.4,
   "bend": 0,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.4 m, gripper 0 deg, links x 1.2": {
   "base": 0.4,
   "bend": 0,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.4 m, gripper 45 deg, links x 1.0": {
   "base": 0.4,
   "bend": 45,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.4 m, gripper 45 deg, links x 1.1": {
   "base": 0.4,
   "bend": 45,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.4 m, gripper 45 deg, links x 1.2": {
   "base": 0.4,
   "bend": 45,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.4 m, gripper 60 deg, links x 1.0": {
   "base": 0.4,
   "bend": 60,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.4 m, gripper 60 deg, links x 1.1": {
   "base": 0.4,
   "bend": 60,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.4 m, gripper 60 deg, links x 1.2": {
   "base": 0.4,
   "bend": 60,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "base +0.4 m, gripper 90 deg, links x 1.0": {
   "base": 0.4,
   "bend": 90,
   "d": {
    "lu": 1.0,
    "lf": 1.0
   }
  },
  "base +0.4 m, gripper 90 deg, links x 1.1": {
   "base": 0.4,
   "bend": 90,
   "d": {
    "lu": 1.1,
    "lf": 1.1
   }
  },
  "base +0.4 m, gripper 90 deg, links x 1.2": {
   "base": 0.4,
   "bend": 90,
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  }
 },
 "tries": 24,
 "need": "R6: 90 % of the tool-down places between 0.30 and 0.50 m"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-161320_study-reach-sets
python tools/exprec.py rerun 20261223-161320_study-reach-sets
```
