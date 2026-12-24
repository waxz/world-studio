# study-reach-single

**Question:** Which change lets the arm reach the places where the tool must point down?

## What it says

- Reach by joint ranges only; collisions with the table, the arm itself or a bin are not checked.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-163034_study-reach-single
- **Question:** Which change lets the arm reach the places where the tool must point down?
- **Started:** 2026-12-23T16:30:34-05:00
- **Duration:** 39.1 s
- **Command:** tools/study_reach.py single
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
  "as sold, base at the table": {
   "base": 0.0
  },
  "base +0.1 m": {
   "base": 0.1
  },
  "base +0.2 m": {
   "base": 0.2
  },
  "base +0.3 m": {
   "base": 0.3
  },
  "base +0.4 m": {
   "base": 0.4
  },
  "base +0.5 m": {
   "base": 0.5
  },
  "base +0.6 m": {
   "base": 0.6
  },
  "upper arm x 1.2": {
   "d": {
    "lu": 1.2
   }
  },
  "upper arm x 1.4": {
   "d": {
    "lu": 1.4
   }
  },
  "forearm x 1.2": {
   "d": {
    "lf": 1.2
   }
  },
  "forearm x 1.4": {
   "d": {
    "lf": 1.4
   }
  },
  "wrist joint 4 to 5 x 0.6": {
   "d": {
    "la": 0.6
   }
  },
  "wrist joint 4 to 5 x 1.4": {
   "d": {
    "la": 1.4
   }
  },
  "wrist joint 5 to 6 x 0.6": {
   "d": {
    "lb": 0.6
   }
  },
  "wrist joint 5 to 6 x 1.4": {
   "d": {
    "lb": 1.4
   }
  },
  "upper arm and forearm x 1.2": {
   "d": {
    "lu": 1.2,
    "lf": 1.2
   }
  },
  "upper arm and forearm x 1.4": {
   "d": {
    "lu": 1.4,
    "lf": 1.4
   }
  },
  "joint 2 from -30 deg": {
   "range": {
    "2": [
     -30,
     180
    ]
   }
  },
  "joint 3 from -30 deg": {
   "range": {
    "3": [
     -30,
     180
    ]
   }
  },
  "joint 4 +-120 deg": {
   "range": {
    "4": [
     -120,
     120
    ]
   }
  },
  "joint 5 +-120 deg": {
   "range": {
    "5": [
     -120,
     120
    ]
   }
  },
  "all joints +-180 deg": {
   "range": {
    "1": [
     -180,
     180
    ],
    "2": [
     -180,
     180
    ],
    "3": [
     -180,
     180
    ],
    "4": [
     -180,
     180
    ],
    "5": [
     -180,
     180
    ],
    "6": [
     -180,
     180
    ]
   }
  },
  "gripper mounted at 30 deg": {
   "bend": 30
  },
  "gripper mounted at 45 deg": {
   "bend": 45
  },
  "gripper mounted at 60 deg": {
   "bend": 60
  },
  "gripper mounted at 90 deg": {
   "bend": 90
  }
 },
 "tries": 24,
 "need": "R6: 90 % of the tool-down places between 0.30 and 0.50 m"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-163034_study-reach-single
python tools/exprec.py rerun 20261223-163034_study-reach-single
```
