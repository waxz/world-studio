# study-jaw-grid-20

**Question:** Which mount reaches the tool-down places also with a given jaw angle?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-165833_study-jaw-grid-20
- **Question:** Which mount reaches the tool-down places also with a given jaw angle?
- **Started:** 2026-12-23T16:58:33-05:00
- **Duration:** 61.1 s
- **Command:** tools/study_jaw.py grid 0.2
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
 "changes": {
  "base +0.2, gripper 0 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {},
   "points": 0
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 2
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 2
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {},
   "points": 2,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 2
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 2
  },
  "base +0.2, gripper 0 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 0,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 2
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {},
   "points": 3,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 3
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.2, gripper 30 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 30,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 3
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.0": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {
    "la": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lb": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {},
   "points": 4,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.1": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.2": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 behind, links x 1.3": {
   "base": 0.2,
   "bend": 30,
   "j6": "behind",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.0": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {
    "la": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {
    "lb": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {},
   "points": 6,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.1": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 6
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.2": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 6
  },
  "base +0.2, gripper 30 deg, J6 extra, links x 1.3": {
   "base": 0.2,
   "bend": 30,
   "j6": "extra",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 6
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {},
   "points": 3,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 3
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.2, gripper 45 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 45,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 3
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.0": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {
    "la": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {
    "lb": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {},
   "points": 4,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.1": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.2": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 behind, links x 1.3": {
   "base": 0.2,
   "bend": 45,
   "j6": "behind",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.0": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {
    "la": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {
    "lb": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {},
   "points": 6,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.1": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 6
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.2": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 6
  },
  "base +0.2, gripper 45 deg, J6 extra, links x 1.3": {
   "base": 0.2,
   "bend": 45,
   "j6": "extra",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 6
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {},
   "points": 3,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 3
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.2, gripper 60 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 60,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 3
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.0": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {
    "la": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {
    "lb": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {},
   "points": 4,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.1": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.2": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 behind, links x 1.3": {
   "base": 0.2,
   "bend": 60,
   "j6": "behind",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.0": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {
    "la": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {
    "lb": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {},
   "points": 6,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.1": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 6
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.2": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 6
  },
  "base +0.2, gripper 60 deg, J6 extra, links x 1.3": {
   "base": 0.2,
   "bend": 60,
   "j6": "extra",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 6
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {},
   "points": 3,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 3
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.2, gripper 75 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 75,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 3
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.0": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {
    "la": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {
    "lb": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {},
   "points": 4,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.1": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.2": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 behind, links x 1.3": {
   "base": 0.2,
   "bend": 75,
   "j6": "behind",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.0": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {
    "la": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {
    "lb": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {},
   "points": 6,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.1": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 6
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.2": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 6
  },
  "base +0.2, gripper 75 deg, J6 extra, links x 1.3": {
   "base": 0.2,
   "bend": 75,
   "j6": "extra",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 6
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.0": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {},
   "points": 1
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {
    "la": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {
    "lb": 0.6
   },
   "points": 3
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {},
   "points": 3,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.1": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 3
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.2": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 3
  },
  "base +0.2, gripper 90 deg, J6 before, links x 1.3": {
   "base": 0.2,
   "bend": 90,
   "j6": "before",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 3
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.0": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {},
   "points": 2
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {
    "la": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {
    "lb": 0.6
   },
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {},
   "points": 4,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.1": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.2": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 behind, links x 1.3": {
   "base": 0.2,
   "bend": 90,
   "j6": "behind",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.0": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {},
   "points": 4
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.0, wrist 4-5 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {
    "la": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.0, wrist 5-6 x 0.6": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {
    "lb": 0.6
   },
   "points": 6
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.0, J4, J5 +-120 deg": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {},
   "points": 6,
   "range": {
    "4": [
     -120,
     120
    ],
    "5": [
     -120,
     120
    ]
   }
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.1": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {
    "lu": 1.1,
    "lf": 1.1
   },
   "points": 6
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.2": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {
    "lu": 1.2,
    "lf": 1.2
   },
   "points": 6
  },
  "base +0.2, gripper 90 deg, J6 extra, links x 1.3": {
   "base": 0.2,
   "bend": 90,
   "j6": "extra",
   "d": {
    "lu": 1.3,
    "lf": 1.3
   },
   "points": 6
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
 "motor7_m": 0.05,
 "rule": "Can the arm also reach a place with a GIVEN angle of the jaws about the tool axis? R6a: any jaw angle (round parts, suction). R6b: box-like parts, the jaws at a given angle (0, 30 .. 150 deg; a half turn is the same grip).\nPlaces and tilt of the tool as in R6 (tool down within 15 deg, 0.30 to 0.50 m, 0 to 0.70 m over the table). Angle 0: jaws across the line from the base to the place. Reach by joint ranges only; no collisions.\nA mount: bend (deg) of the gripper; j6: \"before\" the bracket (bolted on behind motor 6), \"behind\" it (motor 6 turned with the gripper, so that it turns the jaws), \"extra\" (bracket behind motor 6 and a 7th motor at the gripper, which adds 0.05 m).\nRule, fixed before the grid was run: points: bracket 1, motor 6 behind the bracket +1, other wrist length or joint range +2, new links +2, 7th motor +3, base height 0. Fewest points with R6b (mean of the six angles) of 90 % or more; if equal, the one that reaches most of the whole job with a given jaw angle.\nPYTHONPATH=robotnode/src:linkmsg/src python tools/study_jaw.py grid BASE | job | final | check --job tools/study_job_bench.yaml"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-165833_study-jaw-grid-20
python tools/exprec.py rerun 20261223-165833_study-jaw-grid-20
```
