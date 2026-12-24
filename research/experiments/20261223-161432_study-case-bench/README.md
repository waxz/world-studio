# study-case-bench

**Question:** Which arm does this job: light items up to 2 kg, two shifts?

## What it says

- Calculated. Assumed: gripper mass, places, holding times, turn, waiting pose checked by simple distances only.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-161432_study-case-bench
- **Question:** Which arm does this job: light items up to 2 kg, two shifts?
- **Started:** 2026-12-23T16:14:32-05:00
- **Duration:** 48.7 s
- **Command:** tools/study_case.py ranking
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
  "reBot": {},
  "spring": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0
  },
  "wrist": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0
  },
  "belt": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 60.0
  },
  "bars": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.0,
   "parts": 0.25,
   "usd": 80.0,
   "window": [
    28,
    153
   ]
  },
  "J2 N13.5": {
   "d": {
    "m2": "robstride_rs06@13.5"
   }
  },
  "J2 J8009P": {
   "d": {
    "m2": "damiao_dm_j8009p_2ec"
   }
  },
  "J4 N12.5": {
   "d": {
    "m4": "robstride_rs00@12.5"
   }
  },
  "J4 J4340P": {
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v"
   }
  },
  "walls": {
   "d": {
    "wu": 0.7,
    "wf": 0.7
   }
  },
  "J1 RS00": {
   "d": {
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
  "wrist + spring + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "m1": "robstride_rs00"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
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
  },
  "J2 J8009P + J4 J4340P + J1 RS00": {
   "d": {
    "m2": "damiao_dm_j8009p_2ec",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   }
  },
  "spring + J1 RS00": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m1": "robstride_rs00"
   }
  },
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
  "wrist + J2 J8009P + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "m2": "damiao_dm_j8009p_2ec",
    "m1": "robstride_rs00"
   },
   "usd": 90.0
  },
  "wrist + belt + J4 N12.5 + J1 RS00": {
   "d": {
    "wrist_at": "elbow",
    "elbow_at": "shoulder",
    "m4": "robstride_rs00@12.5",
    "m1": "robstride_rs00"
   },
   "usd": 150.0,
   "ground": true,
   "loss": 0.1,
   "parts": 0.3
  },
  "bars + wrist + J4 N12.5 + J1 RS00": {
   "d": {
    "elbow_at": "shoulder",
    "wrist_at": "elbow",
    "m4": "robstride_rs00@12.5",
    "m1": "robstride_rs00"
   },
   "ground": true,
   "loss": 0.0,
   "parts": 0.25,
   "usd": 170.0,
   "window": [
    28,
    153
   ]
  }
 }
}
```

## Do it again

```
python tools/exprec.py verify 20261223-161432_study-case-bench
python tools/exprec.py rerun 20261223-161432_study-case-bench
```
