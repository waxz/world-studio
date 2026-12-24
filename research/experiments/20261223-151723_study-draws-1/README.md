# study-draws-1

**Question:** Do the best changes stay best when motor values, friction, losses and prices are wrong?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Change of load | spring | 28.95 | % |  | median of `draws.load_pct` |
| Change of load | wrist | 11.13 | % |  | median of `draws.load_pct` |
| Change of load | belt | 15.35 | % |  | median of `draws.load_pct` |
| Change of load | bars | 28.78 | % |  | median of `draws.load_pct` |
| Change of load | J2 N13.5 | 28.95 | % |  | median of `draws.load_pct` |
| Change of load | J2 J8009P | 18.95 | % |  | median of `draws.load_pct` |
| Change of load | J4 N12.5 | -0.8331 | % |  | median of `draws.load_pct` |
| Change of load | walls | 2.221 | % |  | median of `draws.load_pct` |
| Change of load | J1 RS00 | 0 | % |  | median of `draws.load_pct` |
| Change of load | motor 4 at the elbow | 2.143 | % |  | median of `draws.load_pct` |
| Change of load | elbow motor on the upper arm | 6.196 | % |  | median of `draws.load_pct` |
| Change of load | J3 AKE80-8 | 0.498 | % |  | median of `draws.load_pct` |
| Change of load | J6 AKE60-8 | 1.557 | % |  | median of `draws.load_pct` |
| Change of load | spring + J4 N12.5 | 48.84 | % |  | median of `draws.load_pct` |
| Change of load | wrist + spring | 31.19 | % |  | median of `draws.load_pct` |
| Change of load | wrist + spring + J4 N12.5 | 50.12 | % |  | median of `draws.load_pct` |
| Change of load | wrist + spring + J1 RS00 | 31.19 | % |  | median of `draws.load_pct` |
| Change of load | wrist + belt + J4 N12.5 | 38.14 | % |  | median of `draws.load_pct` |
| Change of load | wrist + J2 J8009P | 29.25 | % |  | median of `draws.load_pct` |

## Record

- **Run:** 20261223-151723_study-draws-1
- **Question:** Do the best changes stay best when motor values, friction, losses and prices are wrong?
- **Started:** 2026-12-23T15:17:23-05:00
- **Duration:** 45.3 s
- **Command:** tools/study_draws.py 1
- **Code:** commit becb512c62, 27 of 34 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "job": {
  "name": "default pick-and-place job (report version 3)",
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
  "load_kg": 2.0,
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
   "rest_s": 1.0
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
  "motor 4 at the elbow": {
   "d": {
    "m4_at": "elbow"
   },
   "usd": 40.0
  },
  "elbow motor on the upper arm": {
   "d": {
    "elbow_at": "shoulder"
   },
   "usd": 60.0
  },
  "J3 AKE80-8": {
   "d": {
    "m3": "cubemars_ake80_8_kv30"
   }
  },
  "J6 AKE60-8": {
   "d": {
    "m6": "cubemars_ake60_8_kv80"
   }
  },
  "spring + J4 N12.5": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "robstride_rs00@12.5"
   }
  },
  "wrist + spring": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 130.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  },
  "wrist + spring + J4 N12.5": {
   "d": {
    "wrist_at": "elbow",
    "m4": "robstride_rs00@12.5"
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
  "wrist + belt + J4 N12.5": {
   "d": {
    "wrist_at": "elbow",
    "elbow_at": "shoulder",
    "m4": "robstride_rs00@12.5"
   },
   "usd": 150.0,
   "ground": true,
   "loss": 0.1,
   "parts": 0.3
  },
  "wrist + J2 J8009P": {
   "d": {
    "wrist_at": "elbow",
    "m2": "damiao_dm_j8009p_2ec"
   },
   "usd": 90.0
  }
 },
 "draws": 15,
 "part": 1,
 "stop": "every 5th task",
 "cycles": 60
}
```

## Do it again

```
python tools/exprec.py verify 20261223-151723_study-draws-1
python tools/exprec.py rerun 20261223-151723_study-draws-1
```
