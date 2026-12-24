# study-changes-walls

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: walls

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm wall x 0.5 | 2.363 | kg | +0.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm wall x 0.7 | 2.361 | kg | +0.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm wall x 0.85 | 2.359 | kg | +0.1 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm wall x 1.5 | 2.346 | kg | -0.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm wall x 2.0 | 2.336 | kg | -0.9 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm wall x 0.5 | 2.438 | kg | +3.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm wall x 0.7 | 2.406 | kg | +2.1 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm wall x 0.85 | 2.381 | kg | +1.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm wall x 1.5 | 2.268 | kg | -3.8 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm wall x 2.0 | 2.179 | kg | -7.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | both wall x 0.5 | 2.445 | kg | +3.8 % | p10 of `outer.load_kg` |
| Load, 85 % torque | both wall x 0.7 | 2.41 | kg | +2.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | both wall x 0.85 | 2.383 | kg | +1.1 % | p10 of `outer.load_kg` |
| Load, 85 % torque | both wall x 1.5 | 2.26 | kg | -4.1 % | p10 of `outer.load_kg` |
| Load, 85 % torque | both wall x 2.0 | 2.167 | kg | -8.1 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm wall x 0.5 | 1.412 | kg | -0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm wall x 0.7 | 1.412 | kg | -0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm wall x 0.85 | 1.412 | kg | -0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm wall x 1.5 | 1.415 | kg | +0.2 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm wall x 2.0 | 1.421 | kg | +0.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm wall x 0.5 | 1.508 | kg | +6.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm wall x 0.7 | 1.468 | kg | +3.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm wall x 0.85 | 1.44 | kg | +1.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm wall x 1.5 | 1.318 | kg | -6.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm wall x 2.0 | 1.219 | kg | -13.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | both wall x 0.5 | 1.503 | kg | +6.4 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | both wall x 0.7 | 1.465 | kg | +3.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | both wall x 0.85 | 1.438 | kg | +1.8 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | both wall x 1.5 | 1.322 | kg | -6.4 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | both wall x 2.0 | 1.222 | kg | -13.5 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm wall x 0.5 | 143.9 | mm | -0.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm wall x 0.7 | 144.3 | mm | -0.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm wall x 0.85 | 144.3 | mm | -0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm wall x 1.5 | 144.7 | mm | +0.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm wall x 2.0 | 145.2 | mm | +0.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm wall x 0.5 | 137 | mm | -5.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm wall x 0.7 | 139.3 | mm | -3.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm wall x 0.85 | 141.6 | mm | -2.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm wall x 1.5 | 152.1 | mm | +5.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm wall x 2.0 | 158.4 | mm | +9.7 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | both wall x 0.5 | 136.6 | mm | -5.4 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | both wall x 0.7 | 139.1 | mm | -3.7 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | both wall x 0.85 | 141.4 | mm | -2.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | both wall x 1.5 | 152.8 | mm | +5.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | both wall x 2.0 | 160.4 | mm | +11.1 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-150645_study-changes-walls
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: walls
- **Started:** 2026-12-23T15:06:45-05:00
- **Duration:** 28.4 s
- **Command:** tools/study_changes.py walls
- **Code:** commit becb512c62, 25 of 32 source files not committed (copies in code/)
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
 "group": "walls",
 "changes": {
  "reBot": {},
  "upper arm wall x 0.5": {
   "d": {
    "wu": 0.5
   }
  },
  "upper arm wall x 0.7": {
   "d": {
    "wu": 0.7
   }
  },
  "upper arm wall x 0.85": {
   "d": {
    "wu": 0.85
   }
  },
  "upper arm wall x 1.5": {
   "d": {
    "wu": 1.5
   }
  },
  "upper arm wall x 2.0": {
   "d": {
    "wu": 2.0
   }
  },
  "forearm wall x 0.5": {
   "d": {
    "wf": 0.5
   }
  },
  "forearm wall x 0.7": {
   "d": {
    "wf": 0.7
   }
  },
  "forearm wall x 0.85": {
   "d": {
    "wf": 0.85
   }
  },
  "forearm wall x 1.5": {
   "d": {
    "wf": 1.5
   }
  },
  "forearm wall x 2.0": {
   "d": {
    "wf": 2.0
   }
  },
  "both wall x 0.5": {
   "d": {
    "wu": 0.5,
    "wf": 0.5
   }
  },
  "both wall x 0.7": {
   "d": {
    "wu": 0.7,
    "wf": 0.7
   }
  },
  "both wall x 0.85": {
   "d": {
    "wu": 0.85,
    "wf": 0.85
   }
  },
  "both wall x 1.5": {
   "d": {
    "wu": 1.5,
    "wf": 1.5
   }
  },
  "both wall x 2.0": {
   "d": {
    "wu": 2.0,
    "wf": 2.0
   }
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-150645_study-changes-walls
python tools/exprec.py rerun 20261223-150645_study-changes-walls
```
