# study-changes-lengths2

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: lengths2

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist 4-5 x 0.6 | 2.387 | kg | +1.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist 4-5 x 0.8 | 2.363 | kg | +0.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist 4-5 x 1.2 | 2.347 | kg | -0.4 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist 5-6 x 1.2 | 2.364 | kg | +0.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist 5-6 x 1.4 | 2.378 | kg | +0.9 % | p10 of `outer.load_kg` |
| Load, 85 % torque | same reach: upper x 0.8, fore x 1.22 | 2.439 | kg | +3.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | same reach: upper x 0.9, fore x 1.11 | 2.391 | kg | +1.4 % | p10 of `outer.load_kg` |
| Load, 85 % torque | same reach: upper x 1.1, fore x 0.89 | 2.313 | kg | -1.9 % | p10 of `outer.load_kg` |
| Load, 85 % torque | same reach: upper x 1.2, fore x 0.78 | 2.273 | kg | -3.6 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist 4-5 x 0.6 | 1.523 | kg | +7.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist 4-5 x 0.8 | 1.464 | kg | +3.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist 4-5 x 1.2 | 1.348 | kg | -4.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist 5-6 x 1.2 | 1.397 | kg | -1.1 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist 5-6 x 1.4 | 1.378 | kg | -2.5 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | same reach: upper x 0.8, fore x 1.22 | 1.146 | kg | -18.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | same reach: upper x 0.9, fore x 1.11 | 1.328 | kg | -5.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | same reach: upper x 1.1, fore x 0.89 | 1.522 | kg | +7.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | same reach: upper x 1.2, fore x 0.78 | 1.359 | kg | -3.8 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist 4-5 x 0.6 | 128.5 | mm | -11.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist 4-5 x 0.8 | 135.3 | mm | -6.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist 4-5 x 1.2 | 161.5 | mm | +11.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist 5-6 x 1.2 | 146.1 | mm | +1.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist 5-6 x 1.4 | 151 | mm | +4.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | same reach: upper x 0.8, fore x 1.22 | 140.4 | mm | -2.7 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | same reach: upper x 0.9, fore x 1.11 | 142.2 | mm | -1.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | same reach: upper x 1.1, fore x 0.89 | 142.7 | mm | -1.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | same reach: upper x 1.2, fore x 0.78 | 142.6 | mm | -1.3 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-151136_study-changes-lengths2
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: lengths2
- **Started:** 2026-12-23T15:11:36-05:00
- **Duration:** 78.0 s
- **Command:** tools/study_changes.py lengths2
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
 "group": "lengths2",
 "changes": {
  "reBot": {},
  "wrist 4-5 x 0.6": {
   "d": {
    "la": 0.6
   }
  },
  "wrist 4-5 x 0.8": {
   "d": {
    "la": 0.8
   }
  },
  "wrist 4-5 x 1.2": {
   "d": {
    "la": 1.2
   }
  },
  "wrist 5-6 x 1.2": {
   "d": {
    "lb": 1.2
   }
  },
  "wrist 5-6 x 1.4": {
   "d": {
    "lb": 1.4
   }
  },
  "same reach: upper x 0.8, fore x 1.22": {
   "d": {
    "lu": 0.8,
    "lf": 1.2155
   }
  },
  "same reach: upper x 0.9, fore x 1.11": {
   "d": {
    "lu": 0.9,
    "lf": 1.1081
   }
  },
  "same reach: upper x 1.1, fore x 0.89": {
   "d": {
    "lu": 1.1,
    "lf": 0.8907
   }
  },
  "same reach: upper x 1.2, fore x 0.78": {
   "d": {
    "lu": 1.2,
    "lf": 0.7799
   }
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-151136_study-changes-lengths2
python tools/exprec.py rerun 20261223-151136_study-changes-lengths2
```
