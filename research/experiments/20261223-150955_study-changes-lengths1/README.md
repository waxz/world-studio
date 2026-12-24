# study-changes-lengths1

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: lengths1

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm x 0.8 | 2.429 | kg | +3.1 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm x 0.9 | 2.39 | kg | +1.4 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm x 1.1 | 2.317 | kg | -1.7 % | p10 of `outer.load_kg` |
| Load, 85 % torque | upper arm x 1.2 | 2.28 | kg | -3.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm x 0.8 | 2.356 | kg | -0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm x 0.9 | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm x 1.1 | 2.353 | kg | -0.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | forearm x 1.2 | 2.356 | kg | -0.0 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm x 0.8 | 1.43 | kg | +1.2 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm x 0.9 | 1.446 | kg | +2.4 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm x 1.1 | 1.412 | kg | -0.1 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | upper arm x 1.2 | 1.387 | kg | -1.8 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm x 0.8 | 1.501 | kg | +6.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm x 0.9 | 1.555 | kg | +10.1 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm x 1.1 | 1.301 | kg | -7.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | forearm x 1.2 | 1.144 | kg | -19.0 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm x 0.8 | 140.8 | mm | -2.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm x 0.9 | 142.3 | mm | -1.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm x 1.1 | 146.3 | mm | +1.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | upper arm x 1.2 | 145.3 | mm | +0.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm x 0.8 | 143.5 | mm | -0.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm x 0.9 | 143.5 | mm | -0.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm x 1.1 | 144.5 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | forearm x 1.2 | 145.7 | mm | +0.9 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-150955_study-changes-lengths1
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: lengths1
- **Started:** 2026-12-23T15:09:55-05:00
- **Duration:** 69.5 s
- **Command:** tools/study_changes.py lengths1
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
 "group": "lengths1",
 "changes": {
  "reBot": {},
  "upper arm x 0.8": {
   "d": {
    "lu": 0.8
   }
  },
  "upper arm x 0.9": {
   "d": {
    "lu": 0.9
   }
  },
  "upper arm x 1.1": {
   "d": {
    "lu": 1.1
   }
  },
  "upper arm x 1.2": {
   "d": {
    "lu": 1.2
   }
  },
  "forearm x 0.8": {
   "d": {
    "lf": 0.8
   }
  },
  "forearm x 0.9": {
   "d": {
    "lf": 0.9
   }
  },
  "forearm x 1.1": {
   "d": {
    "lf": 1.1
   }
  },
  "forearm x 1.2": {
   "d": {
    "lf": 1.2
   }
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-150955_study-changes-lengths1
python tools/exprec.py rerun 20261223-150955_study-changes-lengths1
```
