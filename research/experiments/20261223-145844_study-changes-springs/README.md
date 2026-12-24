# study-changes-springs

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: springs

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 0 kg, friction 0 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 0 kg, friction 0.5 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 1 kg, friction 0 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 1 kg, friction 0.25 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 1 kg, friction 0.5 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 1 kg, friction 1.0 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 1 kg, friction 2.9 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 2 kg, friction 0 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring for 2 kg, friction 0.5 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B belt + spring for 0 kg, friction 0.5 | 2.827 | kg | +20.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B belt + spring for 1 kg, friction 0 | 2.827 | kg | +20.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B belt + spring for 1 kg, friction 0.5 | 2.827 | kg | +20.0 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 0 kg, friction 0 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 0 kg, friction 0.5 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 1 kg, friction 0 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 1 kg, friction 0.25 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 1 kg, friction 0.5 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 1 kg, friction 1.0 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 1 kg, friction 2.9 | 1.761 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 2 kg, friction 0 | 1.76 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring for 2 kg, friction 0.5 | 1.76 | kg | +24.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B belt + spring for 0 kg, friction 0.5 | 1.201 | kg | -14.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B belt + spring for 1 kg, friction 0 | 1.201 | kg | -14.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B belt + spring for 1 kg, friction 0.5 | 1.201 | kg | -14.9 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 0 kg, friction 0 | 119.9 | mm | -17.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 0 kg, friction 0.5 | 120.2 | mm | -16.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 1 kg, friction 0 | 118.1 | mm | -18.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 1 kg, friction 0.25 | 118.2 | mm | -18.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 1 kg, friction 0.5 | 118.3 | mm | -18.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 1 kg, friction 1.0 | 118.5 | mm | -17.9 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 1 kg, friction 2.9 | 119.1 | mm | -17.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 2 kg, friction 0 | 117 | mm | -19.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring for 2 kg, friction 0.5 | 117 | mm | -18.9 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B belt + spring for 0 kg, friction 0.5 | 124.9 | mm | -13.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B belt + spring for 1 kg, friction 0 | 124.8 | mm | -13.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B belt + spring for 1 kg, friction 0.5 | 124.9 | mm | -13.5 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-145844_study-changes-springs
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: springs
- **Started:** 2026-12-23T14:58:44-05:00
- **Duration:** 24.2 s
- **Command:** tools/study_changes.py springs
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
 "group": "springs",
 "changes": {
  "reBot": {},
  "spring for 0 kg, friction 0": {
   "spring": {
    "kg": 0,
    "fr": 0
   },
   "usd": 40.0
  },
  "spring for 0 kg, friction 0.5": {
   "spring": {
    "kg": 0,
    "fr": 0.5
   },
   "usd": 40.0
  },
  "spring for 1 kg, friction 0": {
   "spring": {
    "kg": 1,
    "fr": 0
   },
   "usd": 40.0
  },
  "spring for 1 kg, friction 0.25": {
   "spring": {
    "kg": 1,
    "fr": 0.25
   },
   "usd": 40.0
  },
  "spring for 1 kg, friction 0.5": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0
  },
  "spring for 1 kg, friction 1.0": {
   "spring": {
    "kg": 1,
    "fr": 1.0
   },
   "usd": 40.0
  },
  "spring for 1 kg, friction 2.9": {
   "spring": {
    "kg": 1,
    "fr": 2.9
   },
   "usd": 40.0
  },
  "spring for 2 kg, friction 0": {
   "spring": {
    "kg": 2,
    "fr": 0
   },
   "usd": 40.0
  },
  "spring for 2 kg, friction 0.5": {
   "spring": {
    "kg": 2,
    "fr": 0.5
   },
   "usd": 40.0
  },
  "B belt + spring for 0 kg, friction 0.5": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 100.0,
   "spring": {
    "kg": 0,
    "fr": 0.5
   }
  },
  "B belt + spring for 1 kg, friction 0": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 100.0,
   "spring": {
    "kg": 1,
    "fr": 0
   }
  },
  "B belt + spring for 1 kg, friction 0.5": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 100.0,
   "spring": {
    "kg": 1,
    "fr": 0.5
   }
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-145844_study-changes-springs
python tools/exprec.py rerun 20261223-145844_study-changes-springs
```
