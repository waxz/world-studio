# study-changes-wrists

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: wrists

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist motors at the elbow, extra loss 0.0 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist motors at the elbow, extra loss 0.05 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist motors at the elbow, extra loss 0.1 | 2.55 | kg | +8.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist motors at the elbow, extra loss 0.2 | 2.227 | kg | -5.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, belts over joint 4, signs +1 +1 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, belts over joint 4, signs +1 -1 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, belts over joint 4, signs -1 +1 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, belts over joint 4, signs -1 -1 | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, 0.2 kg of parts more on the forearm | 2.538 | kg | +7.7 % | p10 of `outer.load_kg` |
| Load, 85 % torque | the same, 0.4 kg of parts more on the forearm | 2.455 | kg | +4.2 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist motors at the elbow, extra loss 0.0 | 1.974 | kg | +39.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist motors at the elbow, extra loss 0.05 | 1.892 | kg | +33.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist motors at the elbow, extra loss 0.1 | 1.795 | kg | +27.1 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist motors at the elbow, extra loss 0.2 | 1.562 | kg | +10.6 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, belts over joint 4, signs +1 +1 | 1.964 | kg | +39.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, belts over joint 4, signs +1 -1 | 1.98 | kg | +40.2 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, belts over joint 4, signs -1 +1 | 1.937 | kg | +37.2 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, belts over joint 4, signs -1 -1 | 1.953 | kg | +38.2 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, 0.2 kg of parts more on the forearm | 1.921 | kg | +36.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | the same, 0.4 kg of parts more on the forearm | 1.894 | kg | +34.1 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist motors at the elbow, extra loss 0.0 | 124.3 | mm | -13.9 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist motors at the elbow, extra loss 0.05 | 134.2 | mm | -7.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist motors at the elbow, extra loss 0.1 | 148.1 | mm | +2.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist motors at the elbow, extra loss 0.2 | 202.8 | mm | +40.4 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, belts over joint 4, signs +1 +1 | 126.1 | mm | -12.7 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, belts over joint 4, signs +1 -1 | 124.9 | mm | -13.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, belts over joint 4, signs -1 +1 | 127.1 | mm | -12.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, belts over joint 4, signs -1 -1 | 125.9 | mm | -12.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, 0.2 kg of parts more on the forearm | 128.3 | mm | -11.2 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | the same, 0.4 kg of parts more on the forearm | 133.9 | mm | -7.3 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-152107_study-changes-wrists
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: wrists
- **Started:** 2026-12-23T15:21:07-05:00
- **Duration:** 22.4 s
- **Command:** tools/study_changes.py wrists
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
 "group": "wrists",
 "changes": {
  "reBot": {},
  "wrist motors at the elbow, extra loss 0.0": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "wrist_loss": 0.0
  },
  "wrist motors at the elbow, extra loss 0.05": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "wrist_loss": 0.05
  },
  "wrist motors at the elbow, extra loss 0.1": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "wrist_loss": 0.1
  },
  "wrist motors at the elbow, extra loss 0.2": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "wrist_loss": 0.2
  },
  "the same, belts over joint 4, signs +1 +1": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "couple": [
    1,
    1
   ]
  },
  "the same, belts over joint 4, signs +1 -1": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "couple": [
    1,
    -1
   ]
  },
  "the same, belts over joint 4, signs -1 +1": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "couple": [
    -1,
    1
   ]
  },
  "the same, belts over joint 4, signs -1 -1": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "couple": [
    -1,
    -1
   ]
  },
  "the same, 0.2 kg of parts more on the forearm": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "fore": 0.2
  },
  "the same, 0.4 kg of parts more on the forearm": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0,
   "fore": 0.4
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-152107_study-changes-wrists
python tools/exprec.py rerun 20261223-152107_study-changes-wrists
```
