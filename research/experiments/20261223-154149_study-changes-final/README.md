# study-changes-final

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: final

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring + J4 J4340P | 3.533 | kg | +49.9 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring + J4 J4340P + J1 RS00 | 3.533 | kg | +49.9 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist + spring + J4 J4340P + J1 RS00 | 4.048 | kg | +71.8 % | p10 of `outer.load_kg` |
| Load, 85 % torque | spring + J4 N12.5 + J1 RS00 | 3.282 | kg | +39.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | J2 J8009P + J4 J4340P + J1 RS00 | 2.787 | kg | +18.2 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring + J4 J4340P | 1.738 | kg | +23.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring + J4 J4340P + J1 RS00 | 1.738 | kg | +23.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist + spring + J4 J4340P + J1 RS00 | 2.476 | kg | +75.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | spring + J4 N12.5 + J1 RS00 | 1.756 | kg | +24.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | J2 J8009P + J4 J4340P + J1 RS00 | 1.738 | kg | +23.0 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring + J4 J4340P | 85.43 | mm | -40.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring + J4 J4340P + J1 RS00 | 108.1 | mm | -25.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist + spring + J4 J4340P + J1 RS00 | 92.21 | mm | -36.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | spring + J4 N12.5 + J1 RS00 | 107.9 | mm | -25.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | J2 J8009P + J4 J4340P + J1 RS00 | 110.2 | mm | -23.7 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-154149_study-changes-final
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: final
- **Started:** 2026-12-23T15:41:49-05:00
- **Duration:** 21.1 s
- **Command:** tools/study_changes.py final
- **Code:** commit becb512c62, 26 of 33 source files not committed (copies in code/)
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
 "group": "final",
 "changes": {
  "reBot": {},
  "spring + J4 J4340P": {
   "spring": {
    "kg": 1,
    "fr": 0.5
   },
   "usd": 40.0,
   "d": {
    "m4": "damiao_dm_j4340p_2ec_24v"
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
  "J2 J8009P + J4 J4340P + J1 RS00": {
   "d": {
    "m2": "damiao_dm_j8009p_2ec",
    "m4": "damiao_dm_j4340p_2ec_24v",
    "m1": "robstride_rs00"
   }
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-154149_study-changes-final
python tools/exprec.py rerun 20261223-154149_study-changes-final
```
