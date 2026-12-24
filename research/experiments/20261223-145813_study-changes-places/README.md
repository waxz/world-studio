# study-changes-places

**Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: places

## What it says

- Calculated. Assumed: the cycle, efficiency 0.9 a stage, friction of most motors, prices and masses of added parts. No collisions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, 85 % torque | reBot | 2.357 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | A: elbow motor on the upper arm | 2.503 | kg | +6.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: base side, ideal | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: belt (main) | 2.827 | kg | +20.0 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: bars, 125 deg | 2.84 | kg | +20.5 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: belt, extra loss 0.0 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: belt, extra loss 0.05 | 2.843 | kg | +20.6 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B: belt, extra loss 0.2 | 2.364 | kg | +0.3 % | p10 of `outer.load_kg` |
| Load, 85 % torque | wrist motors at the elbow | 2.622 | kg | +11.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | motor 4 at the elbow, belt | 2.408 | kg | +2.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B belt + motor 4 at the elbow | 2.668 | kg | +13.2 % | p10 of `outer.load_kg` |
| Load, 85 % torque | B belt + wrist motors at the elbow | 2.893 | kg | +22.7 % | p10 of `outer.load_kg` |
| Load of an endless cycle, typical | reBot | 1.412 | kg | +0.0 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | A: elbow motor on the upper arm | 1.359 | kg | -3.8 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: base side, ideal | 1.587 | kg | +12.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: belt (main) | 1.201 | kg | -14.9 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: bars, 125 deg | 1.559 | kg | +10.4 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: belt, extra loss 0.0 | 1.587 | kg | +12.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: belt, extra loss 0.05 | 1.393 | kg | -1.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B: belt, extra loss 0.2 | 0.8153 | kg | -42.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | wrist motors at the elbow | 1.974 | kg | +39.7 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | motor 4 at the elbow, belt | 1.572 | kg | +11.3 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B belt + motor 4 at the elbow | 1.397 | kg | -1.1 % | median of `cycles.load_kg` |
| Load of an endless cycle, typical | B belt + wrist motors at the elbow | 1.922 | kg | +36.0 % | median of `cycles.load_kg` |
| Stop, 2 kg | reBot | 144.4 | mm | +0.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | A: elbow motor on the upper arm | 131.3 | mm | -9.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: base side, ideal | 120.2 | mm | -16.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: belt (main) | 125.5 | mm | -13.1 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: bars, 125 deg | 120.3 | mm | -16.7 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: belt, extra loss 0.0 | 120.4 | mm | -16.6 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: belt, extra loss 0.05 | 122.3 | mm | -15.3 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B: belt, extra loss 0.2 | 178.8 | mm | +23.8 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | wrist motors at the elbow | 124.3 | mm | -13.9 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | motor 4 at the elbow, belt | 150.1 | mm | +4.0 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B belt + motor 4 at the elbow | 136.4 | mm | -5.5 % | p90 of `stops.stop_mm` |
| Stop, 2 kg | B belt + wrist motors at the elbow | 105.1 | mm | -27.2 % | p90 of `stops.stop_mm` |

## Record

- **Run:** 20261223-145813_study-changes-places
- **Question:** What does one change alone do to load, heat, stop, touch, price and mass? Group: places
- **Started:** 2026-12-23T14:58:13-05:00
- **Duration:** 21.9 s
- **Command:** tools/study_changes.py places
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
 "group": "places",
 "changes": {
  "reBot": {},
  "A: elbow motor on the upper arm": {
   "d": {
    "elbow_at": "shoulder"
   },
   "usd": 60.0
  },
  "B: base side, ideal": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true
  },
  "B: belt (main)": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 60.0
  },
  "B: bars, 125 deg": {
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
  "B: belt, extra loss 0.0": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.0,
   "parts": 0.3,
   "usd": 60.0
  },
  "B: belt, extra loss 0.05": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.05,
   "parts": 0.3,
   "usd": 60.0
  },
  "B: belt, extra loss 0.2": {
   "d": {
    "elbow_at": "shoulder"
   },
   "ground": true,
   "loss": 0.2,
   "parts": 0.3,
   "usd": 60.0
  },
  "wrist motors at the elbow": {
   "d": {
    "wrist_at": "elbow"
   },
   "usd": 90.0
  },
  "motor 4 at the elbow, belt": {
   "d": {
    "m4_at": "elbow"
   },
   "usd": 40.0
  },
  "B belt + motor 4 at the elbow": {
   "d": {
    "elbow_at": "shoulder",
    "m4_at": "elbow"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 100.0
  },
  "B belt + wrist motors at the elbow": {
   "d": {
    "elbow_at": "shoulder",
    "wrist_at": "elbow"
   },
   "ground": true,
   "loss": 0.1,
   "parts": 0.3,
   "usd": 150.0
  }
 },
 "left_out_no_room": []
}
```

## Do it again

```
python tools/exprec.py verify 20261223-145813_study-changes-places
python tools/exprec.py rerun 20261223-145813_study-changes-places
```
