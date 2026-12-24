# study-mount

**Question:** How much of the job does the arm reach, and does the height of its base matter?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Share reached | -0.2 | 0.227 |  |  | mean of `reach.reached` |
| Share reached | 0.0 | 0.417 |  |  | mean of `reach.reached` |
| Share reached | 0.2 | 0.533 |  |  | mean of `reach.reached` |
| Share reached | 0.4 | 0.455 |  |  | mean of `reach.reached` |
| Share reached | 0.6 | 0.29 |  |  | mean of `reach.reached` |

## Record

- **Run:** 20261223-153433_study-mount
- **Question:** How much of the job does the arm reach, and does the height of its base matter?
- **Started:** 2026-12-23T15:34:33-05:00
- **Duration:** 21.6 s
- **Command:** tools/study_mount.py
- **Code:** commit becb512c62, 24 of 31 source files not committed (copies in code/)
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
 "base_heights_m": [
  -0.2,
  0.0,
  0.2,
  0.4,
  0.6
 ],
 "tasks": 1000
}
```

## Do it again

```
python tools/exprec.py verify 20261223-153433_study-mount
python tools/exprec.py rerun 20261223-153433_study-mount
```
