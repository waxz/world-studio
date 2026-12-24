# study-margin

**Question:** How much worse may the real motors and the spring be before the claim falls?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-155259_study-margin
- **Question:** How much worse may the real motors and the spring be before the claim falls?
- **Started:** 2026-12-23T15:52:59-05:00
- **Duration:** 22.8 s
- **Command:** tools/study_margin.py research/experiments/20261223-155137_study-case-light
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
 "arms": [
  "spring + J4 J4340P + J1 RS00",
  "wrist + spring + J4 J4340P + J1 RS00"
 ],
 "factors": [
  1.0,
  0.99,
  0.98,
  0.97,
  0.96,
  0.95,
  0.94,
  0.93,
  0.92,
  0.91,
  0.9,
  0.89,
  0.88,
  0.87,
  0.86,
  0.85,
  0.84,
  0.83,
  0.82,
  0.81,
  0.8,
  0.79,
  0.78,
  0.77,
  0.76,
  0.75,
  0.74,
  0.73,
  0.72,
  0.71,
  0.7,
  0.69,
  0.68,
  0.67,
  0.66,
  0.65,
  0.64,
  0.63,
  0.62,
  0.61,
  0.6,
  0.59,
  0.58,
  0.57,
  0.56,
  0.55,
  0.54,
  0.53,
  0.52,
  0.51,
  0.5,
  0.49,
  0.48,
  0.47,
  0.46,
  0.45,
  0.44,
  0.43,
  0.42,
  0.41,
  0.4
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261223-155259_study-margin
python tools/exprec.py rerun 20261223-155259_study-margin
```
