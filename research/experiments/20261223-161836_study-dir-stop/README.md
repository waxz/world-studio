# study-dir-stop

**Question:** How much shorter is the stop with 2 kg, on starts that both arms can make and with torque that falls with speed?

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-161836_study-dir-stop
- **Question:** How much shorter is the stop with 2 kg, on starts that both arms can make and with torque that falls with speed?
- **Started:** 2026-12-23T16:18:36-05:00
- **Duration:** 11.4 s
- **Command:** tools/study_dir.py stop
- **Code:** commit becb512c62, 30 of 37 source files not committed (copies in code/)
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
   ],
   "base_m": 0.2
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
 "load_kg": 2.0,
 "noload_rpm": {
  "robstride_rs06": 480,
  "robstride_rs00": 315,
  "damiao_dm_j4340p_2ec_24v": 52,
  "damiao_dm_j4340p_2ec_48v": 100
 },
 "seed": null,
 "line": "peak x (1 - speed / no-load speed), in braking too"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-161836_study-dir-stop
python tools/exprec.py rerun 20261223-161836_study-dir-stop
```
