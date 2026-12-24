# report-brake-ranking

**Question:** Does the order of designs change when only the brake model of the stop changes?

## What it says

- The proportional brake is one possible ideal brake. Calculated; the good set was selected with the controller's stop, so its range is narrow.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Mean rank correlation of the steps | random | 0.771 |  |  | mean of `orders.rank_correlation` |
| Mean rank correlation of the steps | good | 0.7589 |  |  | mean of `orders.rank_correlation` |

## Record

- **Run:** 20261223-131211_report-brake-ranking
- **Question:** Does the order of designs change when only the brake model of the stop changes?
- **Started:** 2026-12-23T13:12:11-05:00
- **Duration:** 66.8 s
- **Command:** tools/report_brakes.py
- **Code:** commit becb512c62, 21 of 28 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "poses": 450,
 "pose_seed": 1,
 "random": 320,
 "design_seed": 11,
 "load_kg": 2.0,
 "min_tasks_pct": 60,
 "kp_joint": [
  300.0,
  450.0,
  300.0,
  60.0,
  60.0,
  30.0
 ],
 "kd_joint": [
  15.0,
  22.0,
  15.0,
  3.0,
  3.0,
  1.5
 ],
 "steps": [
  [
   "brake_mm",
   "controller_mm"
  ],
  [
   "brake_empty_mm",
   "controller_empty_mm"
  ],
  [
   "one_pose_mm",
   "brake_empty_mm"
  ],
  [
   "brake_empty_mm",
   "brake_mm"
  ],
  [
   "controller_mm",
   "stiffer_mm"
  ],
  [
   "one_pose_mm",
   "controller_mm"
  ]
 ],
 "rule": "a design counts if it reaches the least share of the tasks and stops in 90 % of them with every model"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-131211_report-brake-ranking
python tools/exprec.py rerun 20261223-131211_report-brake-ranking
```
