# report-draws

**Question:** In how many random draws of the unknown values does the base-side elbow motor keep its gain in load and stop?

## What it says

- The ranges are assumptions, not measured spreads. Errors of the model itself (bending, play, delay, collisions) are not drawn.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| load change, p10 of the draws | all | 36 | % |  | p10 of `draws.load_change_pct` |
| load change, median of the draws | all | 59.29 | % |  | median of `draws.load_change_pct` |
| load change, p90 of the draws | all | 94.85 | % |  | p90 of `draws.load_change_pct` |
| stop change, p10 of the draws | all | -46.86 | % |  | p10 of `draws.stop_change_pct` |
| stop change, median of the draws | all | -31.34 | % |  | median of `draws.stop_change_pct` |
| stop change, p90 of the draws | all | -20.01 | % |  | p90 of `draws.stop_change_pct` |
| typical change, p10 of the draws | all | -17.71 | % |  | p10 of `draws.typical_change_pct` |
| typical change, median of the draws | all | -10.04 | % |  | median of `draws.typical_change_pct` |
| typical change, p90 of the draws | all | -5.023 | % |  | p90 of `draws.typical_change_pct` |

## Record

- **Run:** 20261223-131752_report-draws
- **Question:** In how many random draws of the unknown values does the base-side elbow motor keep its gain in load and stop?
- **Started:** 2026-12-23T13:17:52-05:00
- **Duration:** 24.8 s
- **Command:** tools/report_draws.py
- **Code:** commit becb512c62, 21 of 28 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "draws": 200,
 "poses": 700,
 "pose_seed": 5,
 "peak": [
  0.9,
  1.1
 ],
 "mass": [
  0.97,
  1.03
 ],
 "inertia": [
  0.5,
  2.0
 ],
 "inertia_rs00": [
  0.5,
  20.0
 ],
 "driver_share": [
  0.8,
  1.0
 ],
 "loss": [
  0.05,
  0.2
 ],
 "extra_kg": [
  0.1,
  0.6
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261223-131752_report-draws
python tools/exprec.py rerun 20261223-131752_report-draws
```
