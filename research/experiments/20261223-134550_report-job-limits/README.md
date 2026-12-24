# report-job-limits

**Question:** Which motor limits the load on job tasks, what happens to the heat, and which unknown value moves the gain most?

## What it says

- Explains the other two runs; the ranges are assumptions.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Load, all job tasks | reBot RS | 2.687 | kg |  | p10 of `limit.load_kg` |
| Load, all job tasks | on the upper arm | 2.792 | kg |  | p10 of `limit.load_kg` |
| Load, all job tasks | base side | 2.857 | kg |  | p10 of `limit.load_kg` |
| Load, all job tasks | base side, losses | 2.842 | kg |  | p10 of `limit.load_kg` |
| Load, all job tasks | base, losses, motor 4 J4340P | 2.846 | kg |  | p10 of `limit.load_kg` |

## Record

- **Run:** 20261223-134550_report-job-limits
- **Question:** Which motor limits the load on job tasks, what happens to the heat, and which unknown value moves the gain most?
- **Started:** 2026-12-23T13:45:50-05:00
- **Duration:** 20.7 s
- **Command:** tools/report_job_limits.py
- **Code:** commit becb512c62, 24 of 31 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "tasks": 3000,
 "seed": 12,
 "nominal": {
  "rs06_peak": 1,
  "rs00_peak": 1,
  "rs06_inertia": 1,
  "rs00_inertia": 1,
  "rs06_mass": 1,
  "rs00_mass": 1,
  "loss": 0.1,
  "extra_kg": 0.3
 },
 "cases": [
  "nominal {}",
  "rs06_peak {'rs06_peak': 0.9}",
  "rs06_peak {'rs06_peak': 1.1}",
  "rs00_peak {'rs00_peak': 0.9}",
  "rs00_peak {'rs00_peak': 1.1}",
  "rs06_inertia {'rs06_inertia': 0.5}",
  "rs06_inertia {'rs06_inertia': 2}",
  "rs00_inertia {'rs00_inertia': 0.5}",
  "rs00_inertia {'rs00_inertia': 5}",
  "rs00_inertia {'rs00_inertia': 20}",
  "rs06_mass {'rs06_mass': 0.97}",
  "rs06_mass {'rs06_mass': 1.03}",
  "loss {'loss': 0}",
  "loss {'loss': 0.05}",
  "loss {'loss': 0.15}",
  "loss {'loss': 0.2}",
  "extra_kg {'extra_kg': 0.1}",
  "extra_kg {'extra_kg': 0.6}"
 ],
 "torque_share": 0.85
}
```

## Do it again

```
python tools/exprec.py verify 20261223-134550_report-job-limits
python tools/exprec.py rerun 20261223-134550_report-job-limits
```
