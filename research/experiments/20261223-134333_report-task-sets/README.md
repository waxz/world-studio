# report-task-sets

**Question:** Why do random poses give a larger gain for the base-side elbow motor than job tasks?

## What it says

- The filter was chosen after the job run had been seen: this run explains, it does not decide.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Smallest singular value, random poses | all | 0.007589 |  |  | p10 of `poses.singular` |
| Smallest singular value, job tasks | all | 0.06497 |  |  | p10 of `job.singular` |

## Record

- **Run:** 20261223-134333_report-task-sets
- **Question:** Why do random poses give a larger gain for the base-side elbow motor than job tasks?
- **Started:** 2026-12-23T13:43:33-05:00
- **Duration:** 15.5 s
- **Command:** tools/report_sets.py
- **Code:** commit becb512c62, 23 of 30 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "poses": 6000,
 "pose_seed": 1,
 "limit": 0.02,
 "job_tasks": 3000,
 "job_seed": 11,
 "torque_share": 0.85
}
```

## Do it again

```
python tools/exprec.py verify 20261223-134333_report-task-sets
python tools/exprec.py rerun 20261223-134333_report-task-sets
```
