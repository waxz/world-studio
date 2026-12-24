# report-posture

**Question:** Why do random poses promise a larger load gain of the base-side motor than the job tasks?

## What it says

- The gain is large where the reBot is weak: poses with other shoulder and elbow angles than the job uses.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| reBot, 85 % torque | job tasks | 2.31 | kg |  | p10 of `loads.base_85_kg` |
| reBot, 85 % torque | random, same places and directions | 1.767 | kg |  | p10 of `loads.base_85_kg` |
| reBot, 85 % torque | of these, job-like shoulder and elbow | 2.35 | kg |  | p10 of `loads.base_85_kg` |
| reBot, 85 % torque | other angles, arm over its back | 1.325 | kg |  | p10 of `loads.base_85_kg` |
| reBot, 85 % torque | other angles, arm forward | 0.5448 | kg |  | p10 of `loads.base_85_kg` |
| Base side with losses, 85 % torque | job tasks | 2.83 | kg |  | p10 of `loads.b_loss_85_kg` |
| Base side with losses, 85 % torque | random, same places and directions | 2.838 | kg |  | p10 of `loads.b_loss_85_kg` |
| Base side with losses, 85 % torque | of these, job-like shoulder and elbow | 2.841 | kg |  | p10 of `loads.b_loss_85_kg` |
| Base side with losses, 85 % torque | other angles, arm over its back | 2.835 | kg |  | p10 of `loads.b_loss_85_kg` |
| Base side with losses, 85 % torque | other angles, arm forward | 2.822 | kg |  | p10 of `loads.b_loss_85_kg` |
| reBot, 100 % torque | job tasks | 3.06 | kg |  | p10 of `loads.base_100_kg` |
| reBot, 100 % torque | random, same places and directions | 2.499 | kg |  | p10 of `loads.base_100_kg` |
| reBot, 100 % torque | of these, job-like shoulder and elbow | 3.107 | kg |  | p10 of `loads.base_100_kg` |
| reBot, 100 % torque | other angles, arm over its back | 2.092 | kg |  | p10 of `loads.base_100_kg` |
| reBot, 100 % torque | other angles, arm forward | 1.452 | kg |  | p10 of `loads.base_100_kg` |
| Base side with losses, 100 % torque | job tasks | 3.462 | kg |  | p10 of `loads.b_loss_100_kg` |
| Base side with losses, 100 % torque | random, same places and directions | 3.467 | kg |  | p10 of `loads.b_loss_100_kg` |
| Base side with losses, 100 % torque | of these, job-like shoulder and elbow | 3.476 | kg |  | p10 of `loads.b_loss_100_kg` |
| Base side with losses, 100 % torque | other angles, arm over its back | 3.456 | kg |  | p10 of `loads.b_loss_100_kg` |
| Base side with losses, 100 % torque | other angles, arm forward | 3.451 | kg |  | p10 of `loads.b_loss_100_kg` |

## Record

- **Run:** 20261223-135411_report-posture
- **Question:** Why do random poses promise a larger load gain of the base-side motor than the job tasks?
- **Started:** 2026-12-23T13:54:11-05:00
- **Duration:** 0.1 s
- **Command:** tools/report_posture.py
- **Code:** commit becb512c62, 18 of 25 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "seeds": 48,
 "draws_per_seed": 12000,
 "reach_m": [
  0.55,
  0.65
 ],
 "height_m": [
  0,
  0.7
 ],
 "accel": 2.0,
 "job_run": "20261223-134224_report-job-tasks",
 "limits": "1st to 99th percentile of the job run's shoulder and elbow angle"
}
```

## Do it again

```
python tools/exprec.py verify 20261223-135411_report-posture
python tools/exprec.py rerun 20261223-135411_report-posture
```
