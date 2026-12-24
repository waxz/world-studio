# seven-joints

**Question:** What does a seventh joint give, and what does the elbow's position decide?

## What it says

- No collision check. Best of 24 random starts for each arm. OpenArm in another work zone: do not compare its load with the reBot's.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Random tool poses reached | reBot, 6 joints | 13.98 | % | +0.0 % | share>=1 of `reach.reached` |
| Random tool poses reached | reBot, 7 joints, RS06 | 28.01 | % | +100.3 % | share>=1 of `reach.reached` |
| Random tool poses reached | reBot, 7 joints, RS00 | 27.73 | % | +98.3 % | share>=1 of `reach.reached` |
| Load in 90 % of the shared tasks | reBot, 6 joints | 3.258 | kg | +0.0 % | p10 of `shared.load_kg` |
| Load in 90 % of the shared tasks | reBot, 7 joints, RS06 | 4.406 | kg | +35.2 % | p10 of `shared.load_kg` |
| Load in 90 % of the shared tasks | reBot, 7 joints, RS00 | 3.458 | kg | +6.1 % | p10 of `shared.load_kg` |
| Load, typical shared task | reBot, 6 joints | 4.233 | kg | +0.0 % | median of `shared.load_kg` |
| Load, typical shared task | reBot, 7 joints, RS06 | 6.483 | kg | +53.2 % | median of `shared.load_kg` |
| Load, typical shared task | reBot, 7 joints, RS00 | 4.799 | kg | +13.4 % | median of `shared.load_kg` |
| Load with the worst elbow position, typical task | OpenArm 2.0 | 9.517 | kg |  | median of `elbow.least_kg` |
| Load with the worst elbow position, typical task | reBot, 7 joints, RS00 | 2.709 | kg |  | median of `elbow.least_kg` |
| Load with the worst elbow position, typical task | reBot, 7 joints, RS06 | 5.157 | kg |  | median of `elbow.least_kg` |
| Load with the random elbow position, typical task | OpenArm 2.0 | 10.77 | kg |  | median of `elbow.random_kg` |
| Load with the random elbow position, typical task | reBot, 7 joints, RS00 | 4.319 | kg |  | median of `elbow.random_kg` |
| Load with the random elbow position, typical task | reBot, 7 joints, RS06 | 6.076 | kg |  | median of `elbow.random_kg` |
| Load with the best elbow position, typical task | OpenArm 2.0 | 13.2 | kg |  | median of `elbow.best_kg` |
| Load with the best elbow position, typical task | reBot, 7 joints, RS00 | 5.782 | kg |  | median of `elbow.best_kg` |
| Load with the best elbow position, typical task | reBot, 7 joints, RS06 | 7.539 | kg |  | median of `elbow.best_kg` |
| Swivel of the elbow, typical task | OpenArm 2.0 | 74.75 | deg |  | median of `elbow.swivel_deg` |
| Swivel of the elbow, typical task | reBot, 7 joints, RS00 | 90.89 | deg |  | median of `elbow.swivel_deg` |
| Swivel of the elbow, typical task | reBot, 7 joints, RS06 | 90.89 | deg |  | median of `elbow.swivel_deg` |

## Record

- **Run:** 20261223-113016_seven-joints
- **Question:** What does a seventh joint give, and what does the elbow's position decide?
- **Started:** 2026-12-23T11:30:16-05:00
- **Duration:** 36.5 s
- **Command:** tools/seven_joints.py
- **Code:** commit becb512c62, 2 of 8 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "tasks_elbow": {
  "seeds": [
   0,
   1,
   2,
   3,
   4,
   5,
   6,
   7,
   8,
   9,
   10,
   11
  ],
  "each": 40
 },
 "zone_m": {
  "OpenArm 2.0": [
   0.25,
   0.5
  ],
  "reBot": [
   0.3,
   0.65
  ]
 },
 "step_rad": 0.03,
 "reach": {
  "seeds": [
   0,
   1,
   2,
   3,
   4,
   5,
   6,
   7,
   8,
   9,
   10,
   11,
   12,
   13,
   14,
   15,
   16,
   17,
   18,
   19,
   20,
   21,
   22,
   23
  ],
  "each": 90,
  "starts": 24,
  "steps": 40
 },
 "roll_joint": {
  "at_m": -0.118,
  "limits_rad": 2.6,
  "housing_kg": 0.15
 },
 "accel": 2.0
}
```

## Do it again

```
python tools/exprec.py verify 20261223-113016_seven-joints
python tools/exprec.py rerun 20261223-113016_seven-joints
```
