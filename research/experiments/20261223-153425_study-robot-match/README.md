# study-robot-match

**Question:** Which existing arms can do which real task, by their published numbers?

## What it says

- A pass means: not excluded by published numbers. Reach 0.65 m and the gripper mass are ASSUMED. Payload definitions differ. Without a price nothing can be said about the price.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261223-153425_study-robot-match
- **Question:** Which existing arms can do which real task, by their published numbers?
- **Started:** 2026-12-23T15:34:25-05:00
- **Duration:** 0.2 s
- **Command:** tools/study_match.py
- **Code:** commit becb512c62, 3 of 3 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "tasks": {
  "Small parts, tester or tray": [
   1.0,
   0.65,
   0,
   "F01: 17 of 19 parts; reach assumed"
  ],
  "Web-shop items, 78 %": [
   2.0,
   0.65,
   0,
   "W01-W03; reach assumed"
  ],
  "Web-shop items, 88 %": [
   5.0,
   0.65,
   0,
   "W03; reach assumed"
  ],
  "Load a small lathe": [
   3.5,
   0.65,
   0,
   "F15 upper part mass; reach assumed"
  ],
  "Serve two lathes": [
   3.5,
   1.0,
   0,
   "F15, J12"
  ],
  "Push in a clip": [
   0.5,
   0.65,
   70,
   "F13, F01; reach assumed"
  ],
  "Sand a surface": [
   0.0,
   0.65,
   48,
   "S07; reach assumed; tool in gripper allowance"
  ],
  "Grocery cases, 90 %": [
   10.6,
   1.44,
   0,
   "W06, W30"
  ]
 },
 "gripper_kg": [
  0.5,
  1.0,
  1.5
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261223-153425_study-robot-match
python tools/exprec.py rerun 20261223-153425_study-robot-match
```
