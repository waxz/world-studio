# study-tube-joint

**Question:** What do the fasteners between plates and tube of the closed links carry at the motors' peak torque, and which fix holds without relying on friction?

## What it says

- At peak torque a screw of the 8 drawn ones must hold 535 N by friction and can hold 352 N (8.8) or 247 N (A2-70). Without any friction, 4 pins would carry 239 N each and 8 pins 610 N.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-103648_study-tube-joint
- **Question:** What do the fasteners between plates and tube of the closed links carry at the motors' peak torque, and which fix holds without relying on friction?
- **Started:** 2026-12-24T10:36:48-05:00
- **Duration:** 91.5 s
- **Command:** tools/study_tube_joint.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "peak_Nm": 36.0,
 "next_motor_Nm": {
  "upper": 36.0,
  "fore": 14.0
 },
 "sideways_N": 48.0,
 "friction": 0.15,
 "second_row_mm": 14.0,
 "mesh_mm": 5.0
}
```

## Do it again

```
python tools/exprec.py verify 20261224-103648_study-tube-joint
python tools/exprec.py rerun 20261224-103648_study-tube-joint
```
