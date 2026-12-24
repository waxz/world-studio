# study-joints

**Question:** Do the screws and bearings of the reBot B601-RS hold 2 kg and the motors' peak torque, and can the project's finite-element tool calculate them?

## What it says

- The four M3 screws between elbow motor bracket and forearm plate are the weakest screw joint: they have no pins, and the most loaded one reaches 1.16 of the friction grip with 2 kg at rest and 2.4 at peak motor torque (A2-70, friction 0.15 assumed).
- The base motor's own bearing may have to hold up to 1083 N of pull, because the thrust bearing only pushes. Its rating is not published.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-100922_study-joints
- **Question:** Do the screws and bearings of the reBot B601-RS hold 2 kg and the motors' peak torque, and can the project's finite-element tool calculate them?
- **Started:** 2026-12-24T10:09:22-05:00
- **Duration:** 378.4 s
- **Command:** tools/study_joints.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "friction": 0.15,
 "screw_friction": 0.12,
 "payload_kg": 2,
 "poses": 20000,
 "seed": 1,
 "speed_rad_s": [
  1,
  1,
  1,
  1.5,
  1.5,
  1.5
 ],
 "acceleration_rad_s2": [
  3,
  3,
  3,
  5,
  5,
  5
 ],
 "motor_bearing_behind_face_mm": 8
}
```

## Do it again

```
python tools/exprec.py verify 20261224-100922_study-joints
python tools/exprec.py rerun 20261224-100922_study-joints
```
