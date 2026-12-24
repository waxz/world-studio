# elbow-linkage

**Question:** Is the simple model of a base-side elbow linkage right, and what is left of its gain with losses?

## What it says

- The losses (10 % torque, 0.3 kg, 0.3 N m) are assumed, not measured. The closed loop is checked at rest and at the start of a motion, not over a whole stop.

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|
| Largest error of the holding torque, shoulder | parallelogram 40/40, bars 0 g | 1.157e-09 | N m |  | max of `model.shoulder_nm` |
| Largest error of the holding torque, shoulder | parallelogram 40/40, bars 70 g | 0.08103 | N m |  | max of `model.shoulder_nm` |
| Largest error of the holding torque, shoulder | four-bar 40/50, bars 0 g | 1.228e-09 | N m |  | max of `model.shoulder_nm` |
| Largest error of the holding torque, shoulder | four-bar 40/50, bars 70 g | 0.08596 | N m |  | max of `model.shoulder_nm` |
| Error of the acceleration, typical | parallelogram 40/40, bars 0 g | 4.283e-07 | % |  | median of `model.accel_pct` |
| Error of the acceleration, typical | parallelogram 40/40, bars 70 g | 0.5156 | % |  | median of `model.accel_pct` |
| Error of the acceleration, typical | four-bar 40/50, bars 0 g | 4.486e-07 | % |  | median of `model.accel_pct` |
| Error of the acceleration, typical | four-bar 40/50, bars 70 g | 0.3549 | % |  | median of `model.accel_pct` |
| Load in 90 % of the poses, outer zone | reBot RS | 2.456 | kg | +0.0 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | base side, ideal | 3.76 | kg | +53.1 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | base side, 10 % loss | 3.747 | kg | +52.5 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | base side, 10 % loss, 0.3 kg, 0.3 N m | 3.747 | kg | +52.5 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | the same, elbow 20 to 145 deg | 3.769 | kg | +53.4 % | p10 of `outer.load_kg` |
| Load in 90 % of the poses, outer zone | the same, elbow 10 to 150 deg | 3.716 | kg | +51.3 % | p10 of `outer.load_kg` |
| Stop with 2 kg, 90 % of the poses | reBot RS | 100.1 | mm | +0.0 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | base side, ideal | 61.55 | mm | -38.5 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | base side, 10 % loss | 67.24 | mm | -32.8 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | base side, 10 % loss, 0.3 kg, 0.3 N m | 67.27 | mm | -32.8 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | the same, elbow 20 to 145 deg | 65.9 | mm | -34.1 % | p90 of `poses.stop_2kg_mm` |
| Stop with 2 kg, 90 % of the poses | the same, elbow 10 to 150 deg | 67.9 | mm | -32.1 % | p90 of `poses.stop_2kg_mm` |

## Record

- **Run:** 20261223-113228_elbow-linkage
- **Question:** Is the simple model of a base-side elbow linkage right, and what is left of its gain with losses?
- **Started:** 2026-12-23T11:32:28-05:00
- **Duration:** 14.8 s
- **Command:** tools/linkage_model.py
- **Code:** commit becb512c62, 3 of 9 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "cranks_mm": {
  "parallelogram": [
   40,
   40
  ],
  "four_bar": [
   40,
   50
  ]
 },
 "upper_arm_m": 0.236,
 "bars_kg": [
  0,
  0.07
 ],
 "check_poses": 200,
 "check_seed": 0,
 "losses": {
  "torque": 0.1,
  "mass_kg": 0.3,
  "friction_nm": 0.3
 },
 "elbow_deg": [
  [
   20,
   145
  ],
  [
   10,
   150
  ]
 ],
 "poses": 6000,
 "pose_seed": 1
}
```

## Do it again

```
python tools/exprec.py verify 20261223-113228_elbow-linkage
python tools/exprec.py rerun 20261223-113228_elbow-linkage
```
