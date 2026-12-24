# study-open-arms

**Question:** Do the rules of the design cookbook hold on four published open arms?

## What it says

- reBot B601-RS: claim 2.5 kg (at 70 % of the reach, time not stated); held for ever 0.00 kg, for seconds 4.05 kg, moving 0.90 kg at 70 %
- reBot B601-RS: claim 5.0 kg (short test, distance not stated); held for ever 0.00 kg, for seconds 2.76 kg, moving 0.51 kg at 100 % (assumed)
- reBot B601-DM: claim 1.5 kg (without gripper, at 70 % of the reach, time not stated); held for ever 0.00 kg, for seconds 2.32 kg, moving 0.51 kg at 70 %
- OpenArm 2.0: claim 4.1 kg (1 minute, stretched); held for ever 1.41 kg, for seconds 4.01 kg, moving 2.00 kg at 100 %
- OpenArm 2.0: claim 6.0 kg (a few seconds, stretched); held for ever 1.41 kg, for seconds 4.01 kg, moving 2.00 kg at 100 %
- PAROL6: claim 0.5 kg (lower value, whole workspace); held for ever 0.28 kg, for seconds 0.72 kg, moving 0.00 kg at 100 %
- PAROL6: claim 1.0 kg (upper value, condition not stated); held for ever 0.28 kg, for seconds 0.72 kg, moving 0.00 kg at 100 % (assumed)
- SO-101, 7.4 V: claim 0.5 kg (shop value, no condition); held for ever 0.00 kg, for seconds 0.26 kg, moving 0.08 kg at 100 % (assumed)
- SO-101, 12 V: claim 0.5 kg (shop value, no condition); held for ever 0.03 kg, for seconds 0.52 kg, moving 0.22 kg at 100 % (assumed)
- reBot B601-RS: reach 766 mm; shoulder 15.3 N m from the arm, 18.8 from the load: factor 1.82; halfway estimate +11%; wrist 70% of the arm's part; limited by joint 2
- reBot B601-DM: reach 775 mm; shoulder 12.4 N m from the arm, 11.4 from the load: factor 2.09; halfway estimate +1%; wrist 60% of the arm's part; limited by joint 2
- OpenArm 2.0: reach 606 mm; shoulder 10.5 N m from the arm, 24.4 from the load: factor 1.43; halfway estimate -2%; wrist 65% of the arm's part; limited by joint 4
- PAROL6: reach 411 mm; shoulder 5.9 N m from the arm, 2.0 from the load: factor 3.92; halfway estimate -0%; wrist 67% of the arm's part; limited by joint 2
- SO-101, 7.4 V: reach 411 mm; shoulder 0.9 N m from the arm, 2.0 from the load: factor 1.43; halfway estimate -5%; wrist 64% of the arm's part; limited by joint 2
- SO-101, 12 V: reach 411 mm; shoulder 0.9 N m from the arm, 2.0 from the load: factor 1.43; halfway estimate -5%; wrist 64% of the arm's part; limited by joint 2
- arm reBot, parts 28, blocks 19, sheets 3, holes 432, deep_holes 6, deepest 6.62, corners 104, corners_below_third 26, corner_smallest 0.0478, corner_median 0.462, bends 12, bend_smallest 0.167, bend_median 0.167, m3_threads 50, m3_depth_median 1.58, m3_below_2d 34, m4_threads 3, m4_depth_median 1.86, m4_below_2d 3
- arm OpenArm, parts 36, blocks 21, sheets 8, holes 358, deep_holes 15, deepest 4.4, corners 105, corners_below_third 42, corner_smallest 0.0393, corner_median 0.409, bends 20, bend_smallest 0.75, bend_median 1, m3_threads 59, m3_depth_median 2.17, m3_below_2d 12, m4_threads 17, m4_depth_median 2.12, m4_below_2d 5
- play SO-101, 0.5 deg: median 1.7, 95 % 3.7, largest 11.5 mm
- play SO-101, 1 deg: median 3.4, 95 % 7.3, largest 22.9 mm
- play PAROL6, gearboxes of joints 2, 3, 6: median 0.7, 95 % 1.8, largest 4.1 mm
- printed upper arm PAROL6: drop 0.14 to 0.86 mm, stress below 1.4 MPa
- printed upper arm SO-101: drop 0.07 to 0.54 mm, stress below 1.1 MPa

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-110118_study-open-arms
- **Question:** Do the rules of the design cookbook hold on four published open arms?
- **Started:** 2026-12-24T11:01:18-05:00
- **Duration:** 25.6 s
- **Command:** tools/study_open_arms.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "poses": 20000,
 "reserve": 1.3,
 "acceleration": 8.0
}
```

## Do it again

```
python tools/exprec.py verify 20261224-110118_study-open-arms
python tools/exprec.py rerun 20261224-110118_study-open-arms
```
