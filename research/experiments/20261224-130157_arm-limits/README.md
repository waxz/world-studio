# arm-limits

**Question:** Under which load, distance and duration does each of five open arms work, and which change helps it most?

## What it says

- reBot B601-RS: reach 0.766 m; 50 %: rated 0.00, median pose 0.85, peak 4.29 kg, joint 4; 70 %: rated 0.00, median pose 0.00, peak 4.10 kg, joint 2; 85 %: rated 0.00, median pose 0.00, peak 3.27 kg, joint 2; 100 %: rated 0.00, median pose 0.00, peak 2.76 kg, joint 2
- reBot B601-RS, 70 %, spring carries 80 % of the own weight at the shoulder: rated 0.74 (+0.74), peak 4.31 (+0.21) kg
- reBot B601-RS, 70 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 4.52 (+0.41) kg
- reBot B601-RS, 70 %, limiting joint 50 % stronger (joint 2): rated 0.49 (+0.49), peak 4.31 (+0.21) kg
- reBot B601-RS, 100 %, spring carries 80 % of the own weight at the shoulder: rated 0.72 (+0.72), peak 4.26 (+1.50) kg
- reBot B601-RS, 100 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 3.19 (+0.43) kg
- reBot B601-RS, 100 %, limiting joint 50 % stronger (joint 2): rated 0.16 (+0.16), peak 4.26 (+1.50) kg
- reBot B601-RS, 70 %, 0.0 kg: share of time holding, worst pose 0.62, median pose 0.88; above peak in 0.00 of poses; largest torque / rated 1.27
- reBot B601-RS, 70 %, 2.5 kg: share of time holding, worst pose 0.16, median pose 0.21; above peak in 0.00 of poses; largest torque / rated 2.49
- reBot B601-RS, 100 %, 0.0 kg: share of time holding, worst pose 0.52, median pose 0.52; above peak in 0.00 of poses; largest torque / rated 1.39
- reBot B601-RS, 100 %, 2.5 kg: share of time holding, worst pose 0.10, median pose 0.11; above peak in 0.00 of poses; largest torque / rated 3.10
- reBot B601-DM: reach 0.775 m; 50 %: rated 0.00, median pose 0.79, peak 2.36 kg, joint 4; 70 %: rated 0.00, median pose 0.00, peak 2.32 kg, joint 4; 85 %: rated 0.00, median pose 0.00, peak 2.24 kg, joint 2; 100 %: rated 0.00, median pose 0.00, peak 1.92 kg, joint 2
- reBot B601-DM, 70 %, spring carries 80 % of the own weight at the shoulder: rated 0.76 (+0.76), peak 2.32 (+0.00) kg
- reBot B601-DM, 70 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 2.44 (+0.12) kg
- reBot B601-DM, 70 %, limiting joint 50 % stronger (joint 4): rated 0.00 (+0.00), peak 2.85 (+0.54) kg
- reBot B601-DM, 100 %, spring carries 80 % of the own weight at the shoulder: rated 0.75 (+0.75), peak 2.31 (+0.39) kg
- reBot B601-DM, 100 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 2.22 (+0.29) kg
- reBot B601-DM, 100 %, limiting joint 50 % stronger (joint 2): rated 0.14 (+0.14), peak 2.31 (+0.39) kg
- reBot B601-DM, 70 %, 0.0 kg: share of time holding, worst pose 0.59, median pose 0.86; above peak in 0.00 of poses; largest torque / rated 1.30
- reBot B601-DM, 70 %, 1.5 kg: share of time holding, worst pose 0.21, median pose 0.27; above peak in 0.00 of poses; largest torque / rated 2.19
- reBot B601-DM, 100 %, 0.0 kg: share of time holding, worst pose 0.52, median pose 0.53; above peak in 0.00 of poses; largest torque / rated 1.38
- reBot B601-DM, 100 %, 1.5 kg: share of time holding, worst pose 0.14, median pose 0.14; above peak in 0.00 of poses; largest torque / rated 2.64
- OpenArm 2.0: reach 0.606 m; 50 %: rated 1.48, median pose 2.26, peak 4.01 kg, joint 7; 70 %: rated 1.49, median pose 2.19, peak 4.05 kg, joint 7; 85 %: rated 1.54, median pose 2.13, peak 4.02 kg, joint 7; 100 %: rated 1.42, median pose 1.66, peak 4.01 kg, joint 6
- OpenArm 2.0, 70 %, spring carries 80 % of the own weight at the shoulder: rated 1.49 (+0.00), peak 4.05 (+0.00) kg
- OpenArm 2.0, 70 %, wrist and gripper 30 % lighter: rated 1.68 (+0.19), peak 4.10 (+0.05) kg
- OpenArm 2.0, 70 %, limiting joint 50 % stronger (joint 7): rated 1.49 (+0.00), peak 4.05 (+0.01) kg
- OpenArm 2.0, 100 %, spring carries 80 % of the own weight at the shoulder: rated 1.42 (+0.00), peak 4.01 (+0.00) kg
- OpenArm 2.0, 100 %, wrist and gripper 30 % lighter: rated 1.67 (+0.25), peak 4.07 (+0.06) kg
- OpenArm 2.0, 100 %, limiting joint 50 % stronger (joint 6): rated 1.42 (+0.00), peak 4.02 (+0.01) kg
- OpenArm 2.0, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.49
- OpenArm 2.0, 70 %, 4.1 kg: share of time holding, worst pose 0.18, median pose 0.33; above peak in 0.01 of poses; largest torque / rated 2.36
- OpenArm 2.0, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.52
- OpenArm 2.0, 100 %, 4.1 kg: share of time holding, worst pose 0.18, median pose 0.18; above peak in 0.46 of poses; largest torque / rated 2.38
- PAROL6: reach 0.411 m; 50 %: rated 0.89, median pose 1.49, peak 1.33 kg, joint 3; 70 %: rated 0.45, median pose 1.00, peak 1.10 kg, joint 2; 85 %: rated 0.34, median pose 0.60, peak 0.85 kg, joint 2; 100 %: rated 0.28, median pose 0.28, peak 0.72 kg, joint 2
- PAROL6, 70 %, spring carries 80 % of the own weight at the shoulder: rated 0.87 (+0.42), peak 1.31 (+0.21) kg
- PAROL6, 70 %, wrist and gripper 30 % lighter: rated 0.88 (+0.42), peak 1.50 (+0.40) kg
- PAROL6, 70 %, limiting joint 50 % stronger (joint 2): rated 0.87 (+0.42), peak 1.31 (+0.21) kg
- PAROL6, 100 %, spring carries 80 % of the own weight at the shoulder: rated 0.87 (+0.59), peak 1.30 (+0.58) kg
- PAROL6, 100 %, wrist and gripper 30 % lighter: rated 0.58 (+0.30), peak 1.02 (+0.30) kg
- PAROL6, 100 %, limiting joint 50 % stronger (joint 2): rated 0.87 (+0.59), peak 1.30 (+0.58) kg
- PAROL6, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.83
- PAROL6, 70 %, 0.5 kg: share of time holding, worst pose 0.96, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 1.02
- PAROL6, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.84
- PAROL6, 100 %, 0.5 kg: share of time holding, worst pose 0.79, median pose 0.79; above peak in 0.00 of poses; largest torque / rated 1.13
- SO-101, 7.4 V: reach 0.411 m; 50 %: rated 0.00, median pose 0.03, peak 0.51 kg, joint 3; 70 %: rated 0.00, median pose 0.00, peak 0.40 kg, joint 2; 85 %: rated 0.00, median pose 0.00, peak 0.31 kg, joint 2; 100 %: rated 0.00, median pose 0.00, peak 0.26 kg, joint 2
- SO-101, 7.4 V, 70 %, spring carries 80 % of the own weight at the shoulder: rated 0.01 (+0.01), peak 0.51 (+0.11) kg
- SO-101, 7.4 V, 70 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 0.44 (+0.05) kg
- SO-101, 7.4 V, 70 %, limiting joint 50 % stronger (joint 2): rated 0.00 (+0.00), peak 0.51 (+0.11) kg
- SO-101, 7.4 V, 100 %, spring carries 80 % of the own weight at the shoulder: rated 0.01 (+0.01), peak 0.43 (+0.17) kg
- SO-101, 7.4 V, 100 %, wrist and gripper 30 % lighter: rated 0.00 (+0.00), peak 0.30 (+0.04) kg
- SO-101, 7.4 V, 100 %, limiting joint 50 % stronger (joint 2): rated 0.00 (+0.00), peak 0.50 (+0.24) kg
- SO-101, 7.4 V, 70 %, 0.0 kg: share of time holding, worst pose 0.39, median pose 0.66; above peak in 0.00 of poses; largest torque / rated 1.59
- SO-101, 7.4 V, 70 %, 0.5 kg: share of time holding, worst pose 0.05, median pose 0.06; above peak in 0.84 of poses; largest torque / rated 4.51
- SO-101, 7.4 V, 100 %, 0.0 kg: share of time holding, worst pose 0.32, median pose 0.32; above peak in 0.00 of poses; largest torque / rated 1.76
- SO-101, 7.4 V, 100 %, 0.5 kg: share of time holding, worst pose 0.03, median pose 0.03; above peak in 1.00 of poses; largest torque / rated 5.87
- SO-101, 12 V: reach 0.411 m; 50 %: rated 0.13, median pose 0.24, peak 0.87 kg, joint 3; 70 %: rated 0.07, median pose 0.13, peak 0.75 kg, joint 2; 85 %: rated 0.04, median pose 0.07, peak 0.61 kg, joint 2; 100 %: rated 0.03, median pose 0.03, peak 0.52 kg, joint 2
- SO-101, 12 V, 70 %, spring carries 80 % of the own weight at the shoulder: rated 0.18 (+0.11), peak 0.87 (+0.11) kg
- SO-101, 12 V, 70 %, wrist and gripper 30 % lighter: rated 0.12 (+0.05), peak 0.80 (+0.05) kg
- SO-101, 12 V, 70 %, limiting joint 50 % stronger (joint 2): rated 0.18 (+0.11), peak 0.87 (+0.11) kg
- SO-101, 12 V, 100 %, spring carries 80 % of the own weight at the shoulder: rated 0.18 (+0.15), peak 0.69 (+0.17) kg
- SO-101, 12 V, 100 %, wrist and gripper 30 % lighter: rated 0.07 (+0.04), peak 0.56 (+0.04) kg
- SO-101, 12 V, 100 %, limiting joint 50 % stronger (joint 2): rated 0.15 (+0.12), peak 0.86 (+0.35) kg
- SO-101, 12 V, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.80
- SO-101, 12 V, 70 %, 0.5 kg: share of time holding, worst pose 0.20, median pose 0.24; above peak in 0.00 of poses; largest torque / rated 2.26
- SO-101, 12 V, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.88
- SO-101, 12 V, 100 %, 0.5 kg: share of time holding, worst pose 0.12, median pose 0.12; above peak in 0.00 of poses; largest torque / rated 2.93
- Faze4: reach 0.624 m; 50 %: rated 1.31, median pose 2.48, peak 1.91 kg, joint 3; 70 %: rated 0.72, median pose 1.64, peak 1.88 kg, joint 3; 85 %: rated 0.54, median pose 0.96, peak 1.63 kg, joint 2; 100 %: rated 0.48, median pose 0.52, peak 1.42 kg, joint 2
- Faze4, 70 %, spring carries 80 % of the own weight at the shoulder: rated 1.32 (+0.60), peak 1.88 (+0.00) kg
- Faze4, 70 %, wrist and gripper 30 % lighter: rated 1.23 (+0.51), peak 2.16 (+0.28) kg
- Faze4, 70 %, limiting joint 50 % stronger (joint 3): rated 0.72 (+0.00), peak 2.04 (+0.15) kg
- Faze4, 100 %, spring carries 80 % of the own weight at the shoulder: rated 1.32 (+0.84), peak 1.88 (+0.46) kg
- Faze4, 100 %, wrist and gripper 30 % lighter: rated 0.88 (+0.40), peak 1.82 (+0.40) kg
- Faze4, 100 %, limiting joint 50 % stronger (joint 2): rated 1.32 (+0.84), peak 1.88 (+0.46) kg
- Faze4, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.86
- Faze4, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.87
- Faze4, model as published: reach 0.624 m; 50 %: rated 1.68, median pose 3.56, peak 2.24 kg, joint 3; 70 %: rated 1.67, median pose 2.62, peak 2.23 kg, joint 3; 85 %: rated 1.66, median pose 2.07, peak 2.22 kg, joint 3; 100 %: rated 1.66, median pose 1.68, peak 2.22 kg, joint 3
- Faze4, model as published, 70 %, spring carries 80 % of the own weight at the shoulder: rated 1.67 (+0.00), peak 2.23 (+0.00) kg
- Faze4, model as published, 70 %, wrist and gripper 30 % lighter: rated 1.84 (+0.18), peak 2.41 (+0.18) kg
- Faze4, model as published, 70 %, limiting joint 50 % stronger (joint 3): rated 2.41 (+0.74), peak 3.64 (+1.41) kg
- Faze4, model as published, 100 %, spring carries 80 % of the own weight at the shoulder: rated 1.66 (+0.00), peak 2.22 (+0.00) kg
- Faze4, model as published, 100 %, wrist and gripper 30 % lighter: rated 1.83 (+0.17), peak 2.39 (+0.17) kg
- Faze4, model as published, 100 %, limiting joint 50 % stronger (joint 3): rated 1.70 (+0.04), peak 2.63 (+0.42) kg
- Faze4, model as published, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.54
- Faze4, model as published, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.55
- Faze4, motors at rated current: reach 0.624 m; 50 %: rated 1.96, median pose 3.75, peak 2.68 kg, joint 3; 70 %: rated 1.93, median pose 3.37, peak 2.65 kg, joint 3; 85 %: rated 1.93, median pose 2.63, peak 2.64 kg, joint 3; 100 %: rated 1.93, median pose 1.97, peak 2.64 kg, joint 3
- Faze4, motors at rated current, 70 %, spring carries 80 % of the own weight at the shoulder: rated 1.93 (+0.00), peak 2.65 (+0.00) kg
- Faze4, motors at rated current, 70 %, wrist and gripper 30 % lighter: rated 2.21 (+0.28), peak 2.93 (+0.28) kg
- Faze4, motors at rated current, 70 %, limiting joint 50 % stronger (joint 3): rated 3.11 (+1.18), peak 3.90 (+1.25) kg
- Faze4, motors at rated current, 100 %, spring carries 80 % of the own weight at the shoulder: rated 1.93 (+0.00), peak 2.64 (+0.00) kg
- Faze4, motors at rated current, 100 %, wrist and gripper 30 % lighter: rated 2.21 (+0.28), peak 2.92 (+0.28) kg
- Faze4, motors at rated current, 100 %, limiting joint 50 % stronger (joint 3): rated 2.29 (+0.36), peak 3.67 (+1.03) kg
- Faze4, motors at rated current, 70 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.58
- Faze4, motors at rated current, 100 %, 0.0 kg: share of time holding, worst pose 1.00, median pose 1.00; above peak in 0.00 of poses; largest torque / rated 0.59
- check against run 110118, reBot B601-RS: peak at 70 % 4.05 / 4.10, at 100 % 2.76 / 2.76; rated at 100 % 0.00 / 0.00
- check against run 110118, reBot B601-DM: peak at 70 % 2.32 / 2.32, at 100 % 1.92 / 1.92; rated at 100 % 0.00 / 0.00
- check against run 110118, OpenArm 2.0: peak at 70 % 4.02 / 4.05, at 100 % 4.01 / 4.01; rated at 100 % 1.41 / 1.42
- check against run 110118, PAROL6: peak at 70 % 1.10 / 1.10, at 100 % 0.72 / 0.72; rated at 100 % 0.28 / 0.28
- check against run 110118, SO-101, 7.4 V: peak at 70 % 0.39 / 0.40, at 100 % 0.26 / 0.26; rated at 100 % 0.00 / 0.00
- check against run 110118, SO-101, 12 V: peak at 70 % 0.75 / 0.75, at 100 % 0.52 / 0.52; rated at 100 % 0.03 / 0.03

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-130157_arm-limits
- **Question:** Under which load, distance and duration does each of five open arms work, and which change helps it most?
- **Started:** 2026-12-24T13:01:57-05:00
- **Duration:** -0.7 s
- **Command:** tools/study_arm_limits.py
- **Code:** commit 5505e8cbdc, all committed
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "rated": {
  "reBot B601-RS": [
   11.0,
   11.0,
   11.0,
   5.0,
   5.0,
   5.0
  ],
  "reBot B601-DM": [
   9.0,
   9.0,
   9.0,
   3.0,
   3.0,
   3.0
  ],
  "OpenArm 2.0": [
   20.0,
   20.0,
   9.0,
   9.0,
   3.0,
   3.0,
   3.0
  ],
  "PAROL6": [
   1.98,
   7.07,
   4.43,
   0.98,
   0.98,
   0.96
  ],
  "SO-101, 7.4 V": [
   0.49,
   0.49,
   0.49,
   0.49,
   0.49
  ],
  "SO-101, 12 V": [
   0.98,
   0.98,
   0.98,
   0.98,
   0.98
  ],
  "Faze4": [
   12.817999999999998,
   22.796923500000005,
   6.563700000000001,
   1.4137016400000002,
   1.3127400000000002,
   1.326
  ],
  "Faze4, model as published": [
   12.817999999999998,
   22.796923500000005,
   6.563700000000001,
   1.4137016400000002,
   1.3127400000000002,
   1.326
  ],
  "Faze4, motors at rated current": [
   12.817999999999998,
   33.77322,
   8.3538,
   1.4137016400000002,
   1.3127400000000002,
   1.326
  ]
 },
 "peak": {
  "reBot B601-RS": [
   36.0,
   36.0,
   36.0,
   14.0,
   14.0,
   14.0
  ],
  "reBot B601-DM": [
   27.0,
   27.0,
   27.0,
   7.0,
   7.0,
   7.0
  ],
  "OpenArm 2.0": [
   40.0,
   40.0,
   27.0,
   27.0,
   7.0,
   7.0,
   7.0
  ],
  "PAROL6": [
   2.829,
   8.84,
   5.537,
   1.224,
   1.224,
   1.088
  ],
  "SO-101, 7.4 V": [
   1.91,
   1.91,
   1.91,
   1.91,
   1.91
  ],
  "SO-101, 12 V": [
   2.94,
   2.94,
   2.94,
   2.94,
   2.94
  ],
  "Faze4": [
   16.022499999999997,
   28.496154375000003,
   8.204625,
   1.76712705,
   1.6409250000000002,
   1.6575
  ],
  "Faze4, model as published": [
   16.022499999999997,
   28.496154375000003,
   8.204625,
   1.76712705,
   1.6409250000000002,
   1.6575
  ],
  "Faze4, motors at rated current": [
   16.022499999999997,
   42.216525,
   10.44225,
   1.76712705,
   1.6409250000000002,
   1.6575
  ]
 },
 "faze4_mass_kg": 14.5
}
```

## Do it again

```
python tools/exprec.py verify 20261224-130157_arm-limits
python tools/exprec.py rerun 20261224-130157_arm-limits
```
