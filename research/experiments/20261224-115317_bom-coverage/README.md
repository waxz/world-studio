# bom-coverage

**Question:** Is every line of four open arms' parts lists covered by a step of the cookbook's design workflow?

## What it says

- reBot: 80 lines; version 3: yes 36, partly 15, no 29; version 4: yes 78, partly 2, no 0
- OpenArm: 79 lines; version 3: yes 54, partly 0, no 25; version 4: yes 65, partly 14, no 0
- PAROL6: 62 lines; version 3: yes 22, partly 21, no 19; version 4: yes 50, partly 12, no 0
- SO-101: 17 lines; version 3: yes 10, partly 1, no 6; version 4: yes 14, partly 3, no 0
- all: 238 lines; version_3: yes 122, partly 37, no 79; version_4: yes 207, partly 31, no 0
- motor with built-in gear: reBot 2, OpenArm 4, PAROL6 0, SO-101 1
- stepper motor: reBot 0, OpenArm 0, PAROL6 3, SO-101 0
- separate gearbox: reBot 0, OpenArm 0, PAROL6 2, SO-101 0
- belt and pulleys: reBot 0, OpenArm 0, PAROL6 8, SO-101 0
- shaft coupler: reBot 0, OpenArm 0, PAROL6 1, SO-101 0
- joint bearing: reBot 2, OpenArm 4, PAROL6 3, SO-101 0
- structural part, metal: reBot 17, OpenArm 25, PAROL6 0, SO-101 0
- structural part, printed: reBot 1, OpenArm 0, PAROL6 0, SO-101 8
- cover, filler, handle: reBot 8, OpenArm 0, PAROL6 0, SO-101 0
- screw, nut, insert, spacer: reBot 10, OpenArm 19, PAROL6 16, SO-101 0
- dowel pin: reBot 0, OpenArm 2, PAROL6 2, SO-101 0
- glue: reBot 0, OpenArm 0, PAROL6 1, SO-101 0
- end stop of a joint: reBot 2, OpenArm 0, PAROL6 0, SO-101 0
- gripper: reBot 12, OpenArm 11, PAROL6 0, SO-101 2
- air and vacuum parts: reBot 0, OpenArm 0, PAROL6 8, SO-101 0
- cable and connector: reBot 5, OpenArm 0, PAROL6 3, SO-101 0
- cable holder: reBot 3, OpenArm 0, PAROL6 0, SO-101 0
- power supply and mains: reBot 13, OpenArm 0, PAROL6 1, SO-101 1
- driver and control board: reBot 2, OpenArm 0, PAROL6 2, SO-101 2
- reference switch: reBot 0, OpenArm 0, PAROL6 4, SO-101 0
- emergency stop and button: reBot 0, OpenArm 0, PAROL6 4, SO-101 0
- cooling: reBot 0, OpenArm 0, PAROL6 2, SO-101 0
- camera: reBot 0, OpenArm 14, PAROL6 0, SO-101 0
- computer connection: reBot 0, OpenArm 0, PAROL6 2, SO-101 1
- fixing to the table: reBot 2, OpenArm 0, PAROL6 0, SO-101 1
- tool for assembly: reBot 1, OpenArm 0, PAROL6 0, SO-101 1
- list against assembly, reBot 2-CD: list 3, assembly 8
- list against assembly, reBot 2-M7-ROTOR: list 0, assembly 1
- list against assembly, reBot 2-Motor_Back_Spacer: list 1, assembly 0
- list against assembly, reBot 2-RSM-ROTOR-R: list 4, assembly 1
- list against assembly, reBot 2-RSM1-ROTOR-1: list 4, assembly 1
- list against assembly, reBot 2-RSM1-STATOR-2: list 0, assembly 1
- list against assembly, reBot 2-SPACE-M4-STATOR: list 0, assembly 1
- list against assembly, reBot RS_Motor1_wiring_harness_clip: list 2, assembly 0
- list against assembly, reBot XT30_blank_plug: list 1, assembly 0
- list against assembly, reBot 6-BEARING-F6803ZZ-OD26ID17H5: list 3, assembly 2
- list against assembly, reBot screw KM3*7: list 80, assembly 58
- list against assembly, reBot screw KM3*16: list 8, assembly 0
- list against assembly, reBot screw KA3*12: list 48, assembly 34
- list against assembly, reBot screw HM3-8: list 60, assembly 45
- list against assembly, reBot screw HM3-30: list 16, assembly 8
- list against assembly, reBot screw HM3-6: list 8, assembly 0
- list against assembly, reBot screw HM3-26: list 6, assembly 0
- list against assembly, OpenArm CBE3-6: list 160, assembly 140
- list against assembly, OpenArm CBE3-8: list 94, assembly 86
- list against assembly, OpenArm CBE3-15: list 24, assembly 12
- list against assembly, OpenArm CBE4-6: list 16, assembly 20
- list against assembly, OpenArm CBE4-8: list 16, assembly 12
- list against assembly, OpenArm MSGS3-10: list 2, assembly 4
- list against assembly, OpenArm MSGS4-8: list 2, assembly 4
- reBot holding: load_kg 0, share 0.7, poses 350, median_W 50.1, max_W 79.3, hottest_motor_W 67.1, median_hottest_W 39.3, max_A_48V 1.65
- reBot holding: load_kg 0, share 1, poses 24, median_W 99.2, max_W 99.7, hottest_motor_W 80.7, median_hottest_W 80.4, max_A_48V 2.08
- reBot holding: load_kg 1, share 0.7, poses 350, median_W 128, max_W 173, hottest_motor_W 146, median_hottest_W 97, max_A_48V 3.61
- reBot holding: load_kg 1, share 1, poses 24, median_W 275, max_W 275, hottest_motor_W 204, median_hottest_W 204, max_A_48V 5.72
- reBot holding: load_kg 2.5, share 0.7, poses 350, median_W 333, max_W 429, hottest_motor_W 319, median_hottest_W 228, max_A_48V 8.95
- reBot holding: load_kg 2.5, share 1, poses 24, median_W 753, max_W 754, hottest_motor_W 496, median_hottest_W 496, max_A_48V 15.7
- reBot finger force at rated torque, two racks: 312 N
- reBot finger force at peak torque: 875 N
- PAROL6 gripper: load at 34 N and 20 times the weight: 0.173 kg
- PAROL6 gripper: load at 34 N and 10 times the weight: 0.347 kg
- PAROL6 belt pull, joint 1 (96 teeth): 61.7 N
- PAROL6 belt pull, joint 3 (42 teeth): 276 N
- PAROL6 belt pull, joints 4 and 5 (48 teeth): 53.4 N
- reBot clamp force for 38.9 N m on a base of 0.15 m, factor 2: 519 N
- reBot main cable: voltage drop, 1.4 m, 0.82 mm2, 10 A: 0.598 V
- SO-101: six servos at stall: 15 A

## Results

| Metric | Group | Value | Unit | Change | How |
|---|---|---|---|---|---|

## Record

- **Run:** 20261224-115317_bom-coverage
- **Question:** Is every line of four open arms' parts lists covered by a step of the cookbook's design workflow?
- **Started:** 2026-12-24T11:53:17-05:00
- **Duration:** 4.1 s
- **Command:** tools/bom_coverage.py
- **Code:** commit 5505e8cbdc, 1 of 2 source files not committed (copies in code/)
- **Python:** 3.12.3, coal 3.0.3, libpinocchio 4.1.0, matplotlib 3.10.9, mujoco 4.1.0, numpy 2.5.2, pandas 3.0.5, pin 4.1.0, plotly 7.2.0, pydantic 2.12.5, PyYAML 6.0.3, scipy 1.17.1, torch 2.14.1+cu130, trimesh 4.12.2, xlsxwriter 3.3.7
- **Computer:** AMD Ryzen 9 8945HX with Radeon Graphics, Linux
- **Note:** –

## Settings

```json
{
 "arms": [
  "reBot B601-RS",
  "OpenArm 2.0",
  "PAROL6",
  "SO-101"
 ]
}
```

## Do it again

```
python tools/exprec.py verify 20261224-115317_bom-coverage
python tools/exprec.py rerun 20261224-115317_bom-coverage
```
