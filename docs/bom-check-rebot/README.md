# Case study: the reBot B601 arms' BOMs against their CAD (RS and DM)

Date: 2026-12-26. Input: Seeed Studio's open-source reBot-DevArm repository (CERN-OHL-W-2.0), commit `d36bda5`, downloaded to
`robot_world/data/cad/reBot-DevArm` (outside this repository). Method: [the BOM check workflow](../bom-check-workflow.md), then a
level 1 check of the one mechanism the BOM check pointed to, the gripper's rack and pinion.

| | B601-RS (RobStride motors) | B601-DM (DAMIAO motors) |
|---|---|---|
| Assembly | `hardware/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step`, 38 MB, 263 parts, 57 kinds | `hardware/reBot_B601_DM/reBot_B601_DM_v1.1_20260625.step`, 35 MB, 326 parts, 64 kinds |
| BOM | `hardware/reBot_B601_RS/README.md` | `hardware/reBot_B601_DM/readme.md` |
| Rules | [rebot_b601_rs.rules.yaml](rebot_b601_rs.rules.yaml) | [rebot_b601_dm.rules.yaml](rebot_b601_dm.rules.yaml) |
| Report | [report_b601_rs.md](report_b601_rs.md) (`.json`) | [report_b601_dm.md](report_b601_dm.md) (`.json`) |
| Exploded assembly | [explode_b601_rs.html](explode_b601_rs.html) (3.6 MB, open in a browser) | [explode_b601_dm.html](explode_b601_dm.html) (3.4 MB) |
| Result | **48 rows agree, 9 differ**, 5 kinds of part not in the BOM, 1 variant | **56 rows agree, 5 differ**, 6 kinds of part not in the BOM |

    R=data/cad/reBot-DevArm/hardware
    python -m worldstudio bom-check $R/reBot_B601_RS/reBot_B601_RS_v1.0_20260625.step $R/reBot_B601_RS/README.md \
        --rules docs/bom-check-rebot/rebot_b601_rs.rules.yaml --parts-dir $R/reBot_B601_RS --out docs/bom-check-rebot/report_b601_rs.md \
        --html docs/bom-check-rebot/explode_b601_rs.html
    python -m worldstudio bom-check $R/reBot_B601_DM/reBot_B601_DM_v1.1_20260625.step $R/reBot_B601_DM/readme.md \
        --rules docs/bom-check-rebot/rebot_b601_dm.rules.yaml --parts-dir $R/reBot_B601_DM --out docs/bom-check-rebot/report_b601_dm.md \
        --html docs/bom-check-rebot/explode_b601_dm.html

## 1. How the workflow went

1. **First run, no rules.** RS: 47 rows agree, 24 differ, 6 kinds unaccounted. DM: 56 agree, 22 differ. Most differences were not
   the assembly's: the power-supply box (its own BOM tables under "Consumables BOM" and "Printed Parts BOM"), the clamps ("About
   Fixing"), the camera mount, the optional cable clips, the cables and the CAN board.
2. **Doubtful rows looked at.** The two arms name parts differently in the CAD (RS: `7-HM3-8`, `6-BEARING-F6803ZZ-OD26ID17H5`,
   `9-M-RS00`; DM: `HM3-12`, `6803ZZ`, `DM-J4310`), and their BOMs name files with `-` where the CAD has `_` (`01-Rail-Bracket`).
   The matching handled both without rules, after two improvements made during this study: a part number inside another code
   (`DM4310(V4)` in `DM-J4310`) and the description's words (a `SLIDER` for "Slider block"). One part needed a rule: the RS CAD names
   its AXK5578 thrust bearing only by its size (`6-THRUST-BEARING-OD78ID55H5`).
3. **Every doubtful part looked at in the exploded page** (the orange and red ones, isolated with *Others: ghosted*), the sizes
   against the specifications; a part with no row checked for what it is (the RS's `2-RSM1-STATOR-2` is the 95 mm base plate the
   BOM names under the wrong file).
4. **Decisions written into the rules files** (skipped sections, optional parts, things not drawn, one match, notes), run again.
   What remains is the list below.

## 2. What differs

**B601-RS**

| # | Row or part | BOM | CAD | Likely |
|---|---|---|---|---|
| 1 | Link1 Right Metal `2-RSM-ROTOR-R` | 4 | 1 | a BOM typo: its left twin is 1 |
| 2 | Link1 Bottom Metal | names `2-RSM1-ROTOR-1`, 3 | that file is the Motor 1 Bearing Mount (1); `2-RSM1-STATOR-2` (95 × 95 × 8 mm) is in no row | the BOM names the wrong file: the bottom plate is `2-RSM1-STATOR-2`, 1 |
| 3 | Joint disc `2-CD` | 3 | 8 | a disc at 8 joint ends |
| 4 | `2-Motor_Back_Spacer` | 1 | 0 | missing from the CAD (its own file exists) |
| 5 | `2-M7-ROTOR`, `2-SPACE-M4-STATOR` | – | 1 each | missing from the BOM (the first is the flange the gripper's pinion sits on) |
| 6 | Bearing 6803ZZ | 3, plain | 2, **flanged** F6803ZZ | the type and the count differ: the housing decides which |
| 7 | Silicone pad 30 × 9 × 2 | 1 | 4 | probably one pack |
| 8 | Screws KM3 × 16, HM3 × 6, HM3 × 26 | 8+, 8+, 6+ | 0 | not drawn in the CAD |
| 9 | XT30 plugs (12) and sockets (2) | – | drawn | the BOM lists the cables, not their plugs |

**B601-DM** (a cleaner BOM: every made part agrees)

| # | Row or part | BOM | CAD | Likely |
|---|---|---|---|---|
| 1 | Screw HM3 × 25 | 14+ | 0; the CAD has 6 × **HM3-26** | the length differs: check which the holes take |
| 2 | Screw KM3 × 9 | 31+ | **34** | the BOM is short by at least 3 |
| 3 | Dowel pins M4 × 8, M4 × 12 | several | 0; the CAD has D4 × 7 (6), D4 × 10 (6), D4 × 14 (3), D3 × 8 (2) | the BOM's pin sizes match none in the CAD |
| 4 | Set screw M4 × 5 (`S-M4-5-JIMI`) | – | 2 | missing from the BOM |
| 5 | Silicone pad 30 × 9 × 2 | 1 | 2 | probably one pack |

**Both**: the gripper's gear is listed as "Module 1, boss type, 16 teeth, **6 mm bore**"; the CAD's pinion (`5-GEAR-1M16C`,
`GEAR-1M16C`) has an **8 mm** bore. Its teeth are as listed (16, tip Ø18.0, root Ø13.5, 20° involute).

## 3. The follow-up: the gripper's rack and pinion (level 1)

The BOM check compares names and counts. The gripper is the one mechanism whose function depends on two listed parts fitting:
the bought pinion and the CNC-machined racks (`2-RACK-1M`, `02_Rack`, both "Rack", aluminium, 2 each). Checked with
[`tools/rack_pinion_check.py`](../../tools/rack_pinion_check.py): the pinion and racks measured on the exact B-rep, then the pinion
turned over the fingers' travel in 1 mm steps, each rack's free play found (Coal on 0.002 mm meshes; checked against the exact
B-rep distance to a micrometre), the fingers' parts against the gripper's fixed parts. Results: [gear/](gear/).

| | Pinion (both arms) | Racks (both arms, the same part) |
|---|---|---|
| Module 1 needs | 3.1416 mm circular pitch | 3.1416 mm pitch |
| On the B-rep | 16 teeth, 22.5000° apart: **3.1416 mm** | 27 flanks a side, evenly spaced: **3.3248 mm**, 20.0° flanks |

**The racks' pitch is 5.8 % too long.** They gain 0.18 mm on the pinion every tooth: over the 50 mm stroke, 2.7 mm. A rack made
from the published file does not run with the listed pinion:

| | RS, as published | DM, as published | DM, rack corrected to π mm |
|---|---|---|---|
| Openings 0–50 mm where the pinion can turn at all | 30 and 26 of 51 | 30 and 28 of 51 | 51 of 51 |
| Free play at each rack | 0.01–0.11 mm | 0.01–0.11 mm | 0.173–0.185 mm, steady |
| Drift of the play | ±58 µm per mm opened | ±58 µm per mm opened | 0 |
| Closed / open stop | fingers meet at 0; the lower slider meets the printed rail base at 50–51 mm | the same (`01_Rail_Bracket`) | the same |
| Tightest gap on the way | 0.093 mm, rack to the printed `1-RAIL-BASE-2` | 0.093 mm, rack to `01_Rail_Bracket` | the same |

With a true module-1 rack (27 teeth at π mm = 84.8 mm long, not 90 mm), the rest checks out: 0.18 mm play at each rack, the stops
match the URDF's 50 mm travel. The 0.093 mm gap between a moving metal rack and a 3D-printed bracket is less than printing
tolerance: it will likely rub unless that face is trimmed. The shipped kits presumably use a correct rack; the published file
should be fixed.

## 4. Motion: the DM arm's base joint

In the exploded page (from the studio's Design tab), joint `j1` defined in a minute: it moves Link1 to Link6 and the gripper, its
axis taken from the base bearing (`6707ZZ`, Ø44 mm, the vertical axis through (0, 0, 83.35)). Two parts drawn at the STEP's top
level (`01_Lower_Arm_Filler_M`, `02_Wrist_Bracket`) went with the arm by the touching rule. At 90° nothing collides; the
yaw-limit plate passes 0.095 mm from the base motor. The sweep (5° steps) finds the stops at **−155° and +150°**: the plate
`02_Arm_Yaw_Limit` meets `02_Base_Reinforcement_Part`, the "added yaw angle motion limit" of the BOM, found from the CAD alone.

## 5. What this taught about the workflow

- **Read every table with its heading.** A hardware README holds more than the assembly: the power box, the tools, accessories.
  Skipping them by heading (rules) is what separates real differences from noise (24 → 9 on the RS).
- **Never trust one naming scheme.** The same team named the same screws three ways across two arms. The scoring copes with codes,
  numbers and words; the rules file holds the few it cannot guess, and the notes record what a person decided.
- **"Several" and "N+" hide shortfalls**: the DM's 34 KM3 × 9 against "31+" and pins of sizes the BOM does not list.
- **A BOM check finds the parts that disagree, not the parts that fail.** The worst problem in both arms (the rack's pitch) passed
  the BOM check: the rack's name, count and file were right. Checking the function of the parts that meet (gears, bearings and
  their seats, screws and their thread lengths) is the next step, and it is where the CAD is worth reading on its exact geometry.

Not checked: the shipped kits' racks; tooth strength and friction through the mesh; the bearings' seats (6803 against F6803); the
screw lengths against the parts they clamp; electronics.
