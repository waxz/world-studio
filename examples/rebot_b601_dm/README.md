# reBot Arm B601-DM (Seeed Studio, Damiao actuators)

A 6-axis desktop arm with a rack-and-pinion gripper, 24 V. Model, drives and a check of both against Seeed's published figures
([reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm), hardware CERN-OHL-W-2.0). The RS version with RobStride actuators is
`../rebot_b601_rs`.

```
git clone https://github.com/Seeed-Projects/reBot-DevArm                 # the source
python tools/build_rebot.py --src reBot-DevArm --arm dm                  # model/ (URDF, meshes thinned to 8000 triangles each)
python tools/check_rebot_specs.py dm                                     # the check below (WSL venv: pinocchio, scipy)
worldstudio/run.sh project examples/rebot_b601_dm                        # the studio: Control and Design tabs
```

## Model, motors, specification

| | published | model / data | status |
|---|---|---|---|
| joints 1-3 | DM4340P x3 (BOM) | peak 27 N m, rated 9 N m, 40:1 inside the actuator; URDF `effort` = 27 | peak: URDF and dealer listings agree; rated, ratio: dealer listings only, **not checked against the maker's PDF** |
| joints 4-6 | DM4310 x3 (BOM) | peak 7 N m, rated 3 N m, 10:1; URDF `effort` = 7 | same; the DM4310 is quoted differently in some versions (the test report says "V4") |
| reach | 767 mm | 794 mm (gripper tip frame, joint limits searched) | within 5 %: the published figure is rounded or a usable-pose figure |
| weight | about 4.5 kg | URDF 4.93 kg with the gripper | URDF has measured link masses; the published figure may leave out cables/gripper |
| payload | 1.5 kg (below 70 % of reach) | peak-torque static capacity: 1.5 kg over the whole workspace, 1.95 kg within 70 % of reach | agrees with the peak torque: the rating is a **peak** figure |
| joint ranges | none published here | -160..160, -180..0, -180..0, -107..90, -90..90, -180..180 deg | from the URDF |
| speed limits in the URDF | none | 50 / 200 rad/s: placeholders (the motors' rated speeds are 3.8 and 12.6 rad/s) | not used |

The simulator does not drive the motors at the full datasheet peak: `rebot_b601_dm_actuator.yaml` runs them at 85 % of their peak current (as the PAROL6 firmware does, to keep them cool) through gearing taken as 0.8 efficient (the DM4340P's two planetary stages) and 0.9 (the DM4310's one), so a joint's peak in the studio is 22.95 N m and 5.95 N m, not 27 and 7; the rated torques stay 9 and 3 N m. Both factors are assumptions: replace them with the maker's.

What the check shows beyond the specification:

* **Holding is the limit, not the peak.** With the arm alone (no payload) joint 2 needs more than its **rated** 9 N m in 34 % of the sampled
  poses (about 27 N m at full stretch with 1.5 kg): the arm cannot hold those poses continuously. Seeed's own test agrees: joint 2 overheated
  (90 C) in 3 minutes holding 1.5 kg at full reach, and in 18 minutes at 70 %.
* The design-check report (`reports/`, budget only: `worldstudio/run.sh design examples/rebot_b601_dm/rebot_b601_dm.design.yaml --no-fem`)
  at a moderate pace (1 rad/s, 3 rad/s^2, safety factor 1.5) finds **0.6 kg** carried with margin at joint 2; joint 2, 3 and 4 fail the
  continuous-torque margin at 1.5 kg.
* Model quirks: the collision meshes of link 4 and link 6 come within 1.6 mm of each other in ordinary poses (guard margin set to 1 mm);
  the two gripper fingers touch when closed (the guard now skips the fingers of one gripper).

Files: `rebot_b601_dm.yaml` (robot), `rebot_b601_dm_actuator.yaml` (the drives: peak = `effort_limit`, rated = `rated_torque`, the
gearing is inside the actuator so no external ratio), `rebot_b601_dm.design.yaml` (design check), `project.yaml`. The gains and
the armature (the rotor's inertia seen through a 40:1 gear is large: not in the data) are not identified on the real arm.

## Load test

The Control tab's Load test card scans the workspace for the payload each pose holds and runs a static or a moving test along a path with that payload: see `docs/joint-torque-workflow.md`.
