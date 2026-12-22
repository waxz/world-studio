# reBot Arm B601-RS (Seeed Studio, RobStride actuators)

The same arm as the B601-DM with RobStride actuators, 48 V ([reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm), hardware
CERN-OHL-W-2.0). The DM version is `../rebot_b601_dm`.

```
git clone https://github.com/Seeed-Projects/reBot-DevArm
python tools/build_rebot.py --src reBot-DevArm --arm rs                  # model/ (meshes thinned to 8000 triangles each)
python tools/check_rebot_specs.py rs                                     # the check below (WSL venv: pinocchio, scipy)
worldstudio/run.sh project examples/rebot_b601_rs
```

## Model, motors, specification

| | published | model / data | status |
|---|---|---|---|
| joints 1-3 | RS06 x3 (BOM) | peak 36 N m, rated 11 N m at 100 rpm, 9:1 inside; URDF `effort` = 36 | peak: URDF and dealer listings agree; rated, ratio: dealer listings, **not checked against the maker's PDF** (RobStride: rated torque needs its heat sink) |
| joints 4-6 | RS00 x4 incl. gripper (BOM) | peak 14 N m, rated 5 N m, 10:1; URDF `effort` = 14 | same |
| reach | 754 mm | 785 mm (gripper tip frame) | within 5 % |
| weight | about 6.7 kg | URDF 6.55 kg (its README: measured masses) | consistent |
| payload (rated) | 2.5 kg (README and the [Seeed product page](https://www.seeedstudio.com/reBot-Arm-B601-RS-Assembled-Kit-with-Gripper-p-6865.html): "stable motion", no reach stated) | peak-torque static capacity: 2.77 kg over the whole workspace, 4.1 kg within 70 % of reach | consistent with the peak torque: a **peak** rating |
| maximum payload | 5 kg (product page: "short-duration tests", no duration or reach) | by peak torque: only in favourable poses (75 % of sampled poses; at 550 mm level reach joint 2 is at 95 % and joint 4 at 114 % of peak; at full reach joint 2 is at 146 % of peak) | **not reachable across the workspace**; a near-base / folded-pose figure |
| joint ranges | J1 +-150, J2 220..0, J3 220..0, J4 +-90, J5 +-90, J6 +-180 deg (product page) | URDF: -160..160, 0..180, 0..180, -90..90, -90..90, -180..180 deg | J1 10 deg wider, **J2 and J3 40 deg narrower** in the URDF than the page says; joints 2 and 3 count the other way from the DM's |
| in the URDF | | gripper `effort` 500, speeds 50 / 40 rad/s: placeholders | not used |

The simulator does not drive the motors at the full datasheet peak: `rebot_b601_rs_actuator.yaml` runs them at 85 % of their peak current (as the PAROL6 firmware does, to keep them cool) through gearing taken as 0.9 efficient, so a joint's peak in the studio is 30.6 N m (RS06) and 11.9 N m (RS00), not 36 and 14; the rated torques stay 11 and 5 N m. Both factors are assumptions: replace them with the maker's.

Beyond the specification:

* The arm alone needs more than the **rated** 11 N m at joint 2 in 20 % of the sampled poses (32.7 N m holding 2.5 kg at the worst pose),
  so those poses heat the motor: the 2.5 kg figure holds for short moves, not continuous holding.
* Design check at 1 rad/s, 3 rad/s^2, safety factor 1.5 (`reports/`): the motors carry **1.5 kg** (first limit: joint 2), not 2.5 kg.
* **Source of the meshes:** the RS URDF and meshes come from [LAN-GER/reBot-B601-RS-for-mujoco_sim](https://github.com/LAN-GER/reBot-B601-RS-for-mujoco_sim),
  whose repository has **no licence file**; they are kept in `model/` as a reference with the source named in `model/ATTRIBUTION.md`
  (`tools/build_rebot.py` rebuilds them). The arm hardware itself is CERN-OHL-W-2.0 ([reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm)).
* Joint 2 and joint 3 of the DM and RS URDFs differ in sign and range, so a pose is not interchangeable between the two examples.

## Load test

The Control tab's Load test card scans the workspace for the payload each pose holds (weakest and strongest pose) and runs a static or a moving test along a path with that payload: see `docs/joint-torque-workflow.md`. The published 2.5 kg / 5 kg are compared above.
