# PAROL6: payload and strength of a 3D-printed arm

A complete example for the studio's Design tab: a project with the arm, a mass and torque check from its motors, and a strength
study of its printed upper arm at full reach, to find the payload the arm can carry and what limits it.

The PAROL6 is Source Robotics' 3D-printed 6-axis desktop arm (5.5 kg, reach 408 mm to the flange and 434 mm to the standard pneumatic gripper's TCP, repeatability 0.1 mm, PETG printed with steel
shafts and bearings, NEMA17 steppers through belts and planetary gears, no brakes; payload 1 kg near the base, 0.5 kg over the
whole workspace).

## The two repositories, and which mesh is the right one

Source Robotics publishes the arm twice, and each has what the other lacks:

| | [robot_descriptions](https://github.com/Source-Robotics/robot_descriptions) | [PAROL6-Desktop-robot-arm](https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm) |
|---|---|---|
| what | the URDF (and MuJoCo) models, CC BY 4.0 | the hardware: STL of every printed part, BOM, instructions |
| joints, masses, inertias | yes, one rigid body per link | no |
| the geometry | light meshes (a few thousand triangles) of the assembly, in the link's frame; each is several overlapping pieces (a shaft and the body round it), not closed solids | the part as printed: 100 000 to 700 000 triangles, a part to a file |
| where the part is in the arm | yes | no: each STL is in its own print frame, usually lying flat |
| good for | the simulation, the pose, the statics | the strength of a part: it is the part |

A strength study needs both: the part's true shape (the printed STL) in the place and the frame of its link (the URDF). The mesh
of the URDF is not a solid to analyse; the print's STL has no place in the arm. `tools/build_parol6.py` joins them. For the upper
arm (`Upper_arm.STL`, a flat plate 102 x 231 x 28 mm) it finds the plate's two joint axes in the print (the round bearing seat
of J3, 47 mm across, and the centre of the rounded tip at J2, 180.0 mm from it: exactly the URDF's J2 to J3 distance), puts them on
the link's two joint axes, and takes of the four ways it can lie (which end is J2, face up or down) and the height, the one whose
points are nearest to the URDF's shell: **0.4 mm** mean distance of the better half of the points. The plate is thinned to 50 000
triangles and written in the link's frame; `model/parol6_print.urdf` is the URDF with that plate in place of the link's structure
shell. (The meshes of the other links are the URDF's: only the upper arm is a printed part here.)

## Make the model

The repositories are not part of this one. Clone them next to each other (about 650 MB), then:

```
git clone --depth 1 https://github.com/Source-Robotics/robot_descriptions  parol6/robot_descriptions
git clone --depth 1 https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm  parol6/PAROL6-Desktop-robot-arm
python tools/build_parol6.py --src parol6            # needs trimesh, scipy, pyvista
```

`examples/parol6/model/` is then made: `parol6_pneumatic.urdf` (the arm with the standard pneumatic gripper: the project's model),
`parol6_flange.urdf` (the arm with its tool flange only), `parol6_print.urdf` (the gripper model with the printed upper arm, the jaws held
open: the strength studies' model), the link meshes, the gripper's, the printed plate (`print/upper_arm.stl`), and the attribution the
licence asks for. Model: PAR6/PAROL6 models by Source Robotics, https://github.com/Source-Robotics/robot_descriptions, CC BY 4.0; changes:
the last joint's type and limits (a revolute of +-180 degrees, which the inverse kinematics needs); the joints' `effort` and `velocity`
(placeholders 300 N m and 3 rad/s in the file) set from the manual: the peak torque of each motor through its gearing and the Python API's
maximum speed (below); a visual renamed where it had its link's name; a massless `world` root link fixed to `base_link` (the 3D view cannot
draw a root link that has a mesh); in `parol6_print.urdf` the upper arm's shell replaced by the printed plate and the jaws fixed.

## The drives, from the manual

docs.source-robotics.com/PAROL-docs/1.1/03-technical-data (drives and ratios, currents and temperatures, specifications):

| joint | motor (holding) | ratio | moving current | holding current | peak at the joint | continuous at the joint | max speed |
|---|---|---|---|---|---:|---:|---:|
| J1 | 65 N cm | 6.4 | 85 % of max | 70 % of that | 2.83 N m | 1.98 N m | 132 deg/s |
| J2 | 65 N cm | 20 | 85 % | 80 % | 8.84 N m | 7.07 N m | 70 deg/s |
| J3 | 45 N cm | 18.095 | 85 % | 80 % | 5.54 N m | 4.43 N m | 99 deg/s |
| J4 | 45 N cm | 4 | 85 % | 80 % | 1.22 N m | 0.98 N m | 141 deg/s |
| J5 | 45 N cm | 4 | 85 % | 80 % | 1.22 N m | 0.98 N m | 141 deg/s |
| J6 | 16 N cm | 10 | 85 % | 88 % | 1.09 N m | 0.96 N m | 152 deg/s |

A stepper's torque follows its current, so a joint's *peak* torque (while moving) is holding torque x 0.85 x ratio x efficiency and its
*continuous* one (standing) that x the hold multiplier. `parol6_actuator.yaml` holds exactly these inputs (`motor_torque`, `current`, `hold`,
`ratio`, `efficiency`) and the studio works the limits out; to ask what a stronger motor or a higher reduction would do, change them in the
Control tab's *Drives* card and watch the bottleneck. Two assumptions are mine: the firmware's maximum current is the motor's rated
current (the manual does not give the rating), and the efficiency of belts and planetary gears is 0.8. A stepper's torque also falls with
its speed: these are low-speed values. The motors have no encoders: a stepper asked for more than it has loses steps.

## Checked against the specifications page

`python tools/check_parol6_specs.py` (the WSL venv: pinocchio, scipy) compares the model with the manual:

| | manual | model |
|---|---|---|
| reach to the flange, from the axis of J1 | 408 mm | 407.7 mm |
| reach to the pneumatic gripper's TCP | 434 mm | 434.2 mm |
| ranges of J1 to J5 | 194.8, 113.4, 189.1, 229.2, 240.6 deg | the same |
| weight | 5.5 kg | 6.17 kg (6.31 kg with the gripper): the URDF's masses add up to more |
| payload, near the base (TCP within 0.1 m of the axis) | 1 kg | 1.48 kg (peak torque), 1.04 kg (holding torque) at the worst sampled pose |
| payload, over the whole workspace | 0.5 kg | 0.71 kg (peak torque), 0.27 kg (holding torque) at the worst sampled pose |

The payload rows are static torque only (the payload at the TCP over 60 000 random poses within the joint limits, J1 at 0), against the
drives of `parol6_actuator.yaml`. The manual's figures agree with the *moving* torque; at the lower *holding* current the shoulder cannot
hold 0.5 kg in some extreme poses, which the manual does not say. The gripper's mass (195 g) is the repository's own estimate.

## What is here

| file | |
|---|---|
| `project.yaml`, `parol6.yaml`, `parol6_actuator.yaml` | the project: the arm on a bench, simulated by MuJoCo with position servos limited to what each motor and gearing gives (`python -m robotnode selftest examples/parol6/parol6.yaml --target 0.25 0 0.25 --position-only`: the tool arrives within 0.004 mm) |
| `parol6.design.yaml` | the mass and torque check: the six motors and their ratios from the documentation, 0.5 kg at the gripper's TCP |
| `../../tools/check_parol6_specs.py` | the check against the manual above |
| `report.md` | its report (`python -m worldstudio design-check examples/parol6/parol6.design.yaml --no-fem --out examples/parol6/report.md`) |
| `studies/parol6_upper_arm_payload.study.yaml` | the strength study of the printed upper arm at full reach |

## The problem, and what it says

*What payload can the PAROL6 carry at full reach, and what gives out first: the motors or the printed upper arm?*

**The motors** (`report.md`, the Arm statics panel). At full reach (shoulder and elbow at 90 degrees, 434 mm to the gripper's TCP) the
arm's own links need 6.6 N m at the shoulder and 2.1 N m at the elbow, and each kilogram of payload adds 4.1 and 2.4 N m. The shoulder's
peak torque (8.84 N m) leaves room for **0.54 kg** of payload at that pose, the elbow's for 1.5 kg. Over the whole workspace the design check
gives **0.6 kg** with the shoulder limiting: the documented 0.5 kg, with a thin margin (peak margin 1.06). Standing still on the lower holding
current (7.07 N m) the shoulder is already over its limit at 0.5 kg in the worst poses (hold margin 0.93, FAIL): within what the
assumptions above can hide, but a reason not to leave the arm loaded and standing for long.

**The printed upper arm** (the study). It is the plate between J2 and J3: fixed in the J2 shaft socket, loaded in the J3 bearing
seat by the weight of everything beyond the elbow (1.98 kg with the gripper: 19.5 N and 2.1 N m) and by the payload (9.8 N and 2.3 N m per
kg), the arm stretched out level. PETG across the layers (28 MPa), the max principal stress, the plate taken as solid, solved on 3 mm
cubes (64 000 tetrahedra, the reactions balance the loads to 2e-10). Own weight of the plate 367 g.

| payload | stress away from the loads | safety factor |
|---|---|---|
| 0.5 kg | 6 MPa | 5.0 |
| 1 kg | 7 MPa | 3.9 |

**The limit** the study finds: the plate takes **3.09 kg** of payload at a safety factor of 2.

The answer to the question is the comparison: at full reach the shoulder motor gives out at about 0.5 kg, the plate at about 3 kg: the
motors, not the printed upper arm, set the payload. The plate's number is optimistic: a print is solid here, at 20 % infill the walls carry
less, a PETG part creeps under a steady load, and the grid of cubes steps the surface (the stress at the edges is approximate): with a 3 times
margin it still says the plate is not the limit, but do not read 3.09 kg as a rating. Replace the efficiency, the rated current and the
infill with measurements of your arm.

## Open it

```
worldstudio/run.sh project examples/parol6
```

Design tab: choose `parol6_print.urdf` (or `parol6_pneumatic.urdf`, the arm with its gripper, for the joints and the statics) in the list of models, *Scan*, move the joints, then *Export / import*, open
*PAROL6 upper arm: payload limit at full reach*, *Solve*. The *Arm statics and payload* panel (under the joints) has a
*PAROL6 motors* button for the NEMA17 torques and ratios.

**Motor to payload, step by step:** `python tools/payload_workflow.py` (inputs `payload_workflow.yaml`, each tagged datasheet/firmware/measured/assumed) and
`docs/joint-torque-workflow.md` (the motor, reduction, friction and current mechanism, and the bench tests that verify it).

## Two drive variants: `parol6_pd` and `parol6_mit`

The same arm and gearing with two ways of commanding the joints (both use `parol6/model/`):

| project | drive | Control tab |
|---|---|---|
| `examples/parol6_pd` | explicit PD servo (`kind: pd_dc_motor`, `command: pd`): a position setpoint, the drive's own PD, the motor's torque limit | Position and Admittance; Joint MIT, Impedance and Force are disabled (a PD servo takes no kp, kd, torque per cycle) |
| `examples/parol6_mit` | MIT-mode drive (`kind: mit`): q*, dq*, kp, kd, tau_ff each cycle, with range, bits, latency and a current loop | all modes, and the sine-force law |

The real PAROL6's stepper drivers take step/direction, so `parol6_mit` is the arm as it would be with CAN servo drives of the same
torque; its command ranges, latency, current-loop constant and rotor inertia are placeholders. The PD variant droops about 4 mm under
gravity at the selftest pose (no gravity compensation in a position-only PD).

## The home pose is not all zeros

The straight-wrist pose (all joints 0) is a singularity: joint 5 at 0 puts the axes of joints 4 and 6 on one line (the Jacobian's
condition number is about 10^12 there), so a Cartesian move or teleop from it needs unbounded joint 4/6 speeds and stalls with
"stopped at a joint limit" or "slowed". All three PAROL6 configs start from `initial: [0, 0.2, 0.2, 0, -0.8, 0]` (condition number 22,
the tool pointing forward and down, TCP at 0.25, 0, 0.25 m); Home goes there.

## Why the explicit-PD variants once shook

With the real rotor inertia as the armature the PD and MIT variants shook while holding: gains made for the solver's implicit drive,
a one-step torque delay and three nearly massless wrist links make an explicit PD unstable. Both now keep the real armature and take
their gains from the inertia (kd dt / J = 0.2; edit them in the Control tab, Model card, Actuator); the
analysis, the measurements and the better cures are in [docs/explicit-pd-stability.md](../../docs/explicit-pd-stability.md).
