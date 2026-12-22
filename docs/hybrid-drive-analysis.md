# Hybrid drive (QDD base, geared wrist): review of the report, the papers, and an analysis tool for the web UI

Written 2026-12-21. Papers are in `research/papers/hybrid_drive/` (PDF and extracted text, not committed).

## 1. What was read, and what could not be

| Paper | Read | Note |
|---|---|---|
| Gealy et al., *Quasi-Direct Drive for Low-Cost Compliant Robotic Manipulation* (ICRA 2019, arXiv 1904.03815) | full text | real, matches the report |
| Frank and Friedrich, *A Unified Control Architecture for Macro-Micro Manipulation using an Active Remote Center of Compliance* (RCIM 2026, arXiv 2602.01948) | abstract, intro, model | real, but a different topic from the one the report gives it |
| Davis, Kidder, Stuart, *Berkeley QUAD Hand* (arXiv 2609.27240) | abstract, Sec. III-A, Table I, Sec. V-B/VI | real, a hand, not an arm |
| Bahari, Barjini, Mattila, *Structure-Actuation Co-Design of All-Electric Heavy-Duty Manipulators* (arXiv 2610.36996) | abstract, model, co-design sections | real, but not what the report says |
| Sharon, Hogan, Hardt, *High bandwidth force regulation and inertia reduction using a macro/micro manipulator system* (ICRA 1988) | abstract only | the PDF from MIT is a scan with no text layer; no OCR was run |
| Sung et al., *SNU-Avatar Haptic Arm: a Hybrid QDD/DD Operator Interface* (IEEE Access 2026, DOI 10.1109/ACCESS.2026.3683430) | metadata only | IEEE refused the PDF (HTTP 418); Crossref gives title and authors, no abstract. The report's description of it is **unverified** |
| Sung, You, Kim, Park, *SNU-Avatar robot hand: dexterous robot hand with prismatic four-bar linkage* (Humanoids 2023), supplied by the user | abstract, intro, actuator table, payload test | a **different** SNU paper from the 2026 haptic arm the report cites; see below |


**The SNU hand paper (2023) does not bear on the report.** It is the humanoid TOCABI's 4-finger, 8-DOF hand for the ANA Avatar XPRIZE final: finger flexion by one linear actuator through four-bar linkages, compliance from belt-driven abduction joints and springs. It uses *high* reduction (gear ratios 288.4:1 and 180.6:1, Table II) and the authors dismiss a motor at every joint for "heavy finger inertia and insufficient payload". It has no QDD or direct drive, and no all-QDD comparison. So the SNU-Avatar row of the report (a hybrid QDD/DD operator arm) is still unchecked: that is the 2026 IEEE Access paper, which I could not get.

## 2. What each paper actually says, against what the report claims

**Gealy et al. (Blue arm).** All-QDD 7-DOF arm, 2 kg payload, 7.5 Hz nominal position bandwidth, 4 mm repeatability, cost target under $5000. It argues that backdrivability gives passive compliance and robust torque control, and that the payload is capped by a thermal limit. It does not compare an all-QDD and a hybrid arm. The report's reading ("distal QDD mass caps payload at ~2 kg") is a loose paraphrase: the 2 kg is a design target the authors chose.

**Davis et al. (Berkeley QUAD Hand).** A four-finger hand. Section III-A "Hybrid Actuation Strategy" does what the report says on its face: QDD at each finger base, Dynamixel XM335 high-reduction servos at the distal joints, "to ensure proximal backdrivability while minimizing distal mass and bulk". But the two numbers the report quotes belong to a different comparison:
- The 17x phase resistance is between two QDD motors of different size: GIM3505-08 (43 mm, 5.06 ohm) and the ulnar CubeMars AKE60-8 (69 mm, 0.289 ohm). Table I. It is a motor scaling law, not a QDD-versus-geared one.
- The "up to 96x" copper-loss reduction compares one large motor driving *both* the middle and ring fingers through a compliant linkage against two small independent motors each holding 3 N. It comes from consolidating two fingers onto one motor, not from distal gearing. The text says "up to", for a 6 N combined load, estimated, not measured.
So the paper supports "proximal QDD, distal geared" as a layout, and "small QDD motors have a high winding resistance". It does not support "the hybrid layout cuts distal heat 96x".

**Bahari et al. (Tampere).** A bilevel co-design of a heavy-duty (100 kg tool payload) all-electric arm. The co-designed main arm has 3 joints (rotary or linear-actuator three-bar/four-bar), and the 3-DOF spherical wrist is a *fixed 50 kg design excluded from the optimization*. Its reflected-inertia terms (Eq. 13, ratios of motor inertia times (2·Ng/p)² to the task's equivalent inertia) are penalties inside the lower level. The headline results are that actuator-mass feedback converges in three iterations and that one-pass sequential sizing changes hardware mass by up to 2.13 %, cost by 10.2 %, supply energy by 9.4 %. It never compares uniform and heterogeneous joint topologies, and it is about electromechanical linear actuators, not QDD. The report's "favoring heterogeneous (hybrid) actuator selection" is not a finding of this paper.

**Frank and Friedrich.** Macro-micro here means an industrial robot (FANUC LR Mate) carrying a 3-axis Cartesian linear end-effector module (an active remote center of compliance). Their result is a control architecture in which the macro robot joins the interaction control: 2.1x the bandwidth of the leader-follower scheme and 12.5x that of plain robot force control. It is not a statement about QDD at J1-J3 and geared joints at J4-J6. The report lists it as a reference for that split; it is a reference only for the *macro-micro idea*.

**Sharon, Hogan, Hardt (1988).** From the abstract: a large macro robot carrying a small high-performance micro robot reduces endpoint inertia and avoids the instability of high-bandwidth negative force feedback. This is the one classical source for the report's Section 4 (macro-micro). Again the micro is a separate small manipulator, not the wrist.

**Verdict on the literature part of the report.** The papers exist, but only Gealy and the QUAD hand's Section III-A bear on the layout, and two of its headline numbers are attributed wrongly. Of the four rows in its summary table, the Tampere row and the Frank row are not supported, and the SNU row could not be checked. Treat the physics as an argument you can compute yourself, not as something the literature has settled.

## 3. The physics in the report, checked

The arithmetic is right: 1.5e-4 x 8^2 = 0.0096; 5e-6 x 50^2 = 0.0125; 0.0096 / 0.5^2 = 0.038 kg; 100:1 gives 1.5 kg m^2 and 6 kg; 0.25/50 x 10 = 50 mm; 1 / 2500 = 4e-4 rad = 0.023 deg. The argument has these gaps:

1. **Reflected inertia is not stiffness.** Section 1 says J4-J6 "act as near-rigid constraints" because of inertia plus friction. Inertia resists acceleration only; a wrist is rigid against a torque only through its holding stiffness (servo gain, or gearbox and structure compliance), and the 2500 N m/rad of the example is an assumption, not a property of a 50:1 stepper. A small gearbox has a torsional stiffness often well below that; an open-loop stepper holds by detent and current, with a load-dependent step loss. Compute with a measured value, or the 0.023 deg means nothing.
2. **J_v,wrist is not zero.** It is zero only if every wrist axis passes through the wrist centre and the tool point is at it. With any tool offset d, the wrist joints give a velocity of about d x omega, so wrist compliance shows up as tool-tip translation: 0.0004 rad at d = 0.15 m is 0.06 mm. Small here, but the claim "zero" fails for long tools.
3. **Section 3's mass formula ignores link inertia and the real J.** The endpoint mass is `1 / (u^T J M^-1 J^T u)` in a direction `u`, not `J_ref / L^2`. For the QDD arm the link mass dominates, as the report says, but the 0.04 kg is only the rotor part of one joint at one pose. The tool should print both parts.
4. **`K_x = J^-T K_q J^-1` leaves out the gravity-change term** (the Jacobian derivative acting on the held wrench) and fails at singularities. At a pose with a payload, the term can be of the same size as `K_q`.
5. **The stiffness is the controller's, not the motor's.** The QDD's compliance in J1-J3 is set by `kp` (or by the current limit); what the drive gives is the *ability to be backdriven* (low `tau_f`, low `J_ref`). The studio's drive model already says this: kp is a parameter, armature is the physics.
6. **Section 5 holds only at a stretched, horizontal pose** (the arm is at maximum moment). That is a fair worst case but says nothing about the workspace.
7. **Control side.** With low J_ref the explicit-PD stability bound in `docs/explicit-pd-stability.md` (`kd*dt/(J_link+armature)`) gets *tighter* for light distal links, not looser; a hybrid arm needs the guard we added for the compliance modes.

## 4. Where this lands in the studio

Already there: per-joint `armature` (which is exactly the reflected rotor inertia `J_m N^2` in MuJoCo and Isaac), `rated_torque`, `delay_steps`, `RobotModel.inertia_diag`, pinocchio kinematics, the compliance modes with their stability bound, the Drives card, the Load check tables, the joint monitor, the Bearing loads card.

Missing: the full mass matrix `M(q)`, the Jacobian, and anything that turns them into the operational-space quantities in the report.

## 5. Analysis tool for the web UI: "Drive architecture"

**Goal.** Given the loaded robot and its actuator file, show how the choice of N and Jm per joint changes (a) the endpoint's apparent mass, (b) the Cartesian compliance split into translation and rotation, (c) the stability margin of the explicit drive, and (d) the thermal cost of holding, at a pose or over the workspace; and compare architectures (all-QDD, hybrid, all-geared) on the same arm.

**Inputs (a new `drive_arch` block, per joint, in the actuator file or edited in the card).** `Jm` (rotor inertia), `N` (ratio), `armature` derived as `Jm N^2` unless given, `stiffness` (holding or servo stiffness at the output, N m/rad), `friction` (output-side Coulomb), `R_phase` and `kt` (for the copper loss `(tau/(kt N))^2 R`), `tau_rated`. The Drives card already has armature, damping, friction, kp, kd; it gains Jm, N, stiffness, R_phase, kt.

**Server.** Pure functions in `robotnode` (testable without a simulator), exposed as a `drive_arch` action in `worldstudio/app.py`:
- `RobotModel.mass_matrix(q)` (pinocchio `crba`, symmetrised), `RobotModel.jacobian(q, frame)` (6 x n, local-world-aligned).
- `endpoint_mass(q, u)` = `1 / (u^T J M^-1 J^T u)`, with `M = M_links + diag(J_ref)`; also the 6 x 6 `Lambda` and its eigen-decomposition; also the rotor-only part, so the two sources are separated.
- `compliance(q, K_q)` = `J K_q^-1 J^T`, returned as the 3 x 3 translational and rotational blocks and their principal axes; with `K_q` from `stiffness`, `kp`, or both in series.
- `tip_deflection(q, wrench)` and the joint deflections that cause it, so "50 mm at the tip" breaks down per joint.
- `impact(q, u, v)`: the transient contact of ISO/TS 15066 Annex A, `F = v sqrt(k mu)`, `mu = (1/m_eff + 1/m_body)^-1`, `k` and `m_body` the body region's (a hand: 75 N/mm, 0.6 kg), `m_eff` the tip's apparent mass along the motion (built: `drive_arch.impact_force`; the servo stiffness plays no part); and a check against `rated_torque` of each joint (the "does the gearbox survive" question, `tau_j = J^T F`).
- `holding_heat(q, load)`: per-joint copper loss `(tau_g / (kt N))^2 R_phase` at the pose with the payload, using `gravity()`; the thermal ratio against a rated value.
- `stability(q)`: `kd dt / (J_link + armature)` per joint (already in `actuator.stability_ratio`).
- `sweep(grid)`: the same over a sampled workspace (reach map), cached by the model and actuator hashes like the collision scan. Cheap: crba and the Jacobian are microseconds, so 5000 poses take a second or two; run it in a worker so the page is not blocked.
- `compare(archs)`: the same arm with `N`/`Jm` replaced by the named presets (all-QDD, hybrid, all-geared); returns one row per architecture.

**Page.** A card "Drive architecture" in the Design tab (static analysis, no simulator needed) next to the Load check, reusing the table style and `loads.js`/`compliance.js` renderers:
1. *Pose* selector (current pose, home, a saved pose, worst-case horizontal reach) and a direction selector for `u` (x, y, z, along the approach, or free).
2. *Per-joint table*: `Jm`, `N`, `J_ref`, `J_link`, `J_ref / J_link`, stiffness, deflection for the test wrench, holding heat, stability ratio; red above limits, as in the Load check.
3. *Endpoint table*: apparent mass along `u`, split into rotor and link parts; translational and rotational compliance (mm/N and deg per N m), with the report's decoupling made measurable: the number `|J_v,wrist K_wrist^-1 J_v,wrist^T|` against `|C_vv|` says how true "the wrist adds no translation" is for this tool offset.
4. *Compare architectures*: a small multiples chart (one panel per metric, one line or bar per architecture) over joint index or reach; follows the dataviz rules (fixed hue order, one axis per chart, table view).
5. *Reach map*: apparent mass along `u` as a heat map over the reach plane (r, z), plus the worst case marker.
6. *Impact*: speed and contact stiffness inputs, shows the peak force and the joint torque each gearbox sees against its limit.
7. A button "apply to simulation" writes `armature` (from `Jm N^2`) into the actuator file and the Drives card so the MuJoCo/Isaac run and the analysis share the same numbers; the Joint monitor and the Bearing loads then show the consequences with the same arm.

**Validation before trusting it.** (a) Unit tests against closed forms: a 2-link planar arm gives `Lambda` and `C` by hand; a point mass on a rotor gives `m_eff = J_ref/L^2`. (b) Compare `endpoint_mass` with MuJoCo's own effective inertia at a pose (`mj_fullM`, `mj_jac`). (c) Compare the predicted tip deflection for a given kp with a MuJoCo hold under a pushing force. (d) Reproduce the report's numbers (0.038 kg, 50 mm, 0.023 deg) as a test of the formulas, then show where the real arm differs.

**Order of work.** 1) `mass_matrix`, `jacobian`, `endpoint_mass`, `compliance` plus tests (about a day); 2) the `drive_arch` fields and the per-joint table; 3) the endpoint table and compare; 4) sweep, reach map, impact and holding heat; 5) MuJoCo/Isaac cross-checks. Steps 1-3 already answer the report's question.

**What it will not do.** It does not model backlash, torque ripple, gearbox torsional dynamics, or the thermal state over time (a heat-balance model needs winding thermal resistance and capacity, which the data sheets rarely give); the first two matter for the SNU argument about distal friction and ripple, and could be added as friction and a lost-motion width.


## 6. Built since (2026-12-21): the mass swap, the drive study, saved runs

A QDD and a stepper are treated as two sets of numbers for one drive: ratio N, rotor inertia Jm (armature = Jm N^2), friction, efficiency, mass. Back-drivability is then the force at the tip that moves the rotor through the gearing: the inertial part (the rotors' share of the tip mass, `J_ref / J_link` per joint) and the friction part (the breakaway force `min_i friction_i / |(J^T u)_i|`).

- **Mass swap** (`robotnode/drive_mass.py`). The actuator file has `drive_mass` (kg per joint, the drives now) and `urdf_drive_mass` (what the URDF was drawn with). The difference is put on each joint's parent link as a point mass at the joint origin (mass, centre of mass, inertia by the parallel-axis theorem) in a derived URDF; `RobotConfig.urdf` points at it and `source_urdf` at the original, so the studio's kinematics, MuJoCo and Isaac all read the same model. `actuator_save` writes the keys and hot-reloads the studio's own model and kinematics; the runner takes it when it restarts ("Save and restart runner"). The Drive architecture card and the sweep take the masses as what-ifs without saving.
- **Drive study** (`robotnode/drive_arch.py: sweep`, the `drive_sweep` action, `hybrid.js`). Poses sampled with the Load test's sampler and joint ranges, push directions x, y, z or the Disturb card's force, push levels from a minimum to a maximum: per pose the apparent mass (links, rotor share), the give, the breakaway force and the push the arm holds within the rated and the peak torques (against its own weight, both senses); and the share of poses that hold each push.
- **Runs** (`study_save / list / load / delete`). Kept in `<workspace>/reports/drive_study/<name>.json` with a `.md` summary: drives, masses, head numbers, sweep summary and hold curves. The card lists them, puts a run's drives back into the Drives card, and compares selected runs side by side with the change against the first and the hold curves overlaid.

Still not modelled: efficiency (copper loss, cycle energy), stepper torque-speed limits and step loss, gearbox stiffness and lost motion, the reverse efficiency of a self-locking gearbox. The tip-disturbance sweep does not yet reproduce a push in MuJoCo or Isaac to compare the numbers.
