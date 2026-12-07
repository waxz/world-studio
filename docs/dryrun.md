# Dry-run: joint commands on a hanging robot, before the real one

`studio dryrun SPEC` takes a robot (URDF), an actuator model and a list of joint commands, runs each command on the
robot hung by a fixed base in MuJoCo or Isaac Sim, and says what would go wrong on the real robot:

- a joint at its stop;
- a command beyond a limit;
- the motor at its torque limit;
- too fast;
- two of the robot's own bodies pressed together;
- beyond what the real robot already did in a reference recording.

It writes one `.npz` per command, `result.json`, and an HTML report with tables and per-joint charts.

![The real PACE commands replayed in the dry-run: target, simulated and real angles of ANYmal D](images/dryrun.jpg)

```bash
studio dryrun examples/dryrun/anymal_d_pace.yaml -o out/anymal       # 7 commands, 7 as expected, ~10 s
studio dryrun examples/dryrun/anymal_d_pace_real.yaml -o out/real    # with the real recording as the reference
studio dryrun SPEC --only chirp_gentle --cdn                          # one command; a 2 MB report instead of 10 MB
studio dryrun SPEC --simulator isaac                                  # in Isaac Sim (PhysX) instead of MuJoCo
```

The code is in `studio/dryrun/` (one module per step). The simulator side is `studio/workers/dryrun_mujoco.py`, run
by the MuJoCo worker, or `studio/workers/dryrun_isaac.py`, run by the Isaac worker (`OMNI_KIT_ACCEPT_EULA=YES`), both
through the worker's `dryrun` op. That keeps the studio free of simulator imports (D2).

## The seven steps

| step | module | what it does |
|---|---|---|
| 1. the model | `model.py` | Prepares the URDF (xacro, `package://`) and loads it with Pinocchio and Coal. Reports: <ul><li>total mass (every link; `computeTotalMass` leaves out a fixed root);</li><li>joints, limits (a placeholder limit, wider than ±6.2 rad, is flagged and not treated as a stop), effort and speed;</li><li>gravity torque and inertia at the start pose;</li><li>collision pairs (pairs on one body or joined by one joint are skipped, and so are pairs that already overlap at the start).</li></ul> |
| 2. the commands | `commands.py` | Joint targets at every step. Kinds: `chirp`, PACE's `pace_chirp`, `sine`, `hold`, `step`, `replay` of a recording (.npz, .npy, .csv, .json, .pt). Positive controls are made from the model (below). |
| 3. a check on the model | `precheck.py` | Follows the targets as if the joints tracked them exactly, with no simulator. Checks: <ul><li>beyond a limit;</li><li>faster than the speed limit;</li><li>the torque the motion needs (RNEA + armature·ddq + damping·dq + friction) against the motor's torque-speed line;</li><li>clearance between the robot's own shapes (Coal).</li></ul> |
| 4. the actuator | `actuator.py` | Two kinds (below): `pd_dc_motor`, PACE's PaceDCMotor in numpy, shared by the worker and the studio: <ul><li>PD on the encoder angle (with an encoder bias);</li><li>Isaac Lab's DCMotor torque-speed clip, capped at the effort limit;</li><li>a torque delay;</li></ul> or `implicit`, Isaac Lab's ImplicitActuator, a PD inside the simulator's solver. The simulator applies armature, viscous damping and Coulomb friction per joint (MuJoCo `dof_armature`, `dof_damping`, `dof_frictionloss`; PhysX joint armature and friction properties). `from_file` reads a PACE model file. |
| 5. the start | `commands.py` | Start pose: all zero, the URDF's zero, or set per joint. Then a cosine ramp to the first target (or a jump, or placed there directly), and a still hold. These steps have negative times; the command starts at 0. |
| 6. simulate and analyse | `run.py`, `analyze.py`, `workers/dryrun_mujoco.py` | <ul><li>Each command runs in a model of its own (the robot alone, fixed base at `base_height`, no ground by default).</li><li>Recording follows PACE's `data_collection.py`: sample k is the state before step k, when target k is sent.</li><li>Then the checks run, and a cross-check: Pinocchio's inverse dynamics on the simulated motion against the torques the simulator applied.</li></ul> |
| 7. the report | `report.py` | One HTML file (plotly inlined, so it opens offline). It has: <ul><li>the commands with what step 3 and step 6 found and the verdict;</li><li>the robot, actuator and start tables;</li><li>per-joint charts (angle, angle error, speed, torque, residual) with each finding marked;</li><li>the closest approach of the robot's shapes and the self-contact force over time.</li></ul> |

## The checks

| kind | found when |
|---|---|
| `nan` | the simulation blew up |
| `contact` | Either source counts: <ul><li>the simulator (MuJoCo contacts, PhysX contact reports): two of the robot's own bodies touch with more than `checks.contact_force` (1 N);</li><li>Pinocchio + Coal: their shapes overlap along the simulated angles.</li></ul> |
| `joint_limit` | a joint within `checks.stop_margin` (0.01 rad) of a real limit, or beyond it. MuJoCo's soft joint limit, like PhysX's, holds a joint a few mm short of the stop, so "at" rather than "beyond" is checked. |
| `command_limit` | a target beyond a real limit |
| `torque` | The PD asks more than the motor gives (by 0.5 N·m) for longer, in some 1 s window, than in any 1 s of the reference's replay, plus `torque_burst_steps`. Without a reference it is that many steps. A total over the run would let a 0.25 s burst pass after a 16 s reference. |
| `speed` | faster than the reference replay's peak × `speed_factor`, or `checks.max_speed`, or the actuator's no-load speed |
| `range` | During the command (t ≥ 0), outside the angles the real robot went through in the reference recording (± `angle_margin`). The way from the start pose is not compared. |

A command's `expect` lists the kinds the checks must find. `[]` means it must pass. A missed kind, or any finding on a
`[]` command, fails the run (exit code 1). Other findings on a control are allowed, and are shown dashed in the
report. For example, a joint stalled at its stop has also been commanded beyond it.

### Positive controls

`controls: true` (or `--controls`) adds commands made from the model's own numbers, each made to trip one check:

| control | how it is made | must find |
|---|---|---|
| negative | every joint ±0.1 rad at 1 Hz around the first command's mean pose | nothing |
| beyond limit | the first joint with a real limit, held 0.15 rad beyond it | joint_limit, command_limit |
| stall | the same joint, held far beyond its limit, so the stop holds it and the PD asks for full torque | joint_limit, command_limit, torque |
| torque | a swing of ±effort/kp. A PD reaches its torque limit only when the joint lags by effort/kp (ANYmal: 89/85 ≈ 1 rad). It runs at the lowest frequency where following it would need twice the effort, on a joint with room for it. | torque |
| torque, brief | the same swing for 0.25 s | torque |
| speed (with `checks.max_speed`) | 1.25× the speed limit, where the torque allows it | speed |

Self-collision and range controls depend on the robot's shape and on a recording, so they are written in the spec
(see the ANYmal examples).

## The actuator kinds

| `actuator.kind` | what it is | torque recorded |
|---|---|---|
| `pd_dc_motor` (default) | PACE's PaceDCMotor: Isaac Lab's DCMotor on the encoder angle (q + encoder offset), with a torque delay. Explicit: the torque is computed outside the simulator each step and applied as a joint force. `tests/test_dryrun.py` checks the clip against Isaac Lab's own `DCMotor` (within 5e-6 N·m). | the applied (clipped, delayed) torque |
| `implicit` | Isaac Lab's ImplicitActuator: the simulator's own PD drive, kp and kd on the joint, force limited to `effort_limit`. No torque-speed line (saturation is ignored) and no delay; a delay from a PACE file is dropped with a note, and an explicit `delay_steps` is an error. In MuJoCo it is a position actuator (gain kp, bias −kp·q − kd·dq, `forcerange` ±effort); in PhysX a joint drive. | MuJoCo: the actuator's force. Isaac: kp(q* − q) − kd·dq clipped to ±effort, the same estimate Isaac Lab reports. |

## The simulators

`simulator: mujoco` (default) or `isaac`, in the spec or with `--simulator`. The `physics` block sets:

- `integrator` (MuJoCo: Euler, implicitfast, implicit, RK4);
- `position_iterations` and `velocity_iterations` (PhysX TGS, 4 and 0);
- `self_collisions` (true);
- `joint_velocity_limit` (none: PhysX's own joint speed limit is lifted, so the speed check sees the motion).

What the Isaac run does, for each command:

1. converts the URDF with Isaac's URDF importer (cached) and references it at `/World/robot`, fixed base at
   `base_height`, on a new stage with gravity and `1/dt` steps per second (CPU, TGS);
2. sets self-collisions, the solver iterations and no sleeping on the articulation, a force drive on every joint, and a
   contact report on every body;
3. fixes two things the importer gets wrong for this use:
   - it keeps links joined by a fixed joint as bodies of their own, so PhysX filters only directly jointed pairs, and
     ANYmal's knee drive and shank touch all the time (29 mm deep). The pairs Pinocchio skips are filtered with
     `UsdPhysics.FilteredPairsAPI`;
   - a link without `<inertial>` (ANYmal's base) gets no mass, and PhysX then gives it the mass of its collision shapes
     at 1000 kg/m³ (52 kg, the robot 103 kg). Such links get 1 g, as in Pinocchio and MuJoCo;
   - a link without `<inertial>` and without shapes (ANYmal's `lidar_parent`) becomes a plain Xform inside its
     parent's body, and the joint to its child (the lidar) then goes to the world. The joint is moved onto the body
     that holds the Xform. Both fixes are `studio/workers/usd_fixes.py`, shared with the studio's Isaac scene;
4. sets armature, friction (static = dynamic = the joint's friction, viscous = its damping), speed limits and the drive
   (explicit: stiffness 0, damping 0, no force limit; implicit: kp, kd, force limit = effort) through the tensor API;
5. steps: reads q and dq, computes the torque, sets it as a joint force (or the target, for implicit), steps, and reads
   the contact report (pairs of the robot's own bodies, force = impulse / dt).

The step takes about 1 ms on the CPU (16.7 s of PACE commands, 6680 steps, in about 7 s).

The residual cross-check: PhysX applies joint friction and the stops inside its solver, so they stay in the residual.
With the PACE fit that is about 0.04 N·m; at a stop it is the stop's force (72 N·m in the stall control). With the
implicit actuator the recorded torque is an estimate of what the solver applied, so the residual is larger. The
checks do not use the residual; it is shown so a model mismatch can be seen.

## The spec

```yaml
name: anymal_d_pace
robot: {urdf: ../robots/anymal_d/anymal_d_simple_description/urdf/anymal.urdf, base_height: 1.0}
joints: [LF_HAA, LF_HFE, ...]          # or all; the order of every array
dt: 0.0025
simulator: mujoco                      # or isaac
physics: {integrator: Euler, position_iterations: 4, velocity_iterations: 0, self_collisions: true}
actuator:
  kind: pd_dc_motor                    # or implicit
  kp: 85.0
  kd: 0.6
  effort_limit: 89.0                   # default: the URDF's effort
  saturation: 140.0                    # stall torque of the torque-speed line (default: none, a flat limit)
  velocity_limit: 8.5                  # its no-load speed (default: the URDF's velocity)
  armature: {"*": 0.05, "*_KFE": 0.06} # per joint: a number, a list in joint order, or {name or pattern: value}
  from_file: pace_authors.json         # or: armature, damping, friction, encoder_bias, delay_steps, kp, kd from a PACE fit
initial: {joints: zero, start: ramp, ramp: 2.0, hold: 1.0}
reference: {file: real.npz, key: real_dof_pos, targets_key: real_des_dof_pos, time_key: null}   # optional
checks: {stop_margin: 0.01, contact_force: 1.0, clearance_warn: 0.02, max_speed: null}
controls: true
commands:
  - {name: chirp_gentle, kind: chirp, f0: 0.1, f1: 2.0, duration: 12, offset: {...}, amplitude: {...}, expect: []}
```

Relative paths are relative to the spec file.

## Checked against PACE and Isaac Lab

The real PACE commands (ANYmal D in the air, 16.7 s, from the PACE dataset, ETH Zurich, CC BY 4.0) were replayed
with the PACE authors' fitted joint parameters. Four runs were compared:

- the studio dry-run with ANYbotics' URDF, in MuJoCo and in Isaac Sim 6.2;
- the Isaac Lab dry-run in robot_world's `pace_safety`, using PACE's own environment and Isaac's ANYmal D asset;
- the real robot.

| RMS of the joint angle, degrees (12 joints, the command part) | mean | worst joint |
|---|---|---|
| studio (MuJoCo) vs Isaac Lab dry-run | 0.02 | 0.06 (RH_KFE) |
| studio (Isaac Sim) vs Isaac Lab dry-run | 0.004 | |
| studio (Isaac Sim) vs studio (MuJoCo) | 0.02 | 0.07 |
| studio (MuJoCo) vs the real robot | 1.07 | 1.88 (LH_HFE) |
| studio (Isaac Sim) vs the real robot | 1.06 | 1.88 (LH_HFE) |
| Isaac Lab dry-run vs the real robot | 1.06 | 1.88 (LH_HFE) |
| implicit actuator: Isaac Sim vs MuJoCo | 0.43 | |
| implicit actuator: Isaac Sim / MuJoCo vs the real robot | 1.03 / 1.10 | |

The applied torques of the MuJoCo dry-run and the Isaac Lab one differ by at most 0.08 N·m RMS; those of the studio's
Isaac run and Isaac Lab's by 0.02 N·m RMS. The implicit actuator differs more between the simulators: PhysX and
MuJoCo's `implicitfast` treat the drive's damping differently inside the step. In the studio run, MuJoCo's applied torques
and Pinocchio's inverse dynamics on the same motion agree to about 1e-13 N·m, while the torques are about 10 N·m RMS.

- **The residual.** With the semi-implicit Euler step, the identity RNEA(q, dq, ddq) + armature·ddq = τ − damping·dq′ +
  friction + stop holds exactly when both read the same masses, inertias and axes. A non-zero residual means the
  simulator's model is not the URDF's.
- **The checks.** With the recording as the reference, all 9 commands of `anymal_d_pace_real.yaml` came out as
  expected, in MuJoCo and in Isaac Sim, with either actuator kind. The 4 hand-written commands are the replay, a self-collision, a range and a speed command; the other 5 are
  the generated controls. Without the reference, all 7 of `anymal_d_pace.yaml` did.

Differences from the Isaac Lab dry-run that matter for safety:

- **Self-contact forces.** They are not comparable between simulators: MuJoCo reported 35 N where PhysX reported
  hundreds. The check only asks whether there is a contact, above 1 N.
- **Friction models.** MuJoCo's `frictionloss` is a constraint, while PhysX uses its own joint friction. With the
  authors' fit (friction ≤ 0.06 N·m) this makes no visible difference; for a fit with large friction, compare first.
- **The ANYbotics URDF.** It has placeholder limits (±3π) on HFE and KFE, so only HAA has real stops. Its effort is
  80 N·m where PACE uses 89, which is why the example spec sets `effort_limit`.

## Not done yet

- Isaac on the GPU pipeline (the dry-run runs PhysX on the CPU, one robot).
- A tab in the web app; the engine is a library (`DryRun(spec).prepare / precheck / simulate / save`) so one can call it.
- Velocity or torque commands (positions only), and a delay on the observation (PACE's `delay_mode: torque` only).
