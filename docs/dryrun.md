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
studio curve preview SPEC -o curves.html                              # the commands as the simulator gets them
studio curve fit rec.npz --key des_dof_pos -o cmd.yaml --html fit.html   # a recording's targets as a wave command
```

The code is in `studio/dryrun/` (one module per step). The simulator side is `studio/workers/dryrun_mujoco.py`, run
by the MuJoCo worker, or `studio/workers/dryrun_isaac.py`, run by the Isaac worker (`OMNI_KIT_ACCEPT_EULA=YES`), both
through the worker's `dryrun` op. That keeps the studio free of simulator imports (D2).

## The seven steps

| step | module | what it does |
|---|---|---|
| 1. the model | `model.py` | Prepares the URDF (xacro, `package://`) and loads it with Pinocchio and Coal. Reports: <ul><li>total mass (every link; `computeTotalMass` leaves out a fixed root);</li><li>joints, limits (a placeholder limit, wider than ±6.2 rad, is flagged and not treated as a stop), effort and speed;</li><li>gravity torque and inertia at the start pose;</li><li>collision pairs (pairs on one body or joined by one joint are skipped, and so are pairs that already overlap at the start).</li></ul> |
| 2. the commands | `commands.py`, `waves.py` | Joint targets at every step. Kinds: `wave` (one shape built from segments, each joint with its own centre, amplitude and sign; below), `chirp`, PACE's `pace_chirp`, `sine`, `hold`, `step`, `replay` of a recording (.npz, .npy, .csv, .json, .pt). Positive controls are made from the model (below). `studio curve` fits and previews commands (`curve.py`). |
| 3. a check on the model | `precheck.py` | Follows the targets as if the joints tracked them exactly, with no simulator. Checks: <ul><li>beyond a limit;</li><li>faster than the speed limit;</li><li>the torque the motion needs (RNEA + armature·ddq + damping·dq + friction) against the motor's torque-speed line;</li><li>clearance between the robot's own shapes (Coal).</li></ul> |
| 4. the actuator | `actuator.py` | Two kinds (below): `pd_dc_motor`, PACE's PaceDCMotor in numpy, shared by the worker and the studio: <ul><li>PD on the encoder angle (with an encoder bias);</li><li>Isaac Lab's DCMotor torque-speed clip, capped at the effort limit;</li><li>a torque delay;</li></ul> or `implicit`, Isaac Lab's ImplicitActuator, a PD inside the simulator's solver. The simulator applies armature, viscous damping and Coulomb friction per joint (MuJoCo `dof_armature`, `dof_damping`, `dof_frictionloss`; PhysX joint armature and friction properties). `from_file` reads a PACE model file. |
| 5. the start | `commands.py` | The pose each joint is held at before the command (below): the command's first target, all zero, the URDF's zero, set per joint, or a row of a recording. The simulation is placed there, or moved there from another pose; then a still hold, with the targets at the pose or holding it against gravity. These steps have negative times; the command starts at 0 with its own first target, which can differ from the pose. Each command can set its own start. |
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

## The start (step 5)

PACE's real recording does not start at its first target. ANYmal hangs still at angles 6-7° (HAA) and 1.5-3.5° (HFE)
away from it, and the first command is a step. `initial` (for the spec, or `initial:` on one command) says where each
joint is before the command and how it gets there:

| key | values |
|---|---|
| `pose` | `first_target` (default): the command's own first target. `zero`, `urdf`, `{name or pattern: rad}`, or `{file, key, row}`: a row of a recording, e.g. `{file: real.npz, key: real_dof_pos, row: 0}` for the real robot's first angles. In the recorded frame (what the encoder reports). |
| `start` | `placed`: the simulation starts at the pose, at rest. `ramp`: a cosine move there from `from` over `ramp` s. `jump`: the targets step to the pose at once, from `from`. |
| `from` | where the simulation starts for `ramp` and `jump` (default `zero`). The old key `joints` means `from`. |
| `hold` | s still at the pose before the command (1.0). |
| `hold_target` | `pose`: the targets are the pose, and gravity sags the joints from it (by gravity torque / kp: ANYmal's HAA about 5°). `settle`: the targets carry the pose's weight (pose + gravity torque / kp, from Pinocchio), so the joints stay at the pose, like a robot that has been standing still there. |

The PACE spec starts its two PACE commands as the real robot did:

```yaml
initial: &real_start
  pose: {file: ~/data/pace/fit_data/commands.npz, key: real_dof_pos, row: 0}
  start: placed
  hold: 1.0
  hold_target: settle
```

The simulated angles at t = 0 are then the real ones: 0.00° off in MuJoCo and 0.015° in Isaac Sim. Before, with a ramp
from zero to the first target, they were up to 2.07° off. Over the whole command the difference from the real robot
stays 1.07° RMS: what is left is the model, not the start.

## Wave commands and `studio curve`

A `wave` command is one normalized shape w(t) that every joint follows with its own centre, amplitude and sign:
target = centre + sign · amplitude · w. The shape is built from segments (`studio/dryrun/waves.py`):

```yaml
- name: my_sweep
  kind: wave
  shape:
    start: 0.0                                  # w at t = 0
    segments:
      - {ramp: 2.0, to: 1.0}                    # s; straight to the crest (ease: cosine for a smooth one)
      - {hold: 0.5}
      - {step: -1.0}                            # jump, no time
      - {sine: 4.0, frequency: 2.0}
      - {chirp: 10.0, f0: 0.1, f1: 2.0}         # law: linear (default) or exponential
      - {sweep: [[0, 0.5], [3.0, 1.0], [5.0, 2.0]]}   # (s, Hz), the frequency piecewise linear between points
  centre: {"*_HAA": 0.0, "?F_HFE": 0.3}
  amplitude: {"*_HAA": 0.2, "*_HFE": 0.4}
  sign: [1, 1, 1, -1, ...]                      # -1: the joint runs the wave the other way
```

An oscillating segment carries on from where the curve is (`phase: auto`): from the phase of the oscillation before it,
or from the current value in the direction the curve was moving. A ramp to the crest followed by a sine has no jump.
`amplitude` and `centre` on a segment scale it within w.

`studio curve fit FILE --key KEY` finds such a command in a recording:

1. per joint, the centre and amplitude of its targets;
2. the sign, and a check that all joints share one shape (within `--tolerance`, 0.1 % of the amplitude; otherwise
   replay the recording);
3. the shape: a ramp to the first crest if the curve goes there straight, then a sweep whose frequency points
   (`--knots-per-cycle`, 2) are fitted by least squares to the phase at every crest and zero crossing, and a sine where
   the frequency stays within 1 %, fitted with one frequency so that its phase does not drift.

It prints the error per joint, writes the command as YAML (`-o`) and a chart (`--html`).

`studio curve preview SPEC` draws every command as the simulator gets it: the way to the start, the hold, the command,
with the joint limits and the reference recording's targets and angles. `--export DIR` writes each command's targets
as npz and csv. Neither needs a simulator.

### PACE's real command

`data_collection.py` in PACE sends `(sin(phase) + bias) · direction · scale`, a linear chirp from 0.1 to 10 Hz over
20 s, and places the robot at the first target in simulation. The real ANYmal recording (16.7 s) is different:

| | front legs | hind legs |
|---|---|---|
| HAA: centre, amplitude | 0, 0.2 rad | 0, 0.2 rad |
| HFE | +0.3, 0.4 rad | -0.3, 0.4 rad |
| KFE | -1.0, 0.5 rad | +1.0, 0.5 rad |

- One shape for all 12 joints (within 2 × 10⁻⁷ of their amplitude), with the script's signs `[1, 1, 1, -1, 1, 1, 1, -1, -1,
  -1, -1, -1]`: left and right HAA mirrored, front and hind HFE and KFE opposite.
- The shape: a straight ramp from 0.043 to the crest in 2.27 s, waves whose frequency rises unevenly from 0.46 Hz to
  2 Hz by 12 s, then 2 Hz to the end. It is not the script's chirp (correlation 0.01).
- `studio curve fit` reproduces the targets within 0.21° RMS (mean of the joints). The worst, 2.4°, is in the last
  80 ms, where the recording slows down before it ends. Simulated from the fitted curve, the joints follow the replay's
  motion within 0.02° RMS.

The PACE spec runs both: `real_commands` (the recording replayed) and `pace_real_curve` (the fitted wave),
each with `compare_reference: true` or as a replay of the reference, so the report draws the real angles beside them.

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
initial: {pose: first_target, start: ramp, from: zero, ramp: 2.0, hold: 1.0, hold_target: pose}   # or per command
reference: {file: real.npz, key: real_dof_pos, targets_key: real_des_dof_pos, time_key: null}   # optional
checks: {stop_margin: 0.01, contact_force: 1.0, clearance_warn: 0.02, max_speed: null}
controls: true
commands:
  - {name: chirp_gentle, kind: chirp, f0: 0.1, f1: 2.0, duration: 12, offset: {...}, amplitude: {...}, expect: []}
```

Relative paths are relative to the spec file.

## Checked against PACE and Isaac Lab

The real PACE commands (ANYmal D in the air, 16.7 s, from the PACE dataset, ETH Zurich, CC BY 4.0) were replayed
with the PACE authors' fitted joint parameters, starting like the Isaac Lab dry-run: a move from all zero to the first
target (the real start, above, changes the result by less than 0.01° RMS). Four runs were compared:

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
- **The checks.** With the recording as the reference, all 10 commands of `anymal_d_pace_real.yaml` came out as
  expected in MuJoCo. The 5 hand-written commands are the replay, the fitted PACE curve, a self-collision, a range
  and a speed command; the other 5 are the generated controls. In Isaac Sim, all 9 did before the fitted curve and the
  real start were added (with either actuator kind), and both PACE commands with the real start pass. Without the
  reference, all 7 of `anymal_d_pace.yaml` did.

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
