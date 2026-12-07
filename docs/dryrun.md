# Dry-run: joint commands on a hanging robot, before the real one

`studio dryrun SPEC` takes a robot (URDF), an actuator model and a list of joint commands, runs each command on the
robot hung by a fixed base in MuJoCo or Isaac Sim, and says what would go wrong on the real robot:

- a joint at its stop;
- a command beyond a limit;
- the motor at its torque limit;
- too fast;
- two of the robot's own bodies pressed together;
- beyond what the real robot already did in a reference recording.

It writes, per command, the command's collection (`NAME.npz`, from t = 0), the whole run (`NAME.log.npz`) and, with
`--gif`, a picture of it (`NAME.gif`); then `result.json` and an HTML report with tables and per-joint charts.

The same spec then runs on the real robot. Simulator and robot go through one run loop (`sequence.py`), with the same
moves, safety monitor and recording, so their results compare directly:

| stage | command | what happens |
|---|---|---|
| 1. define | the spec (YAML): [Writing a spec](#writing-a-spec-step-by-step) | <ul><li>the robot (URDF), the actuator, the joints;</li><li>the start: pose, the move there, settling;</li><li>the commands: shapes (sine, chirp, sweep, square, triangle, PRBS, moves), replays, positions, speeds or torques;</li><li>the finish, the safety limits, the robot's connection.</li></ul> |
| 2. simulate | `studio dryrun SPEC` | Each command in MuJoCo or Isaac Sim. The checks run and the report is written. The safety monitor says where it would stop the robot. |
| 3. run on the robot | `studio dryrun SPEC --on hardware` | Only after a passing dry-run of the same commands. Each command runs like this: <ul><li>a move from where the joints are;</li><li>a hold until still;</li><li>the operator's go;</li><li>the command;</li><li>the stop: to rest, no jump in speed;</li><li>the finish.</li></ul> The monitor damps the robot at its first trip. The analysis and report are the same as in stage 2, plus loop timing, tracking error and measured vs model torque. |
| 4. compare | `studio dryrun SPEC --compare HWDIR` | The robot's run replayed in the simulator from the angles it started at. The difference in angle per joint. |

To rehearse stage 3 without the robot, set `hardware: {driver: emulator}`. The robot is then MuJoCo in real time, behind
the same TCP protocol. `examples/dryrun/anymal_d_shapes.yaml` goes through all four stages this way.

![The real PACE commands replayed in the dry-run: target, simulated and real angles of ANYmal D](images/dryrun.jpg)

```bash
studio dryrun examples/dryrun/anymal_d_pace.yaml -o out/anymal       # 7 commands, 7 as expected, ~10 s
studio dryrun examples/dryrun/anymal_d_pace_real.yaml -o out/real    # with the real recording as the reference
studio dryrun SPEC --only chirp_gentle --cdn                          # one command; a 2 MB report instead of 10 MB
studio dryrun SPEC --simulator isaac                                  # in Isaac Sim (PhysX) instead of MuJoCo
studio curve preview SPEC -o curves.html                              # the commands as the simulator gets them
studio curve fit rec.npz --key des_dof_pos -o cmd.yaml --html fit.html   # a recording's targets as a wave command
studio dryrun SPEC --on hardware [--only NAME] [--after DRYRUN_DIR]  # on the robot, after a passing dry-run
studio dryrun SPEC --compare hardware-NAME                            # the robot's run replayed in the simulator
studio hardware check SPEC                                            # connect and read the robot; no command sent
studio hardware emulate SPEC --port 5555                              # a stand-in robot (MuJoCo, real time, TCP)
```

The code is the standalone package `dryrun/` (the spec, the run loop, the monitor, the backends, and the analysis in
`dryrun/analysis/`; see [dryrun/README.md](../dryrun/README.md)); `studio/dryrun/` runs it in the studio's simulator
workers. Without the studio, `dryrun run SPEC --analyze` does the same in one process. The simulator side is
`dryrun/src/dryrun/backends/mujoco.py`, run by the MuJoCo worker, or `dryrun/src/dryrun/backends/isaac.py`, run by the
Isaac worker (`OMNI_KIT_ACCEPT_EULA=YES`), both through the worker's `dryrun` op. That keeps the studio free of simulator imports (D2).

## Writing a spec, step by step

A spec is one YAML file. It holds everything a run needs, and nothing is read from elsewhere. Its sections answer
six questions in order:

| section | the question |
|---|---|
| `robot`, `joints`, `dt` | Which robot, which joints, how often a command goes out? |
| `actuator` | How is each joint driven? |
| `initial` | Where does each joint start, how does it get there, and when is it ready? |
| `commands`, `finish`, `safety` | What is sent, and what stops it? |
| (the recording) | What is kept? Nothing to write: every run records the same arrays. |
| `hardware` | How is the real robot reached? |

[`examples/dryrun/ur5e_arm.yaml`](../examples/dryrun/ur5e_arm.yaml) is the worked example below: a 6-joint arm (the
UR5e in `examples/robots`), five commands. Its gains and friction are placeholders, not a fit of a real UR5e. Relative
paths are relative to the spec file.

### 1. The robot: URDF, joints, time step

```yaml
name: ur5e_arm                      # names the output folders
robot:
  urdf: ../robots/ur5e/ur5e.urdf    # .urdf or .xacro; package:// paths are found in `packages`
  packages: []                      # folders with ROS packages, besides the URDF's own
  base_height: 0.0                  # the base is fixed this high: 0 for an arm bolted down, 1.0 to hang a legged robot
  ground: false                     # a ground plane (a hanging test usually has none)
joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint]
dt: 0.002                           # s per tick: the controller's rate (500 Hz)
simulator: mujoco                   # or isaac
```

`joints` is the order of every per-joint list and of every recorded array (`all`: the URDF's movable joints). A joint
left out gets no torque: in the simulator it swings freely. List every joint the robot drives. Step 1 of the run prints what to check before trusting anything else:

```
[1 model] ur5e.urdf: 21.70 kg, 6 joints, 7 collision shapes, 15 pairs checked
[1 model] placeholder limits (not stops): shoulder_pan_joint, shoulder_lift_joint, wrist_1_joint, ...
```

- **The mass.** Compare it with the real robot's.
- **Limits.** A joint limit wider than ±6.2 rad is a placeholder, not a stop, so no `joint_limit` check runs on it.
  If the real joint has a stop, write it into the URDF.

### 2. The actuator: how each joint is driven

```yaml
actuator:
  kind: pd_dc_motor                 # the PD torque is computed each tick, clipped by the motor, applied
  kp: {"shoulder_*": 800.0, elbow_joint: 500.0, "wrist_*": 100.0}     # N m/rad
  kd: {"shoulder_*": 40.0, elbow_joint: 25.0, "wrist_*": 5.0}         # N m s/rad
  effort_limit: null                # N m; null: the URDF's
  velocity_limit: null              # rad/s; null: the URDF's
  saturation: null                  # stall torque of a torque-speed line; null: a flat effort limit
  armature: {"shoulder_*": 0.10, elbow_joint: 0.10, "wrist_*": 0.02}  # kg m^2: the rotor through the gear
  friction: {"*": 0.5}              # N m, Coulomb
  damping: 0.0                      # N m s/rad, viscous
  delay_steps: 0                    # ticks between computing a torque and applying it
  encoder_bias: 0.0                 # rad: the encoder's zero error
```

A per-joint value can be written three ways:
- a number, for every joint;
- a list in `joints` order;
- `{name or glob pattern: value}`, with `"*"` for the rest (otherwise 0).

The torque each tick is τ = kp (q\* − q_enc) + kd (dq\* − dq) + τ_ff. It is clipped to the motor's torque-speed line
and the effort limit, then delayed.

Where the numbers come from:

| setting | source |
|---|---|
| `kp`, `kd` | the gains your robot's controller will use |
| `effort_limit`, `saturation`, `velocity_limit` | the motor's datasheet (peak torque, stall torque, no-load speed after the gear) |
| `armature`, `friction`, `damping`, `delay_steps`, `encoder_bias` | a fit to the real robot; `from_file: fit.json` reads a PACE fit |

`kind: implicit` puts the PD inside the simulator's solver instead, which has no torque-speed line and no delay. See
[The actuator kinds](#the-actuator-kinds).

### 3. The initial state: the pose, the move there, ready

Before each command, the run loop moves the joints to a pose, holds them still, and only then starts recording:

```yaml
initial:
  pose: &home {shoulder_pan_joint: 0.0, shoulder_lift_joint: -1.57, elbow_joint: 1.57,
               wrist_1_joint: -1.57, wrist_2_joint: -1.57, wrist_3_joint: 0.0}
  from: zero                        # the simulation starts here; the robot starts wherever it is
  start: ramp                       # move to the pose (placed: start there, simulator only; jump: a step)
  ramp: 2.0                         # s at least
  max_speed: 0.5                    # rad/s at most
  profile: minjerk                  # cosine, minjerk, trapezoid, linear
  hold: 0.5                         # s at the pose
  hold_target: pose                 # the targets are the pose; the arm sags by its weight / kp
  settle: {position: null, speed: 0.02, time: 0.2, timeout: 3.0}   # then on until still
  confirm: false                    # on the robot: wait for Enter before each command
```

- **`pose`** can be:
  - `{joint or pattern: rad}`;
  - `zero` or `urdf`;
  - `first_target`, the command's own first target;
  - a row of a recording, `{file, key, row}`, for example the real robot's first angles.

  `&home` is a YAML anchor: the commands below reuse it as `*home`.
- **The move** starts from the joints' measured angles. It takes at least `ramp` s and at least the largest distance
  divided by `max_speed`.
- **`hold_target`** must match the commands:
  - `pose` holds at the pose's own angles. Gravity sags the joints by gravity torque / kp, as it will during a position
    command around the same pose, so nothing jumps at t = 0. Use it with `settle: {position: null}`, which checks
    stillness only, since the joints sag.
  - `settle` adds gravity torque / kp to the targets, so the joints stay exactly at the pose. A command whose targets
    are the pose then drops that offset at t = 0. On the UR5e the pre-check (step 3) flags it: a 0.02 rad step at the
    elbow, "10 rad/s". Use `settle` when the command's first target should be met with the joints already there, as PACE's
    real recording was.
- **`settle`** waits after `hold` until every joint is slower than `speed` for `time` s (and, with `position`, within
  that of the pose). If the joints aren't still after `timeout`, the robot stops, and the simulator says so.
- **`confirm: true`** makes the robot wait for the operator's Enter at the pose.

A command can override any of these with its own `initial: {...}`.

### 4. The control: commands, stop, finish, safety

Every command starts at t = 0 from the pose and sends a full joint command every tick: q\*, dq\*, τ_ff, kp, kd. The
example has one command of each common kind:

```yaml
commands:
  - name: wrist_sine                # a wave: one shape w(t) for all joints, scaled per joint
    kind: wave
    shape: {segments: [{ramp: 1.0, to: 1.0, ease: cosine}, {sine: 6.0, frequency: 0.5}, {move: 1.0, to: 0.0}]}
    centre: *home                   # target = centre + sign * amplitude * w
    amplitude: {"wrist_*": 0.3, "*": 0.0}
    expect: []                      # the checks must find nothing
  - {name: lift_chirp, kind: chirp, f0: 0.1, f1: 1.5, duration: 10.0, offset: *home,
     amplitude: {shoulder_lift_joint: 0.15, "*": 0.0}, expect: []}
  - name: elbow_square              # a step response, both ways; `rise` rounds the edges
    kind: wave
    shape: {segments: [{square: 4.0, frequency: 0.5, rise: 0.1}, {move: 0.5, to: 0.0}]}
    centre: *home
    amplitude: {elbow_joint: 0.1, "*": 0.0}
    expect: []
  - name: pan_velocity              # values in rad/s; q* is their integral from the pose
    kind: wave
    mode: velocity
    shape: {segments: [{sine: 4.0, frequency: 0.5}]}
    centre: 0.0
    amplitude: {shoulder_pan_joint: 0.4, "*": 0.0}
    expect: []
  - {name: hold_still, kind: hold, duration: 3.0, offset: *home, expect: []}   # the noise floor
stop: {time: 0.0, max_accel: null, hold: 0.5, release: 0.0}     # the defaults: to rest after each command
finish: {pose: initial, time: 1.5, max_speed: 0.5, profile: minjerk, hold: 0.3}
safety:
  max_tracking_error: 0.2           # rad: |q* - q| while a position is held
  max_target_step: 0.05             # rad between two ticks' targets
  max_torque: null                  # N m; null: the effort limit x 1.2
```

- **The kinds:**
  - `wave` builds a shape from segments: sine, chirp, sweep, square, triangle, PRBS, ramp, move, hold, step. See
    [Wave commands](#wave-commands-and-studio-curve).
  - `chirp` and `sine` take a per-joint `offset` and `amplitude`; `step` takes `offset`, `to` and `at`; `hold` takes
    `offset`.
  - `replay` sends a recording's targets.
- **`mode`** is `position` (the default), `velocity` or `torque`. `gains: {kp, kd}` sets this command's own gains.
  See [Command modes](#command-modes-position-velocity-torque).
- **`expect`** lists the problems the checks must find: `[]` for a command that must pass, or kinds such as
  `[joint_limit]` for a deliberate positive control.
- **`stop`** brings the joints to rest right after the command, from wherever it left them. A command can end
  moving: PACE's ends at 2 Hz, its knees at 6 rad/s. Each joint's speed at the last tick falls to 0 along a
  min-jerk curve, so the target goes on by speed × time / 2 and comes to rest with no jump in speed:
  - `max_accel` (rad/s², default: the command's own peak acceleration) bounds the slow-down, which takes
    1.875 × speed / `max_accel`, at least `time`;
  - the feed-forward torque fades out, and the command's own gains go back to the actuator's;
  - the targets stay inside the joint limits;
  - then `hold` s there;
  - `release` (s, default 0) lets the joints go at the very end: kp falls to 0 and kd rises to `hardware.damping`.
    Leave it at 0 for an arm under gravity, which sinks when let go.

  For a sine, stopping at the command's own acceleration ends within one amplitude (0.94 ×) of where it was.
  PACE's command stops 0.41 rad on in 0.14 s, with the same peak torque and tracking error as during the command.
  `enabled: false` goes straight from the command to the finish, as before.
- **`finish`** moves the joints to a pose after the stop and holds there. `initial`, the default, is the pose held
  before the command: every run ends where its command started, at rest. `none` ends where the stop left the joints.
- **`checks`** also sets the risks the report shows besides its findings (`tracking_error`, `drift`, `drift_window`,
  `settle_error`, `margin`, `limit_margin`): they do not fail a command but mark it "with care"
  ([dryrun/README.md](../dryrun/README.md), "Readiness").
- **`safety`** is checked on every tick, in the simulator and on the robot. On the robot, its first trip stops the
  run and damps the joints. Set the tracking limit just above what the dry-run shows: the UR5e's commands lagged up to
  0.16 rad on the emulator, against a limit of 0.2.

`studio curve preview SPEC` draws every command as it will be sent, with the move and hold before it, without a
simulator.

### 5. The collection: what is recorded

Nothing in the spec sets the recording. Every run records the same arrays, one tick per row, in `joints` order. Each
command's run goes through these phases:

| phase (the `phase` array) | |
|---|---|
| 0 approach | the move to the pose |
| 1 hold | the hold at the pose |
| 2 settle | on until still |
| 3 ready | waiting for the operator (`confirm`) |
| 4 record | the command, t ≥ 0 |
| 7 stop | to rest after the command, and its hold |
| 5 finish | the move back and its hold |
| 8 release | the joints let go: kp to 0 |
| 6 aborted | the safety monitor stopped the run |

The phases run in this order. The numbers of the first seven are kept from before the stop was added.

`time` is 0 at the command's first tick, and negative before it. As in PACE's `data_collection.py`, sample k is the
state read before command k is sent.

Two files per command:
- **`NAME.npz`, the collection**: the command alone, the ticks of the record phase. Its 1st sample is the state
  at t = 0, before the 1st command tick. Nothing from the way to the pose, the stop or the finish is in it.
- **`NAME.log.npz`, the whole run**: every tick from the start, `phase` saying which part it is. `--compare` and
  the GIFs read it.

Both have the same arrays:

| array | what |
|---|---|
| `time`, `phase` | s from the command's start; the phase above |
| `target`, `dq_target`, `tau_ff`, `kp`, `kd` | the command sent: q\*, dq\*, τ_ff and the gains |
| `q`, `q_enc`, `dq`, `tau` | the state: angle, the encoder's angle (with its bias), speed, torque applied or measured |
| `tau_pd`, `tau_clip` | the PD's torque, and after the motor's limits |
| `joints`, `start` | the joint names, and the angles the run started from |
| simulator only | `q_sim`, `dq_next`, `friction`, `limit`, `contact`, `tau_joint`, `residual` (Pinocchio's inverse dynamics against the applied torque) |
| robot only | `wall`, `late`, `read_latency`, `send_latency`, `t_robot`, `age`, and anything per joint the robot sends in `extra` (current, temperature, ...) |

For a fit or a plot:

```python
import numpy as np
d = np.load("dryrun-ur5e_arm-mujoco/wrist_sine.npz")          # the command alone, t from 0
t, q, target, tau = d["time"], d["q"], d["target"], d["tau"]
# PACE's names: des_dof_pos = target, dof_pos = q, dof_vel = dq, dof_torques = tau
log = np.load("dryrun-ur5e_arm-mujoco/wrist_sine.log.npz")    # the whole run
stop = log["phase"] == 7
```

The folders:
- `studio dryrun SPEC` writes to `dryrun-NAME-SIMULATOR/`;
- `--on hardware` writes to `hardware-NAME/`;
- `--compare` writes to `compare-NAME-SIMULATOR/`;
- `-o DIR` sets any of them.

Each folder has `NAME.npz` and `NAME.log.npz` per command (and `NAME.gif` with `--gif`), `result.json` (findings, events, monitor trips, timing) and `report.html`. To
judge commands against what the real robot already did, set `reference: {file, key, ...}` to a recording of it. See
[The checks](#the-checks).

### 6. Run it

```bash
studio dryrun examples/dryrun/ur5e_arm.yaml                          # 1. simulate: checks and report
studio dryrun examples/dryrun/ur5e_arm.yaml --on hardware            # 2. the robot (here the emulator)
studio dryrun examples/dryrun/ur5e_arm.yaml --compare hardware-ur5e_arm   # 3. the robot's run in the simulator
studio dryrun examples/dryrun/ur5e_arm.yaml --gif                    # 1. and a GIF per command
studio dryrun examples/dryrun/ur5e_arm.yaml --render hardware-ur5e_arm   # GIFs of a finished run
studio dryrun examples/dryrun/ur5e_arm.yaml --studio arm --live      # 1. shown live on the studio's robot `arm`
```

**Live in the studio.** `--studio ROBOT` shows each command in the studio's 3D view as it runs: the robot element
ROBOT of the open project must have `control: external` (the same joints). The run sends its angles and never waits
for the studio; `--live [SPEED]` paces the simulation to the wall clock (default 1x). It works with `--on hardware`
too (the measured angles). See dryrun/README.md, "Live in the studio".

**The dryrun link.** A project with several robots, or joints named otherwise, links them with a config file read by
two controllers (`examples/anymal_dryrun`: ANYmal and a UR5e arm):

| controller | where | what |
|---|---|---|
| `studio:dryrun_link.py` | inner (the simulation loop) | per robot: reads its topic, renames the joints, moves the robot (`control: external`), shows the run's state in its Live panel, logs it |
| `studio:dryrun` | external (a process; Start and Stop in the Project tab) | runs each robot's dry-run at once (`studio dryrun SPEC --studio-topic TOPIC ...`), in a simulator or on the real robot |

```yaml
# project.yaml
controllers:
  - {use: studio:dryrun_link.py, config: dryrun_link.yaml}
  - {use: studio:dryrun, type: external, config: dryrun_link.yaml, autostart: false}   # waits for Start

# dryrun_link.yaml (studio/dryrun/link.py has every key)
robots:
  - robot: anymal                     # the robot element
    topic: studio_anymal_dryrun       # default {ns}_{robot}_dryrun
    joints: {}                        # dryrun's name -> the robot's
    prefix: ""                        # the others: prefix + dryrun's name
    run: {spec: ../dryrun/anymal_d_pace_real.yaml, on: mujoco, only: [real_commands], live: 1.0}
  - robot: arm
    topic: studio_arm_dryrun
    run: {spec: ../dryrun/ur5e_arm.yaml, on: mujoco, only: [lift_chirp], live: 1.0}
```

- **The state.** dryrun sends it with the angles, in a robot program's status: the command, where it runs (on mujoco,
  on isaac, on the robot), its phase, the monitor's first trip ("would stop: ..." in a simulator), done or error.
  The robot's Live panel shows it; the inner controller logs it (the link, each command, the phases at debug level,
  the trip, the end, the link gone), and once per robot the joints that do not match. Between runs a robot holds
  its last pose.
- **Where it runs.** `run.on`: `mujoco` or `isaac` (paced by `live`), or `hardware`: the spec's hardware block (TCP
  bridge, Python driver, emulator), after a passing simulator run (`after`, the gate). From the studio a robot run
  needs `yes: true` and the entry's `autostart: false`: pressing Start is the operator's go, for every command
  (nothing reads a terminal). Stop ends it as Ctrl-C does: the robot is damped. Otherwise it is refused, with the
  command to run it from a terminal instead.
- **Started elsewhere.** A run from a terminal shows the same way: `--studio-topic TOPIC` (the config's topic).
  `--studio ROBOT` still writes the robot's own command topic, with no controller needed (and no renaming).
- **The entries.** `config` (a file relative to the project, the same for both) and `autostart` are fields of any
  controller entry: an inner controller sees its file as `io.config_path`, an external one as
  `STUDIO_CONTROLLER_CONFIG`.

```bash
~/.venv-studio/bin/studio serve examples --project anymal_dryrun      # Play (MuJoCo), then Start studio:dryrun
~/.venv-studio/bin/studio dryrun examples/dryrun/anymal_d_pace_real.yaml --studio-topic studio_anymal_dryrun --live
```

Checked with a studio MuJoCo worker holding the project and `studio.dryrun.link` running both robots' runs at once
(`--live 4`): every pose each robot showed was one of its run's (1.5e-6 and 1.4e-6 rad), and both Live panels and
the log followed each run to done. The robot run from the studio is checked by the tests (refused without its go,
its command line), not on a robot or the emulator.

**GIFs.** `--gif` draws each command's run as `NAME.gif`: the robot as it moved, with the phase and the time under
it. MuJoCo draws it offscreen, whichever simulator ran it (or the robot: `--render` draws the measured angles of a
hardware folder). No display is needed: MUJOCO_GL defaults to `egl`. The options:
- `--gif-phases record`: the command alone;
- `--gif-fps` (default 25) and `--gif-size` (default 480x360);
- the whole PACE run (18.6 s) is 464 frames, 3.4 MB.

On the UR5e example:

1. **Simulate.** All 5 commands pass in MuJoCo (5/5 expectations met, about 20 s each). The pre-check flags torque
   on `elbow_square`: it assumes the joints follow the square's corners exactly. The simulation, where the PD lags
   instead, finds nothing.
2. **The robot.** The emulator runs at 500 Hz (period 2.00 ms, p99 2.04 ms). Tracking is within 0.16 rad, and the
   monitor finds nothing.
3. **Compare.** The simulator replays the emulator's runs within 0.01 to 0.04° RMS.

For a real robot, replace `hardware: {driver: emulator}` with your connection. See [On the real robot](#on-the-real-robot).

A second worked example, [`examples/dryrun/pace_anymal_in_air/`](../examples/dryrun/pace_anymal_in_air/README.md),
reproduces PACE's ANYmal D in-air recording from a spec alone: the authors' actuator fit, the robot's start angles as
numbers and the command as a closed-form curve, with no recording read. Its `verify.py` checks the run against
PACE's own data: the command within 0.21° of the targets sent, the start exact, and the angles 1.08° RMS from the
robot (PACE's simulation: 0.83°).

## The seven steps

The modules are in the standalone package `dryrun/src/dryrun/` ([dryrun/README.md](../dryrun/README.md)):
- the core: `spec.py`, `waves.py`, `commands.py`, `sequence.py`, `safety.py`, `actuator.py`, `record.py`, the robot
  drivers and simulators in `backends/`; numpy, PyYAML and pydantic only;
- `analysis/`: `model.py`, `precheck.py`, `checks.py` (step 6's checks and cross-check), `analyze.py` (a run's folder
  analysed: `analysis.json`), `report.py`, `render.py` (GIFs), `curve.py`; Pinocchio, Coal and plotly.
`studio/dryrun/run.py` runs the simulation in a studio worker and the analysis in the same process.

| step | module | what it does |
|---|---|---|
| 1. the model | `model.py` | Prepares the URDF (xacro, `package://`) and loads it with Pinocchio and Coal. Reports: <ul><li>total mass (every link; `computeTotalMass` leaves out a fixed root);</li><li>joints, limits (a placeholder limit, wider than ±6.2 rad, is flagged and not treated as a stop), effort and speed;</li><li>gravity torque and inertia at the start pose;</li><li>collision pairs (pairs on one body or joined by one joint are skipped, and so are pairs that already overlap at the start).</li></ul> |
| 2. the commands | `commands.py`, `waves.py` | A low-level joint command at every step: target angle q\*, target speed dq\*, feed-forward torque, kp and kd. Kinds: <ul><li>`wave`: one shape built from segments (sine, chirp, sweep, triangle, square, PRBS, ramp, move, hold, step), with each joint's own centre, amplitude and sign; below;</li><li>`chirp`, PACE's `pace_chirp`, `sine`, `hold`, `step`;</li><li>`replay` of a recording (.npz, .npy, .csv, .json, .pt).</li></ul> Modes: `position`, `velocity`, `torque` (below). Positive controls are made from the model (below). `studio curve` fits and previews commands (`curve.py`). |
| 3. a check on the model | `precheck.py` | Follows the targets as if the joints tracked them exactly, with no simulator. Checks: <ul><li>beyond a limit;</li><li>faster than the speed limit;</li><li>the torque the motion needs (RNEA + armature·ddq + damping·dq + friction) against the motor's torque-speed line;</li><li>clearance between the robot's own shapes (Coal).</li></ul> |
| 4. the actuator | `actuator.py` | Two kinds (below): `pd_dc_motor`, PACE's PaceDCMotor in numpy, shared by the worker and the studio: <ul><li>PD on the encoder angle (with an encoder bias);</li><li>Isaac Lab's DCMotor torque-speed clip, capped at the effort limit;</li><li>a torque delay;</li></ul> or `implicit`, Isaac Lab's ImplicitActuator, a PD inside the simulator's solver. The simulator applies armature, viscous damping and Coulomb friction per joint (MuJoCo `dof_armature`, `dof_damping`, `dof_frictionloss`; PhysX joint armature and friction properties). `from_file` reads a PACE model file. |
| 5. the start | `commands.py`, `sequence.py` | The pose each joint is held at before the command (below): the command's first target, all zero, the URDF's zero, set per joint, or a row of a recording. The way there: <ul><li>the simulation is placed there, or moved there (time, top speed, profile);</li><li>a still hold, with the targets at the pose or holding it against gravity;</li><li>optionally on until the joints are still, and the operator's go (on the robot).</li></ul> These steps have negative times. The command starts at 0 with its own first target, which can differ from the pose. Each command can set its own start. |
| 6. simulate and analyse | `session.py` (or the studio's `run.py`), `sequence.py`, `safety.py`, `analysis/checks.py`, `backends/mujoco.py` | <ul><li>Each command runs in a model of its own: the robot alone, fixed base at `base_height`, no ground by default.</li><li>The run loop takes it through its phases (below), with the safety monitor on every tick.</li><li>Recording follows PACE's `data_collection.py`: sample k is the state before step k, when command k is sent.</li><li>Then the checks run, and a cross-check: Pinocchio's inverse dynamics on the simulated motion against the torques the simulator applied.</li></ul> |
| 7. the report | `report.py` | One HTML file (plotly inlined, so it opens offline). It has: <ul><li>the commands with what step 3 and step 6 found and the verdict;</li><li>the robot, actuator and start tables;</li><li>per-joint charts (angle, angle error, speed, torque, residual) with each finding marked;</li><li>the closest approach of the robot's shapes and the self-contact force over time.</li></ul> |

## The checks

| kind | found when |
|---|---|
| `nan` | the simulation blew up |
| `contact` | Either source counts: <ul><li>the simulator (MuJoCo contacts, PhysX contact reports): two of the robot's own bodies touch with more than `checks.contact_force` (1 N);</li><li>Pinocchio + Coal: their shapes overlap along the simulated angles.</li></ul> A contact only the simulator has is a warning, not a finding: see "The simulator's contacts against Coal". |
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
| `pose` | `first_target` (default; for velocity and torque commands, `from`): the command's own first target. `zero`, `urdf`, `{name or pattern: rad}`, or `{file, key, row}`: a row of a recording, e.g. `{file: real.npz, key: real_dof_pos, row: 0}` for the real robot's first angles. In the recorded frame (what the encoder reports). |
| `start` | `placed`: the simulation starts at the pose, at rest. `ramp`: a move there from `from` over `ramp` s. `jump`: the targets step to the pose at once, from `from`. On the robot it is always a move, from wherever the joints are: `ramp` (at least 2 s) and `max_speed` (default 0.5 rad/s there). |
| `max_speed` | rad/s: the move takes at least the largest distance / `max_speed`. |
| `profile` | the move's shape: `cosine` (default), `minjerk` (no speed and acceleration at either end), `trapezoid`, `linear`. |
| `from` | where the simulation starts for `ramp` and `jump` (default `zero`). The old key `joints` means `from`. |
| `hold` | s still at the pose before the command (1.0). |
| `hold_target` | `pose`: the targets are the pose, and gravity sags the joints from it (by gravity torque / kp: ANYmal's HAA about 5°). `settle`: the targets carry the pose's weight (pose + gravity torque / kp, from Pinocchio), so the joints stay at the pose, like a robot that has been standing still there. |
| `settle` | `{position, speed, time, timeout}`: after `hold`, hold on until every joint is within `position` rad of the pose and slower than `speed` rad/s for `time` s. `position: null` checks the speed alone (with `hold_target: pose`, where the joints sag). If the joints are not still after `timeout` s, the robot stops; the simulator says so and goes on. |
| `confirm` | on the robot: wait at the pose until the operator presses Enter, then record. |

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
target = centre + sign · amplitude · w. The shape is built from segments (`dryrun/src/dryrun/waves.py`):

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
      - {triangle: 4.0, frequency: 1.0}         # constant speed up and down
      - {square: 4.0, frequency: 0.5, duty: 0.5, rise: 0.05}   # +-1, each edge a ramp of `rise` s
      - {prbs: 5.0, bit: 0.1, seed: 1, rise: 0.02}   # a random +-1 every `bit` s (system identification)
      - {move: 1.5, to: -0.5, profile: minjerk} # point to point: minjerk, trapezoid (accel), cosine, linear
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

Square, triangle and PRBS have corners: the targets' acceleration is unbounded there. So step 3, which assumes the
joints follow the targets exactly, reports the torque at the corners. Step 6 shows what the PD controller actually
does; `rise` rounds the edges.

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

## Command modes: position, velocity, torque

Every step sends a full low-level joint command: q\*, dq\*, τ_ff, kp, kd. The PD then gives
τ = kp (q\* − q_enc) + kd (dq\* − dq) + τ_ff, limited by the motor (`actuator.py`). A command's `mode` says what its
values are:

| mode | the values are | sent |
|---|---|---|
| `position` (default) | target angles | q\* = the values. `feedforward: true` also sends their speed as dq\*. |
| `velocity` | target speeds, rad/s | dq\* = the values; q\* = their integral from the pose held, so the PD follows both. `gains: {kp: 0}` gives a pure velocity loop. |
| `torque` | feed-forward torques, N·m | τ_ff = the values, with q\* held at the pose. kp = kd = 0 unless `gains` says otherwise. Careful on a robot. |

`gains: {kp, kd}` (a number, per joint, or patterns) sets this command's gains; the move, hold and finish keep the
actuator's. Any kind (`wave`, `sine`, `replay`, …) can be used in any mode: a `wave` in `velocity` mode is a speed
profile. With the `implicit` actuator, the per-step gains go to the simulator's drive. dq\* and τ_ff are applied
beside the drive, so the effort limit does not cover them there.

## The run loop: one command, simulated or real

`dryrun/src/dryrun/sequence.py` runs a command the same way in the simulator worker and against the robot. It goes tick
by tick (dt) through these phases:

| phase | what happens |
|---|---|
| approach | From the joints' *measured* angles to the pose's target. The move takes `max(ramp, distance / max_speed)` with the `profile`. With `jump`, or `placed` in the simulator, there is no approach. |
| hold | `hold` s at the pose's target. |
| settle | With `settle`: on until the joints are still at the pose, or `timeout`. |
| ready | On the robot with `confirm`: holding until the operator says go. |
| record | The command itself, t ≥ 0. |
| stop | `stop: {time, max_accel, hold, release}`: from the command's last target and speed to rest along a min-jerk curve, inside the joint limits, then a hold. On by default (`enabled: false`: none). |
| finish | `finish: {pose: initial \| zero \| urdf \| {…} \| none, time, max_speed, profile, hold}`: a move there after the stop, then a hold. |
| release | With `stop.release` > 0: kp falls to 0 over that time, kd rises to `hardware.damping`. The monitor's tracking check is off: the angle may leave the target. |
| aborted | The safety monitor stopped the run: kp = 0, kd = `hardware.damping`. |

Each tick:

1. The state is read. Sample k is the state before step k, as PACE records it.
2. The phase picks the command.
3. The monitor checks both.
4. The recorder keeps them.
5. The backend applies the command.

The recording (`NAME.log.npz`; `NAME.npz` is its record phase) has:

- `phase`;
- the command sent: `target`, `dq_target`, `tau_ff`, `kp`, `kd`;
- the state: `q`, `q_enc`, `dq`, `tau`.

In the simulator it also has `q_sim`, `tau_pd`, `tau_clip`, `friction`, `limit`, `contact` and `dq_next`. On the
robot it also has:

- `wall`, `read_latency`, `send_latency` and `late`;
- the robot's own clock;
- anything per joint the robot sends in `extra` (current, temperature, …).

`time` is 0 at the first record step. `result.json` has the events: settled or not and after how long, the operator's
go, and the monitor's trips.

## The safety monitor

`safety.py` looks at every tick, before the command goes out. It works in the controller's frame, where targets and
encoder angles compare directly.

| trip | when |
|---|---|
| `nan` | a measured value is not a number |
| `joint_limit` | a measured angle within `position_margin` (0.02 rad) of a real stop |
| `command_limit` | a target beyond a real stop less the margin |
| `tracking` | \|q\* − q\| above `max_tracking_error` (0.8 rad; PACE's real chirp lagged up to 0.53) while kp > 0 |
| `speed` | above `max_speed` (default: the actuator's no-load speed × 1.2) |
| `torque` | the last measured (or, in the simulator, applied) torque above `max_torque` (default: the effort limit × 1.2) |
| `target_step` | a target jumps more than `max_target_step` (0.25 rad) in one tick |
| `watchdog` | no new state from the robot for `watchdog` s (0.05) |
| `collision` | two of the robot's own collision shapes closer than `collision_margin` (3 mm) at the measured angles or at the target: the collision guard, below |

`enforce`:

- `hardware` (default): the first trip stops the robot, damps its joints, and runs no further commands.
- `always`: the simulator stops there too.
- `never`: trips are only reported.

In the simulator the dry-run log and report list every trip as "the monitor would stop at …". A hardware run needs a
dry-run with none.

### The collision guard

A simulator builds its own collision shapes from the URDF (MuJoCo a mesh's convex hull, Isaac a convex
decomposition), and a real robot has no simulator. The guard uses the URDF's own shapes in Pinocchio + Coal, the
same code on the robot and after a simulated run (`analysis/model.py`, `Guard`):

- **The pairs.** Before a run, a sweep over the joint ranges (4 000 poses, cached in `~/.cache/dryrun/guard`) keeps
  the pairs that ever come within 5 cm; the others cannot touch. ANYmal: 180 of 702 pairs.
- **The margin.** `safety.collision_margin` (3 mm; `null`: off). A pair already closer than twice that in the start
  pose (shapes built close) gets half its start distance.
- **Every tick on the robot**, at the measured angle and at the target (the target leads, so it sees a collision
  coming): about 16 us a check for ANYmal. A hit trips the monitor like a joint limit. A robot run needs Pinocchio
  where it runs; without it the run is refused unless `collision_margin: null`.
- **After a simulated run** the analysis applies the same guard to every tick (a `collision` finding, serious: the
  gate refuses it), so the simulators' venvs need no Pinocchio. The simulator's own contacts (`contact`) are a second
  opinion (next section).
- **`control_collision`**, a positive control with `controls: true`: the smallest swing near the centre pose where
  two of the robot's own shapes overlap by 5 mm (ANYmal: the hind thighs together); the guard must find it.

The default comes from ANYmal: the PACE commands (the real robot's among them) pass 6.5 to 8.8 mm close (base and
thighs, at the angles and at the targets); a 1 cm margin stopped them all. Commands that collide go below 0.

### The simulator's contacts against Coal

The report's checklist has a table "Self-contacts: the simulator against the URDF's shapes", per pair of links
(`checks.contact_pairs`, also in `analysis.json` as `contact_pairs`):

| verdict | when | what it means |
|---|---|---|
| both | the simulator's contact force is above `checks.contact_force` (1 N) and the URDF's shapes (Coal) come within `checks.contact_agree` (5 mm) of each other, or Coal does not check the pair | a contact: a `contact` finding |
| simulator | only the simulator: the URDF's shapes stay farther apart | its shapes differ from the URDF's (a mesh's convex hull fills a concave link): a warning, and its push is in the run |
| urdf | only the URDF's shapes overlap | the simulator did not collide them (self-collisions off, or a pair it filtered): a `contact` finding all the same |

A robot whose hulls touch where the URDF's shapes do not can set `physics.self_collisions: false`: MuJoCo then
collides none of the robot's own bodies (only the ground), so false contacts do not push the joints, and Coal alone
decides. ANYmal (primitives): the three commands that touch (`self_collision`, `control_torque_LF_HFE`,
`control_collision`) are all "both".

The exact clearance after a run measures only the pairs a yes/no query finds within `checks.clearance_range` (5 cm);
the others count as "over 5 cm". On meshes the yes/no query is about 100x cheaper than a distance: the UR5e spec's
analysis went from 2 min 35 s to 34 s with the same `analysis.json`. `clearance_range: null` measures every pair.

## On the real robot

```yaml
hardware:
  driver: tcp              # tcp | python | emulator
  host: 192.168.0.10
  port: 5555
  timeout: 0.5             # s for a reply
  rate: null               # Hz; default 1 / dt
  joint_map: {LF_HAA: lf_haa, ...}   # the robot's name or index per joint (default: the same names)
  sign: 1.0                # robot = sign * model + offset (angles); speeds and torques: sign
  offset: 0.0
  send_gains: true         # false: the robot keeps its own kp and kd
  damping: 2.0             # kd when the monitor stops the robot (kp = 0)
  require_dryrun: true     # a simulator dry-run of the same commands must have passed
  emulator: {noise: 0.0005, latency_steps: 1, watchdog: 0.1}
```

There are three drivers (`dryrun/src/dryrun/backends`):

- **`tcp`**: a bridge on the robot's side (its SDK, ROS, a fieldbus master) that speaks JSON lines:
  - `hello` → `{joints, rate}`;
  - `read` → `{t, q, dq, tau, extra}`;
  - `command {seq, q, dq, kp, kd, tau}`;
  - `damp {kd}`;
  - `close`.

  Arrays are in the robot's joint order, in rad, rad/s and N·m. `dryrun/src/dryrun/backends/emulator.py` is a working
  example of the server side.
- **`python`**: a class of yours around the SDK, in a file. `examples/dryrun/hardware/driver_template.py` lists its
  five methods: `connect`, `read`, `command`, `damp`, `close`.
- **`emulator`**: the spec's robot in MuJoCo, stepped in real time behind the TCP protocol. Like a robot, it holds its
  start pose until the first command, and damps when commands stop for 0.1 s or when told to. `--on hardware` starts
  it; `studio hardware emulate SPEC` starts it alone, so another driver or tool can connect.

`--on hardware`:

1. builds the commands in the robot's own frame (no encoder bias: the robot's encoder is the truth);
2. checks the gate: the dry-run folder (`--after`, default `dryrun-NAME-SIMULATOR`) must have each command with the
   same hash, no error, no monitor trip, and none of nan, contact, joint_limit, command_limit or torque (`--force`
   skips this);
3. asks for `yes` (`--yes` skips it);
4. runs the commands back to back, with no pause, since the robot's watchdog would damp it.

The loop keeps the rate itself, sleeping and then spinning the last half millisecond. After a stall it carries on
from the present tick rather than catching up in a burst. Ctrl-C damps the joints and stops.

`studio hardware check SPEC` connects and reads the state a few times without sending a command. Use it to see the
joint map, the signs and offsets, and the read latency before anything moves.

## Analysis on the robot, and the robot against the simulator

A hardware run writes the same files as a dry-run (`hardware-NAME/`: npz, `result.json`, `report.html`). The same
checks run on the measured data:

- the joint stops;
- the command limits;
- the torque limit (the PD torque from the commands and the measured state, against the motor's torque-speed line);
- the speed.

No contact or friction torques are measured, so those are zero. The report's Run table adds, per command:

- the time in each phase;
- the events;
- the monitor's trips;
- the loop's period (mean, p99, max) and late ticks;
- the tracking error during the command.

The Pinocchio residual compares the model's inverse dynamics with the *measured* torque.

`studio dryrun SPEC --compare hardware-NAME` replays what the robot was sent, every tick of every phase, in the
simulator. It starts from the robot's first measured angles, at rest. It writes:

- the RMS and maximum angle difference per joint, over the whole run and over the command;
- `compare.json`;
- the arrays;
- `compare.html`: per joint, the target, the robot and the simulator.

On the emulator (`anymal_d_shapes.yaml`, 1 tick of latency, 0.0005 rad noise) the replay is within 0.07 to 0.13° RMS.
On a real robot this difference is the real-to-sim gap the model has to close.

## The actuator kinds

| `actuator.kind` | what it is | torque recorded |
|---|---|---|
| `pd_dc_motor` (default) | PACE's PaceDCMotor: Isaac Lab's DCMotor on the encoder angle (q + encoder offset), with a torque delay. Explicit: the torque is computed outside the simulator each step and applied as a joint force. `tests/test_dryrun.py` checks the clip against Isaac Lab's own `DCMotor` (within 5e-6 N·m). | the applied (clipped, delayed) torque |
| `implicit` | Isaac Lab's ImplicitActuator: the simulator's own PD drive, kp and kd on the joint, force limited to `effort_limit`. No torque-speed line (saturation is ignored) and no delay; a delay from a PACE file is dropped with a note, and an explicit `delay_steps` is an error. In MuJoCo it is a position actuator (gain kp, bias −kp·q − kd·dq, `forcerange` ±effort); in PhysX a joint drive. | MuJoCo: the actuator's force. Isaac: kp(q* − q) − kd·dq clipped to ±effort, the same estimate Isaac Lab reports. |

## The simulators

`simulator: mujoco` (default) or `isaac`, in the spec or with `--simulator`. The `physics` block sets:

- `integrator` (MuJoCo: Euler, implicitfast, implicit, RK4);
- `position_iterations` and `velocity_iterations` (PhysX TGS, 4 and 0);
- `self_collisions` (true; false: the robot's own bodies do not collide in the simulator, only Coal checks them);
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
     that holds the Xform. Both fixes are `dryrun/src/dryrun/urdf/usd_fixes.py`, shared with the studio's Isaac scene;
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
initial: {pose: first_target, start: ramp, from: zero, ramp: 2.0, max_speed: null, profile: cosine, hold: 1.0,
          hold_target: pose, settle: null, confirm: false}   # or per command
stop: {enabled: true, time: 0.0, max_accel: null, hold: 0.5, release: 0.0}   # to rest after the command
finish: {pose: none, time: 2.0, hold: 0.5}       # or initial, zero, urdf, {joint: rad}, a row of a file
safety: {enforce: hardware, position_margin: 0.02, max_tracking_error: 0.8, max_target_step: 0.25, watchdog: 0.05}
hardware: {driver: tcp, host: 192.168.0.10, port: 5555, damping: 2.0}   # optional: the real robot
reference: {file: real.npz, key: real_dof_pos, targets_key: real_des_dof_pos, time_key: null}   # optional
checks: {stop_margin: 0.01, contact_force: 1.0, clearance_warn: 0.02, max_speed: null}
controls: true
commands:
  - {name: chirp_gentle, kind: chirp, f0: 0.1, f1: 2.0, duration: 12, offset: {...}, amplitude: {...}, expect: []}
  - {name: push, kind: wave, mode: torque, gains: {kp: 20, kd: 1}, shape: {...}, amplitude: {"*_KFE": 4.0}}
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
  [dryrun_webui.md](dryrun_webui.md) weighs the ways to add it.
- A delay on the observation in the simulator (PACE's `delay_mode: torque` only).
- A concrete driver for a particular robot's SDK: there is a template, the TCP protocol and the emulator.
- The web app does not show hardware runs yet; the HTML report does.
