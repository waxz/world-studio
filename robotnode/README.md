# robotnode

A robot as nodes on fastmq (`docs/architecture.md`, step 2). Two nodes and their link, one config file:

| part | what | needs |
|---|---|---|
| `link` | the data link on linkmsg: the robot side writes `JointState` and reads `JointCommand`; the controller side reads `JointState`, writes `JointCommand` and `RunStatus`. Joint names mapped (`link.joints`). fastmq, or an in-process `Bus` | numpy, linkmsg, fastmq |
| `controller` (`control/`) | the motion: tasks asked on the link turned into joint commands every control step. Pinocchio kinematics and inverse kinematics, path planning (joint and straight tool-line S-curves, your planners), motion control (feed-forward torque), replays and recording; the `reach` controller (the tool to each point). A `forward` task passes joint commands of your own on, through a guard (range, speed, stale stream) | pinocchio |
| `runner` | the robot: MuJoCo, Isaac Sim, or the real motors (`hardware`, through motorlab), its joints driven by the configured actuator. Applies the newest command, steps, publishes the state; holds where it is before the first command and when commands stop for `command_timeout` s; the Coal collision check; on the motors a safety guard a joint and each motor's own watchdog | mujoco, pydantic, trimesh; pinocchio for the Coal check; motorlab for the motors |

## The workflow: commands

Two nodes, each a process, meet on the link (fastmq topics named in the config's `link:`). Clients ask them for motion.

| command | what | runs |
|---|---|---|
| `runner CONFIG [--backend mujoco\|isaac\|hardware]` | **node**: the robot (a simulator or the real motors) | until Ctrl-C (or `--duration`) |
| `controller CONFIG` | **node**: the motion (tasks to joint commands; `reach`: the points) | until Ctrl-C (`reach`: until done) |
| `task CONFIG --kind K [--params JSON]`, `--csv FILE`, `--replay NAME`, `--stop ID` | **client**: ask for a task (hold, home, teleop, replay, record, disturb, forward), follow it | until it ends |
| `target CONFIG X Y Z [R P Y]` | **client**: a teleop task, the end-effector's target (IK, planning) | a moment |
| `stream CONFIG --csv FILE` | **client**: a forward task, your joint angles streamed in real time (no planning, the guard) | the CSV's time |
| `selftest CONFIG` | **check**: runner and controller in one process, simulated (never the motors), as fast as it goes | until done |
| `bringup CONFIG [--hold S]` | **check**: the real motors connected, enabled, against their ranges, disabled | seconds |
| `cell PROJECT`, `line PROJECT` | a project's robots and line in one MuJoCo; the line alone | until Ctrl-C |

The old names still work: `sim` (runner), `control` (controller), `local` (selftest), `--runner` (`--backend`).

```bash
python -m robotnode runner examples/robots/ur5e_teleop.yaml                       # 1: the robot (MuJoCo)
python -m robotnode controller examples/robots/ur5e_teleop.yaml                   # 2: the motion
python -m robotnode target examples/robots/ur5e_teleop.yaml 0.45 0.2 0.35         # 3: the tool there (IK, a planned path)
python -m robotnode stream examples/robots/ur5e_teleop.yaml --csv joints.csv      #    or your own joint angles, checked
python -m robotnode runner examples/robots/ur5e_teleop.yaml --backend hardware    # the same controller on the real motors
```

### Your own joint commands: a forward task (`control/forward.py`)

The controller's other tasks plan. A `forward` task does not: your program streams joint commands on `link.forward`
(`JointCommand`: q, and dq, tau_ff, kp, kd where it has them) at its own rate, and every control step the controller
passes the newest on to the runner after a guard:

| check | what happens |
|---|---|
| refused | a frame with an angle that is not a number, or already older than `timeout` when it comes: dropped, counted |
| range | an angle outside the joint's range (the URDF's, `margin` inside): clipped to it |
| speed | a step larger than `max_speed` x dt: rate-limited (a jump becomes a ramp at `max_speed`); dq clipped too |
| stale | no frame for `timeout` s: held where the last command left it (phase `wait`), until frames come again |
| fill | no `tau_ff`: inverse dynamics at the command (`controller.feedforward`); no gains: the controller's |

Params: `timeout` (s, default 0.1), `max_speed` (rad/s, a number or one a joint; default `controller.max_speed`),
`margin` (rad). What the guard did is the task's message (the studio's Tasks tab, `task --stop`'s log). The runner
keeps its own checks. From Python:

```python
from robotnode.link import JointStream
s = JointStream(cfg, timeout=0.1)     # a forward task started; frames on link.forward
s.send(q, dq)                         # at your rate (tau_ff=, kp=, kd= too)
s.stop()                              # the arm to rest, held
```

## Run the UR5e between two points

```bash
# one process, MuJoCo + Pinocchio, as fast as it goes (a check): exit 0 when every point is within --tol (2 mm)
python -m robotnode selftest examples/robots/ur5e_reach.yaml

# the same in Isaac Sim (PhysX), in Isaac's Python
OMNI_KIT_ACCEPT_EULA=YES ~/.venv-isaac/bin/python -m robotnode selftest examples/robots/ur5e_reach.yaml --backend isaac

# two processes over fastmq, in real time (--backend isaac: the simulator in Isaac Sim)
python -m robotnode runner examples/robots/ur5e_reach.yaml        # the runner (MuJoCo)
python -m robotnode controller examples/robots/ur5e_reach.yaml    # the controller (Pinocchio), exits when done
```

Two Python environments run everything: MuJoCo's (`~/.venv`, on w1 `~/.venv-mujoco4`: MuJoCo, Pinocchio, Coal, viser) and Isaac
Sim's (`~/.venv-isaac`: the same packages beside isaacsim). `../worldstudio/run.sh setup` makes the first. Steel runs in the first
too (`pip install newton==1.9.0`, which brings Warp; an NVIDIA card). In WSL its commands put Windows' driver first by themselves;
for a script or a test of your own: `LD_LIBRARY_PATH=/usr/lib/wsl/lib`. Inside this repository `linkmsg/src` is put on the path when not installed. Topics are
`{STUDIO_LINK_NS}_{name}` (default `studio_ur5e_state`, ...), so the studio can show the arm.

`../worldstudio/run.sh` starts each of these with the right venv and paths (`setup`, `runner`, `controller`,
`selftest`, `bringup`, `isaac`, `demo`, `test`).

## Tasks: `controller.kind: task`

A robot's nodes take **tasks** (`robotnode/tasks.py`). A request (`TaskRequest` on `link.request`) starts or stops
one. Each node serves its kinds and publishes its task table (`TaskStatus` on `{link.tasks}_controller` and
`_runner`): every task's state, phase, message, progress and result.

| kind | node | exclusive | params |
|---|---|---|---|
| hold | controller | yes | none: the arm to rest, held |
| home | controller | yes | `q` (default `controller.home`, else `robot.initial`): there, then done |
| teleop | controller | yes | `frame`, `path`: the pose and joint targets followed, until stopped |
| replay | controller | yes | `settle`, `feedforward`; the waypoints on `link.task` (below) |
| record | controller | no | `duration` (none: until stopped), `channels` (default all: `position`, `velocity`, `torque`, `command`, `target`, `sensors`): every control step on `link.record` (and `_signals`) |
| compliance | controller | no | `mode` (`position`, `joint`, `cartesian_impedance`, `force`), `update`, `stiffness`, `damping`, `wrench`, `axes`, `frame`, `kp_scale`, `kd_scale`, `kp`, `kd`, `tau_ff`, `gravity`, `ramp`, `max_force`, `max_torque`: how the end-effector meets the world (below) |
| disturb | runner | no | `link`, `force` (N), `torque` (N m; world frame, at the link's centre of mass), `duration`, `ramp` |

- **Exclusive tasks** drive the arm, one at a time; a new one preempts the one running. A stopped one brings the arm
  to rest as quickly as its limits allow (the shortest jerk-limited stop) and holds it. With none, the controller
  holds.
- **Alongside:** record and disturb run beside them.
- **Disturb in each simulator:** MuJoCo sets `xfrc_applied` on the link's body. Isaac (PhysX) uses the tensor API's
  `ArticulationView.apply_forces_and_torques_at_position` in the world frame, at the link's centre of mass
  (`get_link_transforms` and `get_coms`). PhysX clears an applied force after every step, so the runner applies it
  again before each step. In Isaac, a frame fixed on a link (tool0) takes its body's force.
- **Targets** (`link.target`, `link.joint_target`) are taken only while a teleop task runs. `controller.kind: teleop`
  (the older configs) starts a teleop task at once.

```bash
python -m robotnode task examples/robots/ur5e_teleop.yaml --kind home
python -m robotnode task examples/robots/ur5e_teleop.yaml --kind disturb --params '{"link": "wrist_3_link", "force": [0, 0, -30], "duration": 1.5}'
python -m robotnode task examples/robots/ur5e_teleop.yaml --kind record --params '{"duration": 5}'
python -m robotnode task examples/robots/ur5e_teleop.yaml --csv traj.csv --deg     # a replay
python -m robotnode task examples/robots/ur5e_teleop.yaml --stop 123456
```

In Python, `TaskClient(cfg).start(kind, **params)`, `start_replay(t, q, ...)` and `stop(id)`; in one process,
`controller.start_task(kind, **params)`.

Checked in MuJoCo:
- home reached;
- a replay preempted by hold, and hold stopped (the arm at rest);
- a 1 s record task beside them, 250 samples;
- a replay that never settles ends in error;
- targets ignored until a teleop task runs;
- a 50 N disturbance on the wrist bends the arm down and loads the shoulder (more than 5 N m), and the arm comes back
  when it ends.

The same push in both simulators (the UR5e held by its PD at the initial pose, on wrist_3_link):

| | MuJoCo | Isaac |
|---|---|---|
| 30 N down: tool0 sinks | 12.0 mm | 13.0 mm |
| 3 N m about z: wrist 3 turns | 1.72° | 1.69° |
| released: tool0 back within | < 0.001 mm | < 0.001 mm |

## Teleoperation (a teleop task)

The end-effector follows the target pose another program sends on `link.target` (linkmsg's `PoseTarget`), or the
joints follow a joint target on `link.joint_target` (`JointTarget`, from jogging a joint); the newer of the two
wins. The senders: worldstudio's Teleop tab, or the terminal.

```bash
python -m robotnode runner examples/robots/ur5e_teleop.yaml                 # the runner
python -m robotnode controller examples/robots/ur5e_teleop.yaml             # the task controller, until Ctrl-C
python -m robotnode target examples/robots/ur5e_teleop.yaml 0.45 0.2 0.35            # a position (m, base frame)
python -m robotnode target examples/robots/ur5e_teleop.yaml 0.4 -0.2 0.3 3.1416 0 1.5708   # and rpy (rad)
python -m robotnode target examples/robots/crx10ia_teleop.yaml 0.55 0.25 1.1 --frame J6_link --position-only
python -m robotnode selftest examples/robots/ur5e_teleop.yaml --target 0.45 0.2 0.35 --duration 4   # one process: a check
python -m robotnode target examples/robots/ur5e_teleop.yaml 0.49 0.13 0.49 3.93 0 -1.57 --path joint  # a planner
```

- **The target:** a position and a unit quaternion in the robot's base frame. The metadata names the frame (any
  frame of the URDF that moves; default `robot.tip`) and says whether the orientation counts (`pose` or
  `position`). The same target sent again is skipped, so a sender can repeat it for controllers that start later
  (the studio does, every 0.2 s).
- **Each new target:** inverse kinematics for that frame, seeded by the last goal, so the arm keeps its
  configuration. An unreachable target is refused: the reason goes in RunStatus's message and the arm keeps its
  last goal.
- **Two planners.** A target names its own in its metadata (`path`); otherwise `controller.path` applies. The
  examples use `line`.

  | planner | how | limits |
  |---|---|---|
  | `joint` | the joints move to the IK solution | `max_speed`, `max_acc`, `max_jerk` per joint |
  | `line` (Cartesian) | the end-effector moves on the straight line and turns about one axis at the same time, both finishing together; differential IK (damped least squares) follows it each step | `max_lin_speed`, `max_lin_acc`, `max_lin_jerk`, `max_ang_speed`, `max_ang_acc`, `max_ang_jerk`, and the joints' `max_speed`, `max_acc`, `max_jerk` |

  - **The joint planner** is quick, but the end-effector's path is not a line: a target that only turns the tool
    swings it too.
  - **The line planner** turns the tool in place. With the orientation free (`position`), it solves for the position
    alone, so a frame with fewer than six joints above it can follow a line too. Before the move, a look-ahead (IK at
    12 poses along the line) slows the whole move where the joints need it, braking included. Each step is also
    shortened if a joint would still go over its limits. If the joints cannot follow the line (a singularity, or out
    of the frame's reach), the reference returns to where they are and the message says so. A joint at its range
    limit stops the move.
- **Each step: an S-curve** (`control/scurve.py`), online:
  - **The rule:** each step takes the largest jerk from which the axis can still make the shortest jerk-limited stop
    (a closed form) on the goal, without going over its speed limit. The jerk is constant over a step, so position,
    speed and acceleration are exact.
  - **Joint space:** each joint has its own S-curve.
  - **The line:** x, y, z and the rotation vector each have one, their limits shared out by each axis's part of the
    move. From rest they keep in step, so the path is the line.
  - **The look-ahead and the safety net** bound the joints' jerk too.
  - **Checked on random moves:** never over the speed, acceleration or jerk limit, also when the goal moves
    mid-motion. Rest to rest, the median is within 1% of the shortest S-curve, the worst 22% longer.
  - **Landing:** the last step settles at most J·dt³/6 (UR5e: 0.3 µrad). That is the one place the motion is not an
    S-curve; seen as jerk from position differences, it is up to 1.8 J at that one step.
  - A planner change mid-motion carries the speed and acceleration over. Each command carries q, dq and the
    feed-forward torque (RNEA with the planned acceleration), with the config's gains. The feed-forward torque is
    smooth: on the UR5e its largest change between 20 ms samples is 0.64 N·m, against 15 N·m without the jerk limit.
- **A joint target** (`JointTarget`, per joint by name) is clipped to the joints' ranges and taken in joint space.
- **Phases:** `wait` (no target yet: it holds where the arm was), `move`, `hold`. It never finishes.

Checked in MuJoCo:
- **Planners compared** on the UR5e's commanded tool, joint planner then line planner:

  | move | joint: off the straight line | line: off the line |
  |---|---|---|
  | a 45° tilt in place | 53.4 mm | 0.00 mm |
  | 20 cm plus a 60° turn | 82.5 mm | 0.00 mm |
  | 30 cm along x | 47.9 mm | 0.00 mm |

  The joints stay within `max_speed` and `max_acc` on both arms. In the simulator, through the studio, a 45° tilt in
  place moved the tool 0.1 mm with `line` and 28.8 mm with `joint`.
- the UR5e to a position (0.004 mm) and to a pose (0.000 mm);
- the CRX-10iA to a position with `ee_link` (0.007 mm) and with `J6_link` (0.001 mm);
- an unreachable target refused.

`examples/robots/crx10ia_teleop.yaml`:
- **Mass:** 38.03 kg compiled; FANUC gives about 40 kg.
- **Base:** its URDF lifts `base_link` 0.75 m on a pedestal joint with no pedestal shape, so `base_pos` z is −0.75
  to put the base on the ground. Its targets are in the URDF root's frame.
- **Gains** (`crx10ia_actuator.yaml`): not identified. Holding the initial pose takes up to 18% of J3's effort limit.

## Your own code: planners and joint controllers

Both are named in the config by `file.py:Class` (from the config's folder) or `module:Class`; `plugins.py` has the
interfaces, `examples/robots/plugins/` one of each, used by the tests.

```yaml
controller:
  planners:                                  # teleop: more planners, chosen like joint and line
    quintic: plugins/quintic_planner.py:QuinticPlanner
runner:
  joint_controller: plugins/pd_gravity.py:PDGravity    # MuJoCo: your torque law, every physics step
```

- **A planner** gets `start(q, v, a, target)` for each new target (a pose `{pos, R, frame}` or `{joints}`), then
  `step(dt) -> (q, v, a)` every control step until `done`. The teleop controller sends what it returns, with the
  feed-forward torque. A planner that raises is said in RunStatus, and the arm is held. worldstudio's planner switch
  lists the config's planners beside the built-in ones. The example, `quintic`, moves every joint on one quintic
  from the current speed and acceleration.
- **A joint controller** replaces the runner's drives: `__call__(t, q, dq, cmd) -> tau` every physics step, then
  clipped to the effort limits; the reported torque is what it applied. It runs explicitly, so a PD needs
  kd·dt/I < 2: give light joints their drives' armature (`runner.actuator.armature`). The UR5e's last wrist spins
  off without it, and the runner warns at the start. The example, `pd_gravity`, applies the commanded PD plus the
  feed-forward torque, or gravity compensation when there is no feed-forward. MuJoCo only for now (Isaac refuses it).

### Control modes: MIT command, impedance, force (a compliance task, `control/compliance.py`)

A drive in MIT mode takes five numbers per joint, `tau = kp (q* - q) + kd (dq* - dq) + tau_ff`, and every mode below ends as that command.
A `compliance` task runs beside the teleop (or hold) task; stopping it returns to position control, a new one replaces it, and `update: true`
changes the running one in place (the Control tab's *Control mode* card does this as you edit).

| mode | the command |
|---|---|
| `position` | the planner's `q*`, `dq*`, the config's gains, feed-forward by inverse dynamics (the default) |
| `joint` | the same reference with your gains (`kp_scale`, `kd_scale`, or `kp` / `kd` per joint) and torque (`tau_ff`, `gravity`) |
| `cartesian_impedance` | the end-effector a spring and damper (`stiffness`, `damping`: x y z rx ry rz) to the pose the planner commands: `kp` 0, `tau_ff = g(q) + J^T (K e + D (v* - v))` |
| `force` | the same with the stiffness off on `axes`, and `wrench` (`frame` base or tool) as the command there: the damping makes it a speed, `F / D` |

Your own laws (`controller.compliance: {name: file.py:Class}`, interface in `plugins.py`, examples `admittance.py` and `sine_wrench.py` in
`examples/robots/plugins/`) are more modes: a tab each in the panel with the settings they declare. A record or replay task's `gains`
channel keeps the command's `kp`, `kd` per joint and the mode's wrench beside `q*`, `dq*`, `tau_ff` (a PD drive and an MIT drive read the
same command); a replay design's `gains` scale the config's `kp`, `kd`.

All ramp in over `ramp` s, cap the force (`max_force`, `max_torque`) and push away from the joints' limits. They need the measured speed
(the runner's state). Not on replay or forward tasks. `examples/rebot_b601_rs_mit` runs the reBot on MIT-mode drives, `examples/rebot_mit` all three reBot arms.

When a mode ends, or another one or a move home replaces it, the arm goes on from where it is: a tool that sank or was pushed away stays
there (it does not jump back to the old target). While no command comes (before the controller starts, after a reset, when it stops), a
simulated arm is held with its gains and the model's gravity torque; a real arm (`runner.kind: hardware`) with its gains alone, so it sags a little.

## Replay tasks: a joint trajectory, collected (a replay task)

The teleop controller also runs **tasks**: a joint trajectory with timestamps, sent on `link.task` (`TrajectoryPoint`,
one message a waypoint, the header in the layout: the initial state, the settle rule, feed-forward, gains).

| phase | what |
|---|---|
| approach | the joints to the initial state on the joint S-curve |
| settle | held there until steady: every joint within `tol_q` and slower than `tol_dq` for `hold` s (defaults 2 mrad, 0.01 rad/s, 0.5 s); not steady within `timeout` (10 s): stopped, an error |
| replay | the waypoints at the robot's time since the replay began, interpolated; feed-forward RNEA plus the task's own torque |
| done | held at the last waypoint; teleop goes on from there |

- **Recording:** every control step of a task goes out on `link.record` (`RecordSample`): the measured angle, speed
  and torque beside the command. Where the robot has no torque sensor its torque is NaN and stays NaN. With
  `controller.record_dir` set, each recording is also saved as npz. A replay is refused when a waypoint is outside a
  joint's range, faster than the URDF's velocity limit, or starts more than 0.1 rad from its initial state.
- **Stopping a task:** a pose or joint target that comes later stops it.
- **Sending:** waypoints go in paced chunks; the topic keeps 1024. RunStatus says "task N: loaded", or "incomplete"
  if waypoints were lost; the senders resend until loaded.

```bash
python -m robotnode task examples/robots/ur5e_teleop.yaml --csv traj.csv --deg   # header: t, then the joints' names
```

**Torque:** every runner's state carries each joint's torque: in MuJoCo the drive's force (implicit) or the applied
torque (explicit, or your joint controller). At rest it is the gravity torque: checked against RNEA within 5%.

Checked in MuJoCo:
- a 2 s two-joint sine task: approach, settle, replay; 500 recorded steps; tracked within 0.01 rad; saved;
- a task that never settles stops with the reason, and a joint target stops a running task;
- the quintic planner reaches its target within the speed limit;
- with the PD + gravity joint controller (armature 0.05), the arm holds and follows a joint target.

## Sensors: `sensors:`

```yaml
sensors:
  - {name: wrist_ft, kind: force_torque, link: flange}   # the force and torque between the link and its parent
  - {name: tool_imu, kind: imu, link: tool0}             # acceleration (gravity in) and turn rate
```

Both runners send them on `link.sensors` (`Signals`, names `<sensor>.fx` ... `.tz`, `.ax` ... `.gz`) with every
state, in the link's frame:
- **force_torque** (N, N m): the force and torque the link's parent puts on it. A push on the tool reads opposite to
  the push: 30 N down on `tool0` reads fx −29.9 N at the UR5e's flange (whose x points out of the tool).
- **imu**: acceleration with gravity in (m/s²: at rest it reads 9.81 up) and turn rate (rad/s).

MuJoCo: a site at the link and MuJoCo's force, torque, accelerometer and gyro sensors on it. Isaac (PhysX, the tensor
API): force_torque from the link's incoming joint force; imu from the link's acceleration and velocity, moved to the
sensor's point. PhysX merges a massless link fixed to its parent (the UR5e's `flange`, `tool0`) into that body; a
force_torque there reads every outside force on the body, from Newton's law on it (its incoming joint force, its
weight, its mass times its acceleration; its turning inertia left out), and the runner says so at the start.
On the UR5e the F/T is at `flange`, which carries the tool (`ft_frame` hangs off `wrist_3_link` beside it and carries
nothing). A record task keeps the sensors (channel `sensors`).

## Bearing loads: `runner.joint_loads` and `bearings:`

```yaml
runner: {joint_loads: true}     # off by default: a force/torque sensor at every joint costs simulator time
bearings:                       # how each joint is supported (default, then per joint); all optional
  default: {span: 0.07, rated_radial: 1500, rated_axial: 800}   # m between the two bearings; N one bearing may carry; N axial
  wrist_2_joint: {span: 0.018, offset: 0.0, rated_moment: 20}   # offset: origin to the middle of the pair along the axis; N m rated
```

With it on, the runner adds a `force_torque` sensor (above) per joint, named `jl_<joint>`, at the child link's frame (the URDF joint's frame): MuJoCo's
force/torque sensors on a site there, Isaac's `get_link_incoming_joint_force`. The wrench holds everything the joint transmits. Along the joint's axis it is
the torque of the drive (it matches the state's torque); the rest is carried by the bearings and the housing: the **overturning moment** `|M - (M.a)a|`, the
**radial shear** `|F - (F.a)a|` and the **axial force** `F.a`. The two bearings' radial loads come from statics (not `M / span` alone): the shear and
the moment about the joint origin shared by the pair at `offset ± span/2`. The studio's Control tab shows them in the **Bearing loads** card (nothing is
read, and the card says so, when the option is off), now and the largest since Reset (every frame the runner sends), with the shares of the ratings:
the peak moment of `rated_moment` (default `rated_radial x span`) and the bearing's load of `rated_radial`. `robotnode/joint_loads.py`.
A simulator's reaction is a rigid-body load: add a dynamic and a safety factor (a stop and backlash give more), and use C0 for the static check and the
dynamic rating for the life.

The same scene in both (the UR5e held, `tests/isaac_sensors.py`):

| | MuJoCo | Isaac |
|---|---|---|
| 30 N down on tool0: flange fx | −29.91 N | −29.90 N |
| at rest: tool0's IMU, along its z (down) | −9.802 m/s² | −9.800 m/s² |
| an IR beam through the wrist | blocked at 0.415 m | blocked at 0.418 m |
| a laser banner beside the arm | 0 beams | 0 beams |

## The asset library: `world.assets`

Material-handling equipment and sensors as assets (robotnode/assets): the main studio's generators
(studio/workers/shapes.py, copied), each written as a **URDF** (its shapes: a visual where drawn, a collision where it
collides; one fixed link) and an **asset.yaml** (what a URDF cannot hold: its kind, every number, its sensors' beams,
its category). URDF is fine for static equipment; it has no sensors and no conveyor motion, hence the yaml.

```bash
python -m robotnode.assets list                # the library
python -m robotnode.assets build [DIR]         # every asset written (default robotnode/assets/library/, committed)
python -m robotnode.assets show belt_conveyor length=2
```

| asset | kind | |
|---|---|---|
| belt_conveyor, roller_conveyor | belt, roller | straight, 3 m by 0.6 m, legs and frames; travel along +x, the surface at 0.75 m |
| curved_belt_90, curved_roller_90 | curved_belt, curved_roller | 90°, radius 1 m; the origin at the circle's centre |
| pusher_diverter | diverter | a belt section with a paddle pusher |
| wheel_sorter | wheel_sorter | pop-up steerable wheels in a deck |
| elevator_2_levels | elevator | four masts, a roller carriage, two levels |
| chute_bin, chute_slide | chute | a bin; a bin with a slide from a conveyor's height |
| parcel_source | source | where parcels appear (robotnode line): an area on a conveyor's start |
| ir_sensor | ir_sensor | a photo-eye: one beam across (along y) |
| laser_banner, laser_banner_top | laser_banner | a light curtain: 16 beams across; 24 looking down |

A world places them (a library name, its numbers changed by `params`; or any URDF of boxes, cylinders, spheres and
STL meshes, fixed joints only, with an asset.yaml beside it for its sensors):

```yaml
world:
  assets:
    - {name: infeed, asset: belt_conveyor, pos: [-0.2, -0.9, 0], params: {length: 1.6, width: 0.5, height: 0.4}}
    - {name: curtain, asset: laser_banner, pos: [0.3, -0.9, 0], params: {span: 0.6, beam_bottom: 0.45, beam_top: 0.7}}
    - {name: eye_1, asset: ir_sensor, pos: [1.0, -0.9, 0], params: {span: 0.6, beam_height: 0.5}}
    - {name: fixture, asset: parts/fixture.urdf, pos: [0.4, 0.6, 0], rpy: [0, 0, 1.57]}
```

Both runners build the parts (MuJoCo geoms; Isaac USD shapes with collision as the part says) and cast the sensors'
beams every state against everything (MuJoCo `mj_ray`, Isaac PhysX `raycast_closest`), sent on `link.sensors` after
the robot's: an IR sensor `<name>.blocked` (0, 1), `<name>.distance` (m; the beam's length when clear); a laser banner
`<name>.count` and `<name>.b00` ... a beam each. Each runner simulates its own robot in the world: a beam is blocked
for the robot that crosses it (the studio shows it blocked when any runner says so). The conveyors do not carry
anything here (robotnode has no parcels; the main studio's flow does). verify and the studio's clearances count the
assets' colliding parts. `examples/two_arm_cell` has a belt with a light curtain and a photo-eye in front of the
UR5e, a roller conveyor into a wheel sorter beside the CRX.

**Assets from CAD.** A folder in `robotnode/assets/library/` with an asset.yaml and the URDF it names is an asset of the library
by its name, listed in the studio beside the generated ones; it has no `params`. model-crafter writes one from a STEP (*Export
Asset*, or `python -m model_crafter asset FILE.step --out DIR --name N --to .../assets/library`): coloured meshes to see, boxes and
cylinders to collide. A mesh that collides does so as its **convex hull** in every simulator, so a hollow shape (a bin, a frame)
must be several pieces or boxes, never one mesh. A mesh only seen is left out of the line's simulation. A shape that cannot be read
(a missing file, a format other than STL, a capsule) is an error. `kind: work_table` lets the studio stand a robot on it. A maker's CAD
often may not be passed on: see its licence before committing one.

**Machines from files: joints, surfaces, sensors** (`robotnode/assets/model.py`; `examples/file_machines`: a pusher and a wheel
sorter). The URDF has the shapes and the real joints, each `<limit>` its drive's travel, speed and force (prismatic m, m/s, N;
revolute rad, rad/s, N m). The asset.yaml beside it says what they are for:

```yaml
kind: pusher
urdf: pusher.urdf
accel: 1.0                                          # m/s2: the surfaces' motor (this is the default)
surfaces:                                           # what carries parcels: the link's collisions, m/s in the link's frame
  - {link: belt, velocity: [0.5, 0, 0]}             # parts: [top]: only the collisions of these names
actuators:                                          # every joint that is not fixed has one
  - {name: push, joint: paddle_slide, positions: {home: 0.0, pushed: 0.65}}   # m; a revolute joint's: degrees. The first: home
  - {name: steer, joints: [turn0, turn1, turn2]}    # several together, or one by its row
sensors:                                            # beams that see parcels, the asset's frame; it is <asset>_eye in the line
  - {name: eye, kind: ir_sensor, beams: [[[0.12, -0.45, 0.82], [0.12, 0.45, 0.82]]]}
```

- *Sensors* are rays that see only parcels, not collisions: nothing bumps into a beam. `mount: top` on a laser_banner (its beams
  an even row across the travel, which is the asset's x) also measures each parcel.
- *A pusher* pushes by collision: give the plate a box. In MuJoCo its joint is moved by a motor with the limit's force, and its
  state is where the joint **is**: jammed, it stops and never says `pushed`. In Steel moving parts follow their motor exactly:
  they cannot be held back, so a jam does not show there.
- *A surface* moves the parcel on it by its speed, not by friction on a turning drum. On a link that turns it carries the new
  way (a sorter's wheel: a flat disc on a joint of its own); on one that slides, the parcel goes along. With
  `turns: true` a parcel on it is turned with its link (a turntable's deck). A surface is straight (a curve is the library's
  `curved_belt_90`).
- The moving parts meet parcels and a cell's robots, not the fixed parts round them.
- *Commands* go by the actuator's name: `io.command("pusher", push=True)` (the second position; False the first),
  `push="pushed"`, `push=0.3`, `io.command("sorter", steer=-45, row=2)`; `run` and `speed` are the surfaces'. So the blocks of
  flow/controls.py work (DivertOnSensor on an actuator named push, SteerOnSensor on one named steer). To a PLC it is a `Machine`:
  a bit for an actuator of two positions, a REAL for any other; back, `push_at_home`, `push_at_pushed`, `push_value`.
- A joint without an actuator, a limit without speed or force, an unknown name: an error that says which. The motor carries
  the machine's own weight, not a parcel's. A link without a mass is taken as 1 kg. In a robot's own simulation (not the line's)
  such an asset stands still at its home.

model-crafter makes them from a STEP: `python -m model_crafter asset FILE.step ... --joints` writes the URDF with the links and joints of
its robot definition, and keeps the surfaces, actuators and sensors you write into the asset.yaml when it exports again.
`examples/crafted_line` is a line made so: belts, a push and a wheel diverter, a turntable, an elevator, photo-eyes, a laser banner.

## The line: conveyors moving parcels (`robotnode line`)

```bash
python -m robotnode line examples/two_arm_cell [--speed 1] [--duration 60] [--bench]
```

The project's conveyors carry parcels in MuJoCo, as the main studio's material flow does (robotnode/flow: its
flow.py, controls.py and C kernel, copied): sources (`parcel_source`) put parcels on, belts, rollers, curves,
diverters, wheel sorters and elevators carry and steer them, chutes count and take them, IR sensors and laser banners
see them, and the line's PLC programs (`line: controllers:`, `step(io)` every scan; blocks in flow/controls.py) run it.
The robots are not in it (each robot's runner simulates its own robot in the same world).

```yaml
line:
  name: line                 # the topics: line_bodies, line_sensors, line_state, line_request
  timestep: 0.002            # s
  scan: 0.004                # s between scans (sources, sensors, programs)
  traction: kinematic        # kinematic | friction
  speed: 1.0                 # 1: real time; 0: as fast as it goes
  controllers: [cell_plc.py] # relative to the project file
```

On the link: `{name}_bodies` (Signals: each parcel's and moving part's pose, a parcel's `.on`, about 30 Hz),
`{name}_sensors` (Signals, named as the robots' runners name the world's sensors: what parcels block), `{name}_state`
(NodeState: the units' state, the programs' logs, the parcels' and moving parts' shapes), `{name}_request`
(TaskRequest: kind `command` with flow.py's Flow.command fields, e.g. `{"element": "infeed", "speed": 0.3}`,
`{"element": "sorter", "steer": -30}`, `{"clear": true}`; kind `reset`; kind `speed`: `{"speed": 2}`, the real-time
scale, 0 as fast as it goes). The bodies' channels are `<k>.x` ... with the bodies' names in the layout's meta: short
names keep the layout under fastmq's 64 KB to about 900 parcels (the state, with every parcel's shape, to about 500). worldstudio draws the parcels and has a
Line tab. `examples/two_arm_cell`: parcels on the UR5e's belt past the light curtain and the photo-eye down a
slide into a bin; on the CRX's side a roller conveyor into a wheel sorter that `cell_plc.py` steers every second
parcel off to the right. Two minutes of it (headless): 40 of 42 parcels in the bin, 2 on the belt; 15 to the side bin
and 15 to the end. About 5 times real time on w1 (`--speed 0`).

### The pace: real-time scale, steps, budget (`robotnode/perf.py`)

The line, the cell and every robot's runner measure their loop over each second of wall time: the real-time scale asked
(`speed`) and reached (`actual`: simulated seconds a wall second), steps a second, a step's work (wall time, not the
sleeping) and its parts, and the **real-time budget** used: a step's work against the time a step may take at the
speed asked (`step_ms / (dt / speed)`; under 100% it keeps up). The line's (or the cell's) goes out in its state, a
runner's in its task table; worldstudio shows them in the simbar (with a speed selector for the line or the cell) and
its own 3D view's frames beside them. `--bench` (line, cell) prints them:

```
[bench] t 149.6 s: x4.35 (asked max), 1087 steps/s, 0.918 ms a step of 4, budget 23%, could run x4.36
        [traction 0.051 physics 0.607 scan 0.097 publish 0.163] parcels 181 contacts 882
```

**Belts as joints.** Each conveyor's drive is a placeholder joint in the line's MuJoCo model (`flow/line.py`
Drives): a hinge on a small drum under the conveyor's start (no contacts, not drawn), turned every step at its belt's
speed, so its angle is the belt's travel (the line's state: `drives`: q, dq, travel, speed). Nothing drives a belt
through it yet; it is where a belt becomes a robot's joint later (its JointState, its commands). Its cost, measured on
the long line with 183 parcels: 8 drives (one a belt) +1% a step (0.838 to 0.846 ms), 200 drives +9% (0.915 ms):
MuJoCo's contacts are the cost, not the joints.

**`examples/long_line`** (the main studio's `long_line`: a 113 m loop of belts and curves at 2 m/s, one source
of up to 300 parcels): the loop holds about 182 parcels in single file (a parcel every 0.6 m: the source waits for a
clear area), so the 300 never all come out. On w1, 150 s each:

| run | parcels | a step (4 ms) | budget | reached |
|---|---|---|---|---|
| `--speed 0` (as fast as it goes) | 182 | 0.92 ms | 23% | x4.4 real time |
| `--speed 1` | 182 | 1.6 to 1.9 ms | 39 to 49% | x1.00 |
| two sources (scratch variant), `--speed 0` | 220 | 1.10 ms | 28% | x3.6 |
| two copies of the loop (scratch variant), `--speed 1` | 365 | 1.9 to 2.0 ms | 47 to 56% | x1.00 |

MuJoCo's contacts are two thirds of a step (about 4.8 a parcel). In worldstudio with the line full: the view at
30 fps, 7 to 9 ms a frame (the parcels one batched mesh; the robot's world clearance nearest-bound first: its 485 parts
were 280 ms a frame before).

Parts: `traction` (the conveyors carrying: flow.py before each step), `physics` (MuJoCo's step), `scan` (sources,
sensors, programs), `publish` (the topics); in a cell also `robots` (their runners). A loop that sleeps to keep pace
runs each step slower than one that does not (the CPU clocks down, caches go cold): measure at the speed you will use.

## A PLC over TCP: the fieldbus (`robotnode/fieldbus`)

The line's equipment as raw I/O images to and from a PLC, as on a real fieldbus (copied from the main studio's
studio/fieldbus): robotnode line (or cell) runs the inner controller (fieldbus/inner.py) every scan: the line's
feedback packed as an input image to the gateway on fastmq, the PLC's output image back, applied as commands. The
gateway (fieldbus/gateway.py) serves a TCP port per channel of a config, each with its own two images (the fields its
PLC uses, under its own names); a PLC connects, checks the layouts (their fingerprints), and exchanges images every
cycle. A PLC that goes away (or stops writing for the watchdog's 0.5 s) gets its outputs put to the safe state:
conveyors and sources stopped, pushers home.

```yaml
line:
  fieldbus:
    config: cell_fieldbus.yaml    # the channels (fieldbus/tcp.py: the format)
    plc: {plc: cell_plc_tcp.py}   # a channel's program for robotnode's PLC stand-in (plc_mock); leave a channel out
                                  # of it to connect a PLC of your own to its port
```

```bash
python -m robotnode.fieldbus.gateway examples/two_arm_cell                     # the TCP ports
python -m robotnode.fieldbus.gateway examples/two_arm_cell --write-config all.yaml   # every signal, to cut down
python -m robotnode.fieldbus.plc_mock --config examples/two_arm_cell/cell_fieldbus.yaml --channel plc --program examples/two_arm_cell/cell_plc_tcp.py
python -m robotnode.fieldbus.plc_mock --config examples/two_arm_cell/cell_fieldbus.yaml --channel plc --print-layout   # offsets
python -m robotnode.fieldbus.st_export examples/two_arm_cell/cell_fieldbus.yaml --channel plc -o plc_io.st --vectors plc_io_test.st
python -m robotnode.fieldbus.report examples/two_arm_cell [--check]           # the I/O map (HTML), the findings
python -m robotnode.fieldbus.demo_client examples/two_arm_cell --channel demo  # the belt demo: a TCP client (below)
python -m robotnode.fieldbus.gateway examples/two_arm_cell --stats --perf-log logs/gateway_perf.csv   # its performance
```

**Its performance** (`--stats`, `--perf-log CSV`; the studio passes both): every second, per channel, the clients, the
input images sent and the output images taken a second, the round trip (an input image sent → the output image whose
clock/ack_ns is that image's t_ns: the client's cycle and the network both ways; p50, p95, max), the age of the newest
output image, frames a slow client missed (dropped: a newer one replaced them), refused images (no layout check,
another writer), rejected ones (the wrong size), watchdog trips (the writer silent) and safe states on a disconnect
(left); the simulation's images a second. `--stats` prints it as `[stats] {json}` (the studio's TCP indicator and
Fieldbus tab), `--perf-log` appends a CSV row a channel a second, and every 10 s a line for people goes to the log.
Each channel's clock outputs are its own (its round trip): the first channel's go on to the simulation.

**The belt demo** (fieldbus/demo_client.py): a TCP client of a channel, as a PLC would be: the layout check, HOLD, then
an output image 50 times a second with the clock copied back; the channel's conveyors through run, faster (twice),
stop, reverse, stop (`--speed`, `--phase` s each, `--cycles`, `--hz`), its sources on while they run forward. Every
second a line (each conveyor's feedback, the set point → feedback time, cycles and images a second) and `[stats]`.
Stopped (SIGTERM, Ctrl-C) it stops the conveyors and sources, then disconnects. The two-arm cell's channel `demo`
(port 5102) is for it: the CRX's feed conveyor, its source and eye; the project's task `belt demo` runs it (by hand).

The wire (fieldbus/tcp.py, standard library only, for a client of your own): frames `12 34 56 78 | node | type |
length | payload | 12 34 56 78`; IO (1) an image, LAYOUT_CHECK (7), TEXT (9), LAYOUT_JSON (12), HOLD (13: the
outputs that keep the line as it is, a client's first image). An image: every BIT packed first, eight to a byte, then
the values by type (BYTE, WORD, INT, DWORD, DINT, REAL, LWORD, LREAL), unaligned, in the channel's byte order; the
clock last (t_ns, scan; the PLC copies t_ns back as ack_ns: the round trip is logged).

**The editor's model** (fieldbus/editor.py, worldstudio's Fieldbus tab): the line's devices and signals to pick from
(`catalog`), a config as an editable model and back (`model_of_doc`, `text_of_model`), `save`: the config beside the
project and its `line: fieldbus:` block rewritten to match (the rest of the file as it was).

**Siemens TIA Portal** (fieldbus/tia_export.py): the same channel as external sources for an S7-1500: data types (.udt), the
reads and writes of the images and a client function block (.scl: connection, layout check, HOLD, images), and a test block
with the gateway's own bytes. docs/fieldbus.md has the steps and what was checked.

**Structured text** (fieldbus/st_export.py): a channel as SIMATIC AX ST (IEC 61131-3): a STRUCT per device type and
direction (each field's byte and bit as a comment), the Inputs and Outputs images, DeserializeFromBytes and
SerializeToBytes (System.BitAccess, System.Serialization, the channel's byte order), the contract (port, node, sizes,
fingerprints, frame types); and AxUnit tests: the gateway's own bytes read as sample values, sample outputs
serialized to exactly its bytes. Generated from the same config as the gateway's, so the two cannot drift apart.

The long line's PLC (examples/long_line: line_fieldbus.yaml, channel loop on 5201, line_plc_tcp.py): every belt run
at 2 m/s, the source fed only once every belt has moved for 2 s and stopped the moment one does not (an interlock), the
loop kept at about 150 parcels (the source on below 140, off at 150; the loop holds about 180 before the source waits
for room), a status line every 10 s. Checked in the studio: 250 images a second each way, the round trip about 1 ms,
the fill cycling between 140 and 150, east stopped from the Line tab cutting the source until it runs again.

The example: the infeed of the two-arm cell run by a PLC outside the simulator (cell_plc_tcp.py over TCP on 5101): it
holds each parcel a second at eye_1 (a scan station). Checked: about 250 images a second each way, the layouts
checked, the round trip 4 ms (one scan), the watchdog stopping the belt when the PLC disconnects.

## One simulator for the cell (`robotnode cell`)

```bash
python -m robotnode cell examples/two_arm_cell [--robots ur5e,crx10ia | none] [--no-line] [--plan]
```

The project's robots and its line in one MuJoCo model, stepped together: a robot touches the other robots, the
conveyors and the parcels (a parcel stops against an arm in its way), the world's beams see robots and parcels alike.
Each robot in the cell serves its own topics as its own runner would (state, commands, sensors, the runner's tasks:
disturb, on its own bodies only), and the line serves robotnode line's, so the controllers, the tasks and the studio do
not change. The robots are under their names in the model (`ur5e/...`), each with its actuator, its sensors and its
self-contact rule; the line's equipment and parcels as robotnode line builds them.

What the cell leaves out runs standalone: a robot in its own runner (MuJoCo, or Isaac), the line in robotnode line.

```yaml
cell:
  simulator: mujoco              # (Isaac: not yet, below)
  robots: [ur5e, crx10ia]        # in the cell (default: every robot but those on real motors, runner.kind hardware)
  line: true                     # the conveyors and parcels in it (default: when the project has a line)
  standalone: {crx10ia: isaac}   # a robot left out: mujoco, isaac or hardware (default: its config's runner.kind)
  timestep: 0.002
```

`--plan` prints what to start (`cell`, `runner <mujoco|isaac|hardware> <config>`, `line`); `worldstudio/run.sh project` starts
that, with a controller for every robot. Checked: both robots and the line in one model (157 bodies) run 2.5 times real
time; the robots hold their poses while parcels go to the bins; the CRX's tool lowered over its roller conveyor holds a
parcel back, and its arm rests on the conveyor's frame (the controller says done: it judges its own trajectory); the
UR5e's forearm stops against the world's post. The UR5e and the line in the cell with the CRX standalone in Isaac:
both robots' states at 250 per second, the parcels flowing.

Not yet: a cell in Isaac (several articulations in one Isaac stage), and the line in Isaac: the material flow
(flow.py) works on MuJoCo's model (mocap bodies for what moves, MuJoCo's contact arrays and rays, the C kernel), so a
line in Isaac needs it ported to PhysX (its conveyors as kinematic surfaces with a surface velocity, the parcels'
traction, the sensors as scene queries). Grasping a parcel (a suction tool) is not here either.

## Recording channels

A record task's `channels` say what each control step keeps: `position`, `velocity`, `torque` (measured), `command`
(the command sent) on `link.record` (`RecordSample`; NaN where not kept), and `target` (the teleop pose target in the
base frame, `target.x` ... `target.qz`, and the joints the controller goes to, `goal.<joint>`) and `sensors` on
`link.record` + `_signals` (`RecordSignals`, the same t). A replay keeps position, velocity, torque, command and
target. With `controller.record_dir` the npz has them too (`signals`, `signal_names`), and `meta` (JSON: the channels,
a replay's design and name).

## Replay designs: `replays:`

A replay task's trajectory, described by a few numbers (robotnode/replay.py), kept by name in the config:

```yaml
replays:
  wave_wrists:
    duration: 6.0
    rate: 100.0
    taper: 0.5
    initial: [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    joints:
      wrist_1_joint: {kind: sine, amp: 0.3, freq: 0.5}
      wrist_3_joint: {kind: chirp, amp: 0.4, f0: 0.2, f1: 1.5}
```

`python -m robotnode task examples/robots/ur5e_teleop.yaml --replay wave_wrists` runs it (the same waypoints every time);
worldstudio's Replay editor loads, edits and saves them. A design can name a CSV file beside the config instead
(`csv: wave.csv`, `degrees: true`). The design and its name go with the request and are kept with the recording.

## Projects: several robots in one world (or none: parcels and belts)

A project is a folder with a `project.yaml` (`project.py`; its other files beside it: a fieldbus config, PLC
programs); a folder of projects is a workspace (worldstudio opens one and switches between its projects). The project
file names the robots (each a robotnode config, anywhere: the examples share theirs, `../robots/ur5e_teleop.yaml`), where each
stands, the world they share, the line (parcels and belts) and the cell. A project may have no robots: its line alone
(`examples/long_line`), or nothing yet (a new one). The commands take the folder or the file.

```yaml
project: {name: two-arm cell}
robots:                     # configs, relative to this file
  - ../robots/ur5e_teleop.yaml
  - {config: ../robots/crx10ia_teleop.yaml, base_pos: [0, 1.4, -0.75]}   # its place (else its config's robot.base_pos)
world: {ground: true, objects: [...]}                              # replaces each config's own world:
```

`examples/` is a workspace ([its README](examples/README.md)): `two_arm_cell/` (two robots, a line, a cell, a
fieldbus) and `long_line/` (no robots: a 113 m loop of belts and hundreds of parcels); the robots' configs, their
drives and plugins in `robots/` (shared; not a project), the recordings in `recordings/`.

`--project PROJECT` puts a robot's runner and controller in it: `python -m robotnode runner examples/robots/ur5e_teleop.yaml
--project examples/two_arm_cell`. Each runner simulates its own robot in the shared world (the other robots are
not in its simulation). worldstudio opens the project (`python -m worldstudio examples/two_arm_cell`), and
`worldstudio/run.sh project` starts it all.

## The world: `world:`

```yaml
world:
  ground: true
  objects:
    - {name: table, shape: box, size: [0.40, 0.80, 0.04], pos: [0.45, 0.0, 0.18], color: [0.55, 0.42, 0.30]}
    - {name: post, shape: cylinder, size: [0.03, 0.50], pos: [0.0, -0.55, 0.25]}   # radius, height
```

`shape`: `box` (size x y z), `cylinder` (radius, height) or `sphere` (radius); `rpy` in rad; `collision: false` for
a shape that is only shown. Positions are in the world frame (the robot at `robot.base_pos`). MuJoCo adds them to the
worldbody (`world_contacts()` reports the robot touching them), Isaac as UsdGeom shapes with collision.
`worldstudio` shows them and checks the robot's distance to them.

## The actuator: `runner.actuator`

A file (`examples/robots/ur5e_actuator.yaml`) or the same keys inline: `ActuatorSpec` (`actuator.py`), Isaac Lab's models, so one
file serves every simulator runner (MuJoCo now, Isaac later) and PACE's identified models load as they are
(`from_file`).

| key | |
|---|---|
| `kind` | `implicit` (default): the simulator's joint drive, the PD inside the solver (MuJoCo: a position actuator, force range +-effort; Isaac: the PhysX drive). `pd_dc_motor`: explicit, `DCMotorPD` every step: PD on the encoder's angle, the DC motor's torque-speed line, the effort limit, a torque delay. `mit`: explicit, `MITDrive`: the same law as an MIT-mode drive takes it (below) |
| `kp`, `kd` | the gains when a command has none (and the hold before the first); a command's own gains win |
| `effort_limit`, `velocity_limit` | none: the URDF's |
| `saturation`, `delay_steps` | `pd_dc_motor`: the stall torque of the torque-speed line (none: a flat effort limit), the delay |
| `mit_ranges`, `mit_bits` | `mit`: the command's range per channel (p rad, v rad/s, kp, kd, t N m; default p 12.5, kp 500, kd 5, v and t the limits) and its bit width (16, 12, 12, 12, 12; 0: not rounded) |
| `command` | `pd` or `mit`: what the drive takes each cycle. `mit`: q*, dq*, kp, kd and a feed-forward torque (impedance and force control possible); `pd`: a position setpoint with the drive's own gains (position control, and position-based laws like admittance). Default `mit` for kind `mit`, else `pd`; the Control tab disables the modes a drive cannot take, and the controller refuses them. Say `command: mit` for a PD-law drive whose real counterpart takes gains and torque |
| `cmd_delay_steps`, `loop_steps`, `current_tau` | `mit`: the bus latency in steps; the drive recomputes its torque every `loop_steps` steps (zero-order hold); the current loop's time constant in seconds |
| `armature`, `damping` | the joint's own: reflected rotor inertia, viscous friction |
| `friction`, `friction_static` | dry friction at the joint, N m: dynamic (while it turns) and static (what first turns it; none: as the dynamic one). MuJoCo has one value a joint, so the runner sets it each step from the speed (Stribeck, 0.01 rad/s); Isaac takes both |
| `encoder_bias`, `bias_convention` | the angle published is the encoder's (PACE's conventions) |
| `from_file` | a PACE model (pace_repro / pace_safety JSON): fills the joint parameters and the gains |

Per joint: a number, a list in joint order, or `{joint name or pattern: value, "*": default}`.

An explicit PD needs the drives' armature: its damping is stable only while kd dt / I < 2. The UR5e's wrist 3 alone
has I = 0.0003 kg m^2 (kd dt / I = 39 at 2 ms): the torque chatters between +-28 N m and the tool sits 4 to 9 mm off;
with armature 0.05 it reaches within 0.004 mm. The runner warns when a joint is over 1.
With the torque delayed a step (`delay_steps: 1`, a bus or the current loop) the limit falls from 2 to about 0.3 to 0.4, and
the joints couple: the PAROL6 PD and MIT examples shook at 0.4 (the elbow). The measurements and the cures (gains from the
inertia, a smaller dt, no delay, a stand-in armature): [docs/explicit-pd-stability.md](../docs/explicit-pd-stability.md).

## Isaac Sim: `runner.kind: isaac` (or `--backend isaac`)

`runner/isaac.py` steps PhysX one tick at a time, with the same calls as the MuJoCo runner and the same config. The
robot is built as dryrun's Isaac backend builds it: the URDF converted to USD (NVIDIA's urdf-usd-converter, cached in
`~/.cache/robotnode/isaac/`), dryrun's two USD fixes, PhysX on the CPU, Isaac Lab's articulation settings
(`runner.isaac: {position_iterations: 4, velocity_iterations: 0}`), the actuator through the tensor API as Isaac Lab
writes it (implicit: drive stiffness, damping, max force; pd_dc_motor: the torque as the joint's actuation force;
armature, joint friction). Isaac Sim starts headless in the process (about 15 s). `tool0`, a massless fixed link, is
not a PhysX body: its position comes from its body's transform and its place on that body.

Checked on the UR5e (Isaac Sim 6.2): every point within 0.01 mm in one process and over fastmq in real time (the
controller in another venv); PhysX's own tool frame 0.036 mm from the last point; the line path 0.10 mm off the line;
self-contacts on.

PhysX reports a joint velocity at rest: 0.001 to 0.002 rad/s (0.015 after a move) while the angle does not change.
An explicit PD (`pd_dc_motor`) puts it through kd and holds a steady offset kd dq / kp: the tool 0.2 to 0.4 mm off
(MuJoCo: 0.004). The implicit drive is solved inside PhysX and is not affected; one velocity iteration halves it.
Isaac Lab's ANYmal runs 0 velocity iterations, so PACE's explicit DC motor in Isaac sees the same.

### Isaac's self-contacts, against Coal

`contacts()` reads PhysX's contact reports (the robot's own links, with depth and force), as dryrun's Isaac backend
does. Off: none, even at a pose where Coal finds five pairs overlapping. On, 1 500 random UR5e poses (each placed and
stepped once), against Coal's collision test on the URDF's meshes:

| | both | Isaac only | Coal only (Isaac missed) |
|---|---|---|---|
| dryrun's filtered pairs, all six | 951 | 10 | 303 |
| the runner: pairs a joint joins left to PhysX | 1 221 | 10 | 33 |
| MuJoCo, the same poses | 1 254 | 10 | 0 |

- The 303: dryrun's rule filters base_link_inertia-shoulder, a pair the pan joint already joins. With that one
  FilteredPairsAPI (base_link_inertia is welded to the fixed base) PhysX dropped every contact of the shoulder with
  the forearm and the wrists; the other redundant filters (shoulder-upper_arm, wrist_2-wrist_3) change nothing. The
  runner now filters only pairs no joint joins (none on the UR5e). Not a hull problem: 255-vertex hulls, convex
  decomposition and SDF gave the same 303, and PhysX's own overlap query found the shoulder in the forearm.
- The 33 left: 21 shallower than 2.5 mm (the step after placing pushes the arm by up to 0.11 rad); about 10 deeper,
  not explained.
- Isaac only: the same false contact as MuJoCo (upper arm and wrist 3, meshes up to 15.1 mm apart): the converter
  gives every mesh a convex hull (`runner.isaac.approximation`, `hull_vertex_limit` set it).
- dryrun's own Isaac backend still puts the filter on joined pairs.

`~/.venv-isaac` has no fastmq of its own: `sim` over fastmq takes the build in `~/dev/fastmq-multi` (`run.sh` puts it on PYTHONPATH, the same
Python 3.12); `local` does not need it.

## The real robot: `runner.kind: hardware` (or `--runner hardware`)

`runner/hardware.py` is the runner's backend on real motors, through motorlab (the motor-driver repo's Python
bindings; Damiao motors on a USB2CAN adapter today). Everything else stays as it is: the link, the tasks, the
collision check (Coal on the URDF, at the measured angles), the controllers and the studio. It runs in real time.

```yaml
runner:
  kind: hardware
  dt: 0.004                     # every motor commanded and answering each step (6 Damiao motors on one adapter: ~4 ms)
  hardware:
    driver: damiao_arm6.json    # motorlab's driver config (motor-driver/examples), or its keys inline
    motorlab: ~/dev/motor-driver/out/build/linux-release/python   # if not importable ($MOTORLAB_PATH, that folder)
    joints: {shoulder_pan_joint: J1, ...}   # each joint's motor by name (default: in order)
    sign: [1, -1, 1, 1, 1, 1]   # the motor turns with (+1) or against (-1) the joint
    offset: [0, 0, 0, 0, 0, 0]  # rad: the joint's angle when its motor reads 0
    kp: 10                      # the gains when a command has none (holding): a number, a list or {joint: number}
    kd: 0.5
    max_velocity: 2.0           # rad/s, the guard's (default: the URDF's)
    max_torque: 5.0             # N m, the guard's (default: the URDF's effort)
    range: {wrist_3_joint: [-3.14, 3.14]}   # the guard's range (default: the URDF's limits; needed for a continuous joint)
    margin: 0.05                # rad: near an end, motion out tapers to 0
    overshoot: 0.05             # rad past the range: a soft stop; twice: a hard stop
    timeouts: 25                # steps in a row a motor does not answer: a hard stop
    motor_timeout: 0.5          # s: each motor's own watchdog (Damiao register TIMEOUT); 0: off; not under 0.2
```

- **Start:** every motor is enabled and must answer as enabled. It must be inside its joint's range, and it is
  switched to impedance (MIT) mode holding where it is. On any failure every motor is disabled and nothing starts.
- **Each step:** the runner's command (its angle, speed, feed-forward torque and gains, in the joint's frame) goes to
  each motor through its motorlab SafetyGuard. Past the range, speed or torque the guard brakes (a soft stop, logged).
  A hard stop disables every motor; the runner goes on publishing the motors' state until it is restarted.
  A controller still running then goes on from where the arm is (what it was doing is over), not from the old pose.
- **The end:** every motor is disabled at the runner's end, on an error, Ctrl-C, SIGTERM (`run.sh` stopping it), SIGHUP
  (the terminal closed), SIGQUIT and the interpreter's exit.
- **SIGKILL, a crash, a frozen loop, a cable:** no process can catch SIGKILL, so the motors guard themselves: at the
  start each motor's watchdog is set (`motor_timeout`, Damiao register TIMEOUT, motor-driver's `set_timeout`), and a
  motor with no command for that long disables itself. The runner sees it (the feedback's `timed_out`) and stops hard.
  Writing it takes ~0.1 s a motor, every motor held before and after each write. A driver without it (not Damiao) is
  said at the start.
- **Pace:** when the loop falls behind `dt` it says so every 2 s, with the motors' share of a step.
- **Not here:** sensors and external forces (`disturb` tasks are refused), as for any runner without them.

```sh
python -m robotnode bringup CONFIG [--hold 3]          # connect, enable, each joint against its range
                                                        # (held 3 s where it is), disable
python -m robotnode runner CONFIG --backend hardware    # the runner on the motors, on the link as any runner
```

`tests/test_hardware.py` runs it on motor-driver's fake Damiao adapter (a pseudo-terminal with rotors behind it),
the real driver and its serial code: holding, following a command, `sign`/`offset`/`joints`, refusing a start outside
the range, a hard stop disabling every motor, the cell leaving a hardware robot standalone, the watchdog set and a
stalled loop tripping it, and `robotnode runner` in a process of its own: SIGTERM disables every motor (exit 0), SIGKILL
leaves it to the motors' watchdog (all disabled within 0.8 s).

## Collisions: `runner.collision`

| key | |
|---|---|
| `simulator` | false (default): no pair of the robot's own bodies collides in the simulator. MuJoCo collides a mesh's convex hull, so concave links touch where the real ones do not. true: MuJoCo, every pair but a link and its parent and pairs touching at the start pose; Isaac, the articulation's self-collisions, links joined by a joint left to PhysX and dryrun's other filtered pairs (links on one rigid body) |
| `check` | `coal`: Pinocchio + Coal (`model.py`'s `Guard`) on the URDF's own shapes, meshes as they are, at every published state; the pairs that can come within 5 cm (a sweep, cached). The same for any runner, the hardware too. `none` (default) |
| `margin` | m: closer is a hit (a pair already closer at the start gets half its start distance) |
| `on_hit` | `log`, or `hold`: the robot held where it is, commands ignored from then on |

On 3 000 random UR5e poses with MuJoCo's self-contacts on, 2 464 contacts: 2 447 where Coal finds the meshes overlap
too, 11 within 5 mm, and 6 false (upper arm and wrist 3, the meshes up to 16.5 mm apart).

## Notes

- A fixed base's links are welded to the world, and MuJoCo does not filter contacts between a link and a parent
  welded to the world; the runner excludes every link-parent pair (the UR5e's shoulder sits 0.5 mm into
  `base_link_inertia`).
- A fastmq subscriber that attaches can be handed one old message; the controller skips states written more than
  0.1 s ago.
- The robot's time (the state's `t`) drives the controller, so a simulator faster or slower than real time is followed.

## Tests

```bash
python -m pytest -q robotnode/tests
```

## Actuator library

`src/robotnode/actuator_library.yaml` holds real motors and QDD actuators (CubeMars AK/AKE, MyActuator RMD-X, hybrid steppers of NEMA 17 and 23 with a
choice of gearbox) with the datasheet numbers: ratio, torques, torque constant, phase resistance and inductance, rotor inertia, back-drive torque, mass.
`robotnode.actuator_library.preset(id, ratio=, gearbox=)` turns one into the joint values of an actuator file: `armature` (rotor inertia x ratio²),
`friction` (the maker's back-drive torque; for a stepper its detent and gearbox loss), `damping`, `kp`/`kd` (a start), and the torque limits. Numbers no
datasheet gives (damping, efficiency, a stepper's friction, a missing peak torque) are estimates by the rules in the module, and the preset lists them in
`estimated`; entries marked `confidence: listing` or `typical` come from a reseller's page or a typical figure for the frame and should be checked
against the part's own datasheet. In the studio, the Drives card (Control tab) has a **preset** bar: choose a motor, optionally a gearbox or a ratio and
the joints, **Load preset**; the values land as marked changes that you can edit, then **Save** writes kp, kd, armature, damping and friction into the actuator file.
