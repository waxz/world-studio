# robot_studio: a light studio, nodes and bridges on fastmq

Status: design and plan, agreed 2026-12-08. Step 1 (linkmsg/) done; the rest is not built yet; it replaces the ad hoc links (robot_link's JSON
topics, the IO bridge, the dryrun link) step by step. Scope for now: **ANYmal D and the UR5e**. The conveyor-line
projects (pallet_line, merge_demo, ...) keep running as they do today, in the MuJoCo worker, untouched.

## Decisions

| # | question | decision |
|---|---|---|
| 1 | what runs each cycle in the studio | a **bridge**: it only moves data between the studio's elements and fastmq topics (the inner controller, renamed; no logic of a line) |
| 2 | the studio's kinematics | the existing builtin worker for now (yourdfpy + FCL). Reminder: evaluate Pinocchio + Coal, which dryrun's analysis uses, and switch if better |
| 3 | messages | **binary**, defined once in Python files every program imports |
| 4 | transport | fastmq shared memory, one machine |
| 5 | assets | **URDF + glTF + a manifest**, with optional MJCF or USD patches. No big library: ANYmal and the UR5e |
| 6 | first target | ANYmal and the UR5e end to end; the conveyor-line simulation is skipped |

## The structure

```
        studio (viewer, editor, analysis)                              nodes (processes)
 ┌───────────────────────────────────────────┐            ┌──────────────────────────────────┐
 │ web UI: 3D view, editor, reports          │            │ dryrun (a run: simulator or      │
 │ builtin worker: URDF, FK, collisions      │            │   robot), started from the studio│
 │ bridges, every cycle:                     │  fastmq    │ a simulator node: MuJoCo, Isaac  │
 │   topic -> element (a robot's joints)     │◄──────────►│ a hardware node: a robot driver  │
 │   element -> topic (sliders, targets)     │  binary    │ a program: PLC, robot program    │
 └───────────────────────────────────────────┘  messages  └──────────────────────────────────┘
                     ▲                                                     ▲
                     └──────────── one project config (schema) ────────────┘
```

- **The studio** shows, edits and analyses. It does not step physics. Its builtin worker loads the URDF, computes
  forward kinematics and checks collisions; Play runs the bridges at the scan rate (today Play needs MuJoCo or Isaac:
  the builtin worker gains a scan loop).
- **A bridge** (today's inner controller, renamed) runs every cycle in the studio and does only fastmq work: it reads
  a topic and sets an element (a robot's joints from a joint state), or reads an element and writes a topic (the
  sliders' targets as a joint command), with the joint names mapped. It shows a link's state (connected, the run's
  status) and logs it. Logic belongs in a node.
- **A node** (today's external controller) is a process: a simulator, a hardware driver, dryrun, a program. The studio
  starts and stops the ones in its project (Start, Stop, autostart). A node does not need the studio: it reads the
  same config and writes the same topics.
- **The existing MuJoCo and Isaac workers** stay for the conveyor-line projects (their equipment simulation lives in
  the MuJoCo worker). The ANYmal and UR5e path does not use them: their simulation is a node.

## Messages: binary, one set of Python definitions

A small standalone package at the top of the repository, `linkmsg/` (numpy and fastmq only, like `dryrun/`), imported
by the studio, dryrun, the nodes and any program. Each message type is a Python definition: a fixed header and
little-endian arrays, `encode`/`decode` with `np.frombuffer` (no parsing). The names are not in every frame: a
**layout** message (JSON, sent when it changes, when a reader connects, and once a second) carries them, as the IO
bridge's codec already does (`studio/bridge_codec.py`).

| type | frame (after the header) | layout |
|---|---|---|
| `JointState` | f64 t; f64 q[n], dq[n], tau[n] (NaN where not measured) | joint names, units |
| `JointCommand` | f64 t; f64 q[n], dq[n], tau_ff[n], kp[n], kd[n] | joint names |
| `RunStatus` | u32 command index, u32 phase, u32 state (running, done, error), f64 t | command names, phases; the trip text |
| `Signals` | f64 values[m] | tag names (the IO bridge's tags) |
| `PoseTarget` | f64 values[7]: x y z, qw qx qy qz | the seven names; the end-effector frame, whether the orientation counts |
| `JointTarget` | f64 q[n] | joint names |
| `TrajectoryPoint` | f64 t; u32 index, count, task; f64 q[n], dq[n], tau_ff[n] | joint names; the task's header |
| `RecordSample` | f64 t, tr; u32 task, phase; f64 q, dq, tau, q_cmd, dq_cmd, tau_ff [n] | joint names; phases |
| `TaskRequest` | f64 t; u32 task, action | the kind, the params |
| `TaskStatus` | f64 t; u32 running | the node, its task table |
| `RecordSignals` | f64 t; u32 task; f64 values[m] | the target, the joints' goal, the sensors |

Header (24 bytes): magic `b"LMSG"`, u16 type, u16 version, u32 layout id, u32 sequence, f64 wall time. A reader that
gets a frame whose layout it does not have yet waits for the layout. A C or C++ program reads the same frames from a
header generated from the Python definitions (later, when one needs it).

Topic names: `{ns}_{name}`, the name from the config. One writer per topic.

## The config

The project file stays the root (`project.yaml`, schema_version). Its links move out of the per-tool files
(`dryrun_link.yaml`, the fieldbus file, robot_link's fixed names) into one schema:

```yaml
topics:                          # name -> message type
  anymal_state:  {type: JointState}
  anymal_status: {type: RunStatus}
  arm_state:     {type: JointState}
  arm_target:    {type: JointCommand}
bridges:                         # every cycle in the studio
  - {element: anymal, read: anymal_state, status: anymal_status}
  - {element: arm, read: arm_state, write: arm_target, joints: {prefix: ""}}
nodes:                           # processes the studio starts and stops
  - {id: anymal_dryrun, run: dryrun, spec: ../dryrun/anymal_d_pace_real.yaml, on: mujoco, live: 1.0,
     write: {state: anymal_state, status: anymal_status}, autostart: false}
  - {id: arm_sim, run: sim, model: lib://ur5e, simulator: mujoco,
     read: {command: arm_target}, write: {state: arm_state}}
```

- **Defined once**, as Pydantic models in `linkmsg/` (beside the messages): the studio, dryrun and the nodes validate
  the same file. Exported as JSON Schema: the web UI makes its forms from it (a later step), and any language can
  check a file.
- **For people**: the studio's save keeps the YAML comments (ruamel.yaml; today's save loses them). A large setup may
  split into included files.
- **The robot run's safety stays as it is**: a node on the robot needs a passing simulator run (`after`), and from the
  studio `yes: true` with `autostart: false` (Start is the operator's go).

## Assets: URDF + glTF + a manifest

An entry is a folder: the URDF (the model every simulator parses), glTF for what the web UI draws (made from the
URDF's meshes when missing), and `manifest.yaml`, which extends today's `robot.yaml`:

```yaml
name: Universal Robots UR5e
kind: robot                      # robot | equipment | sensor
model: ur5e.urdf
visual: ur5e.glb                 # optional; made from the URDF's visuals
base: fixed
tip: tool0
joints: {names: [shoulder_pan_joint, ...]}   # checked against the URDF
patches:                         # optional, per simulator
  mjcf: mujoco_patch.xml         # e.g. actuators, contact exclusions
  usd: isaac_patch.usda
license: BSD-3-Clause
source: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
```

Only ANYmal D (GrandTour and the simple description) and the UR5e for now. Equipment and sensors use the same
manifest (`kind`) when the conveyor lines come back; their behaviour (a moving surface, a beam) is described there,
and each simulator node implements it.

## Plan

Each step leaves everything working; each ends with tests and a check on ANYmal and the UR5e.

1. **Messages.** `linkmsg/`: the four types, the layout and the frame, encode and decode, versioned; tests (round trip,
   a reader that joins late, a changed layout). Check: 250 Hz JointState for 12 joints through fastmq, the cost per
   frame. Done: 320 bytes a frame (JSON 1059), encode 2.7 us and decode 1.7 us (JSON
   20.6 and 13.8), 2 500 of 2 500 frames at 250 Hz across two processes, latency median 99 us, p99 154 us.
2. **robotnode: a robot as nodes.** `robotnode/`, a new package in three parts: the **link** (on linkmsg: a robot side
   writes `JointState` and reads `JointCommand`, a controller side the reverse plus `RunStatus`; joint names mapped;
   fastmq or an in-process bus), **control** (Pinocchio kinematics, damped least-squares IK, a quintic joint planner
   and a straight tool-line planner, the `reach` controller) and the **runner** (MuJoCo now, the hardware later: it
   steps, applies the newest command as per-joint servos, publishes the state, holds when commands stop). One config
   file for the three; `python -m robotnode runner|controller|selftest CONFIG` (then sim|control|local). Check, the UR5e between two points 0.5 m apart,
   twice: in one process (MuJoCo + Pinocchio, faster than real time) and as two processes over fastmq in real time
   (the runner in the MuJoCo venv, the controller in the Pinocchio venv), every point within 0.01 mm and MuJoCo's own
   tool frame within 0.01 mm of the last one; the line path stays within 3 mm of the line. Done. Found on the way: a
   fixed base's links are welded to the world, so MuJoCo does not filter their parent-child contacts (the UR5e's
   shoulder was locked by base_link_inertia); a new fastmq subscriber can be handed one old message (a controller
   skips states older than 0.1 s). dryrun moving onto these messages (`view.py`) waits for step 5.
   Then the runner's actuator and collisions, simulator-neutral: `runner.actuator` (a file or inline) is dryrun's
   `ActuatorSpec` (Isaac Lab's implicit and DC motor models, armature, damping, friction, encoder bias, PACE model
   files), `runner.collision` turns the simulator's self-contacts off (default: MuJoCo collides meshes as convex hulls)
   and checks the URDF's own shapes with Pinocchio + Coal at every published state (log, or hold the robot). Checked
   on the UR5e: implicit and explicit (with armature) both within 0.004 mm; a command into the arm's own body held
   by the Coal check; MuJoCo's false contacts measured (6 of 2 464 on random poses).
   Then the Isaac runner (`runner/isaac.py`, Isaac Sim stepped one tick at a time, built as dryrun's Isaac backend
   builds the robot), the same config: the UR5e within 0.01 mm in one process and over fastmq, PhysX's own tool frame
   0.036 mm off. Found: PhysX reports a joint velocity at rest (0.001 to 0.015 rad/s), which an explicit PD turns into
   a steady offset (0.2 to 0.4 mm on the UR5e's tool; the implicit drive is not affected). Isaac's self-contacts
   checked against Coal on 1 500 random poses: a FilteredPairsAPI on a pair a joint already joins (dryrun's rule,
   base_link_inertia-shoulder) made PhysX drop every shoulder contact, 303 collisions missed; the runner leaves joined
   pairs to PhysX: 33 missed (21 under 2.5 mm), MuJoCo 0. dryrun's Isaac backend still sets that filter.
   Then the world and a studio for it. robotnode's config gains `world:` (a ground, and box, cylinder and sphere
   objects with a pose, a colour and a collision flag): MuJoCo puts them on the worldbody (`world_contacts()`), Isaac
   as UsdGeom shapes with CollisionAPI (not yet run). `worldstudio/`, a new package, reads the same config: `verify`
   (the compiled mass, inertia, joints, limits, actuator, gravity hold, self and world distances, the reach plan by IK,
   on Pinocchio and Coal, no simulator), and a page (port 8090): the robot and its world, the plan, the link's
   status, follow the link or pose with the sliders, drive the robot when no controller runs, live clearances. Check:
   on the UR5e with a table and a post, verify finds 0 errors (21.70 kg; 68 mm from the table along the plan); runner,
   controller and the studio as three processes on fastmq's broadcast topics: every point within 0.00 mm, and the
   page follows the arm at 250 states a second.
   robotnode then stopped needing dryrun. The URDF import (xacro, package://, MuJoCo's meshes and looks, Isaac's
   USD and its fixes), the actuator (ActuatorSpec, DCMotorPD) and the Pinocchio/Coal model (RobotModel, Guard,
   link_filter_pairs) are copied into `robotnode/urdf/`, `actuator.py` and `model.py`. With every `import dryrun`
   blocked, the tests, MuJoCo and Isaac give the same results. `worldstudio/run.sh` starts the programs
   (setup, verify, studio, sim, control, demo, drive, local, isaac, test). The page then took the studio's form
   (its server, sign-in and look copied from `studio/web.py` and `studio/web/`): tabs Explore, Project, Design (world
   objects edited, moved with a gizmo, saved into the config), Kinematics (IK, a 3D target), Link, Checks.
   Then teleoperation: linkmsg's `PoseTarget`, robotnode's `teleop` controller (IK to the newest target for any
   end-effector frame, the joints there under speed and acceleration limits, feed-forward torque), and the studio's
   Teleop tab over several configs (the UR5e and the FANUC CRX-10iA): the robot and end-effector, a target typed,
   jogged or dragged in 3D, the tool's path, and per joint the commanded and measured angle, speed and torque. Checked:
   both arms reach typed, jogged and dragged targets to 0.01 mm; an unreachable one is refused and said.
   Then a Cartesian planner for teleop (`path: line`): the end-effector on a straight line, turning in place; a
   look-ahead keeps the joints within their limits; chosen per target from the page. Checked: a 45° tilt in place
   moved the simulated tool 0.1 mm (joint space: 28.8 mm). Then jerk-limited S-curves for both planners
   (`scurve.py`, online), the distance and angle errors, and a jog per joint (linkmsg's `JointTarget`). Then
   your own code (`plugins.py`: planners for teleop, a joint controller for the MuJoCo runner) and replay tasks
   (`TrajectoryPoint`, `RecordSample`; `control/task.py`): designed in the studio's Replay tab, run (approach,
   settle, replay), recorded at every control step, exported. Then one task model (`robotnode/tasks.py`:
   `TaskRequest`, `TaskStatus`): exclusive control tasks (hold, home, teleop, replay) and tasks alongside (record on
   the controller, disturb on the runner), each node publishing its task table; the studio's Tasks tab asks for them
   and shows their tables, its Monitor tab holds the live plots and the recordings (slice, export). Next: designing the world with 3D assets (glTF, gizmos, manifests).
3. **Bridges in the studio.** The inner controller renamed to a bridge (the project's `bridges:`; the old
   `controllers:` entries still load); the builtin worker gains a scan loop so Play runs bridges without MuJoCo; a
   robot bridge sets a robot's joints from a `JointState` and writes its sliders as a `JointCommand`. Check: both
   robots moved by dryrun with the studio on `builtin`.
4. **The config.** The schema in `linkmsg/` (topics, bridges, nodes); `dryrun_link.yaml` folded into it; the studio,
   dryrun and the nodes load it; JSON Schema exported. Check: `examples/anymal_dryrun` on the new config, both robots.
5. **Nodes.**
   - a **simulator node**: dryrun's MuJoCo backend as a long-running process: reads `JointCommand`, writes
     `JointState` (the studio's sliders move the simulated UR5e; ANYmal hangs from its fixed base);
   - a **hardware node**: dryrun's drivers (TCP, Python, the emulator) publishing `JointState` live, read-only
     unless a run commands it;
   - the dryrun runner (today's `studio:dryrun`) on the new config.
   Check: the same project with the UR5e switched between the simulator node and the emulator, nothing else changed.
6. **Asset manifests.** `manifest.yaml` for ANYmal D and the UR5e (read beside today's `robot.yaml`), glTF made from
   the URDF's visuals, the `mjcf` patch read by the MuJoCo node. Check: the web UI and the MuJoCo node load the same
   entries.
7. **The web UI's config forms**, from the JSON Schema (topics, bridges, nodes).

Later: the conveyor-line simulation as a node (its equipment from manifests); a C header from the message
definitions; a network transport.

## Reminders

- **Kinematics (decision 2).** Evaluate replacing the studio's yourdfpy + FCL with Pinocchio + Coal: the same answers
  as dryrun's analysis (forward kinematics, collision pairs, distances), speed on meshes, what the editor's
  `free_range` and `set_joints` checks need. Decide before step 6 or when the two disagree on a robot.

## Open points

- **The name.** "Bridge" for the renamed inner controller (it is what the IO bridge already is); confirm.
- **Two Plays.** A project on `builtin` plays bridges only; a project on MuJoCo also steps physics. Whether one
  project can mix both (the conveyor lines on MuJoCo, a robot from a node) is decided when the lines come back.
- **Time.** A simulator node owns its clock and stamps its frames; the studio shows what arrives and does not wait
  (lockstep stays a per-bridge option for tests).
