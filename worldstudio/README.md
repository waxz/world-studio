# worldstudio

A light studio for robotnode's robots (`docs/architecture.md`). It reads a runner's config (the robot's URDF, its
link, its runner, its `world:`), verifies the model without a simulator, shows the robot and its world in the browser
(viser), and follows the robot on the data link (linkmsg on fastmq).

## Run it: `run.sh`

`worldstudio/run.sh` starts each program with the right Python and paths: the page in the studio venv, the runner and
the controller in a sim venv (MuJoCo, Pinocchio, Coal), and both on fastmq with broadcast mode.

```bash
worldstudio/run.sh setup              # once: the sim venv (uv) and fastmq's build, if missing; checks both Pythons
worldstudio/run.sh verify             # the model's report in the terminal (exit 1 on an error)
worldstudio/run.sh demo               # studio + runner + controller: open http://127.0.0.1:8090
worldstudio/run.sh drive              # studio + runner, no controller: tick "Drive the robot", move the sliders
worldstudio/run.sh project            # a project: studio + a runner and a task controller per robot (the two-arm cell)
```

| command | what |
|---|---|
| `setup` | the sim venv at `$SIM_VENV` (mujoco, pin, coal, pydantic, pytest, pybind11); fastmq built in `$FASTMQ/build` when it has no build |
| `verify [CONFIG]` | the report (below) |
| `studio [CONFIG] [--verify] [--no-link]` | the page alone |
| `sim [CONFIG] [--runner isaac]` | the runner alone |
| `control [CONFIG]` | the controller alone; it exits when done |
| `demo [CONFIG]` | the page, then the runner, then the controller; the page and the runner stay up after the controller exits |
| `drive [CONFIG]` | the page and the runner |
| `project [PROJECT \| CONFIG ...]` (or `tasks`, `teleop`) | the page with a project's robots (default `robotnode/examples/two_arm_cell.yaml`), or the configs given, and a runner and a task controller per robot; a project's runners and controllers get `--project` (its world, each robot's place) |
| `local [CONFIG]` | runner and controller in one process, as fast as it goes: a check, exit 0 when every point is reached |
| `isaac [CONFIG]` | the same in Isaac Sim |
| `test` | worldstudio's tests (studio venv), then linkmsg's and robotnode's (sim venv) |

`demo` and `drive` prefix each program's output (`[studio]`, `[sim]`, `[control]`); Ctrl-C stops them all. CONFIG is a
robotnode config, `robotnode/examples/ur5e_reach.yaml` by default. The settings are environment variables:

| variable | default | |
|---|---|---|
| `STUDIO_PY` | `~/.venv-studio/bin/python` | the page's Python: viser, pinocchio, coal |
| `SIM_VENV` | `~/.venv-robotnode` | the runner's and the controller's venv (`setup` makes it) |
| `ISAAC_PY` | `~/.venv-isaac/bin/python` | Isaac Sim's Python |
| `FASTMQ` | `~/dev/fastmq-multi` | fastmq with broadcast mode (branch `multi-consumer`); `build/python` goes on `PYTHONPATH` |
| `HOST`, `PORT` | `127.0.0.1`, `8090` | the page. The main studio's default is 8090 too: set `PORT` to run both |
| `STUDIO_LINK_NS` | `studio` | the topics' prefix: `studio_ur5e_state`, ... |

Without the script, put `worldstudio/src` and fastmq's build on the path:
`PYTHONPATH=worldstudio/src:~/dev/fastmq-multi/build/python python -m worldstudio PROJECT|CONFIG... [--port 8090] [--verify] [--access-key KEY]`.

### Projects

A project file (`robotnode/project.py`) lists the robots (each a robotnode config: URDF, link topics, runner,
controller), where each stands, and the one world they share:

```yaml
project: {name: two-arm cell, description: the UR5e and the CRX-10iA side by side}
robots:                     # robotnode configs, relative to this file
  - ur5e_teleop.yaml
  - {config: crx10ia_teleop.yaml, base_pos: [0, 1.4, -0.75]}   # its place here (else its config's robot.base_pos)
world: {ground: true, objects: [...]}                           # replaces each config's own world:
```

`python -m worldstudio PROJECT` opens it; Save writes the robots' places and the world back into it. Each runner takes
the project with `--project` (`python -m robotnode sim ur5e_teleop.yaml --project two_arm_cell.yaml`), so it simulates
the same world. Configs given without a project are the robots of a project with no file, in the first config's world.

Checked on w1 (2026-12-08):
- `setup` into a fresh venv;
- `test`: 6 and 24 passed (now 16 and 42);
- `local`: 4 points at 0.00 mm;
- `demo`: 4 points at 0.00 mm, with the page following;
- `drive`: in a browser, shoulder_pan was driven to 0.6 rad and the measured pose read 0.6 back;
- Ctrl-C leaves no process behind and frees the port.

## verify

`verify(cfg)` returns a `Report` (`text()`, `markdown()`, `errors`, `warnings`), from Pinocchio and Coal on the URDF
(robotnode's `RobotModel`, `robotnode/model.py`):

| check | |
|---|---|
| files | the URDF parses, its meshes are found |
| mass | the **compiled** model's total mass (always printed), against the URDF's `<mass>` values |
| inertia | positive eigenvalues, the triangle inequality |
| joints, tip | the config's joints are the URDF's moving joints; the tip frame exists |
| limits, initial | range, effort and velocity on every joint (full-turn ranges listed: real stops or placeholders?); the initial pose within them |
| actuator | the runner's actuator config reads (`robotnode.actuator.ActuatorSpec`) |
| gravity | the torque to hold the initial pose against the effort limits; the sag on the actuator's kp alone |
| self | the robot's own shapes at the initial pose (the collision filter: links on one body or joined by a joint) |
| world | the robot against the world's objects and the ground at the initial pose |
| plan | the `reach` plan sampled: every point by IK, and the self and world distances along it |

On `ur5e_reach.yaml`: 0 errors, 0 warnings, 21.70 kg, the closest the arm comes to the world along the plan is 68 mm
(upper_arm_link to the table).

## The page

It follows the main studio's page (`studio/web.py`, `studio/web/`): the 3D view (viser, behind the page's own port
under `/viser/`) on the left and the panel on the right, with the same look (`web/app.css` is the studio's, copied).
`web.py` copies the studio's server pieces: the viser proxy, the host and origin checks, the page token on every POST,
server-sent events, and the sign-in. `app.py` holds the state and the actions; `web/app.js` is the panel.

- **Top bar**: the project (its name, robots, objects, file), *Save* (the robots' places and the world into the
  project file), *Reload*, *Sign out* (when signed in).
- **Robot bar**: a chip per robot, with its link (green: states coming) and its control task (with ■ to stop it).
  The chip clicked is the robot every tab shows: Explore's details, Kinematics, Link, Checks, Tasks and Monitor.
- **Link bar** (the chosen robot's): the state topic's rate and time, the run's status (`RunStatus`); while a preview
  is on, *Move there* and *Clear* (below).
- **3D view**: the assets drawn where the world places them; a sensor's beams green, red where a runner says blocked
  (each runner simulates its own robot: a beam is red when any robot crosses it).
- **View bar**: Top, Front, Side, Iso, around the chosen robot or the whole *Cell*; the closest self pair and the
  closest world object at the pose shown (the preview's while it is on).
- **Toolbar**: the end-effector's *path* in 3D and *Clear path*; **● Rec**, a record task on the chosen robot with
  what Monitor's Record says to keep, from any tab (■ and its progress while it runs); **📈 Plots**, the live window.
- **The live window** floats over the 3D view, whichever tab is open: per joint of the chosen robot, position,
  velocity and torque, commanded (dashed; torque: feed-forward) against measured, over the last 5, 10 or 30 s. The
  columns and the joints shown can be chosen; *Pause* freezes the plots (the samples keep coming) for a look with the
  crosshair and its tooltip; *CSV*. Drag its head to move it, its corner to size it; ▁ folds it, ✕ closes it (the
  page keeps where it was and whether it is open).

**The robot and the preview** (in place of the earlier *Follow* and *Sliders*). With tasks, a controller always holds
the command topic, so the robot in 3D is always the robot as its runner says, and the sliders could only ever show a
pose the robot is not in. Now the sliders and IK (Kinematics, the target gizmo) set a **preview**, an orange
see-through copy beside the robot; Kinematics and the clearances are the preview's while it is on. *Move there* sends
the robot to it (a home task, the robot's own limits); *Clear* ends it. With no state from the robot (no runner yet,
`--no-link`) the robot itself shows the sliders, as before. *Drive* (the Link tab) sends the preview as
`JointCommand`s, for a runner with no controller (`run.sh drive`).

| tab | |
|---|---|
| Explore | every robot's URDF tree (links, joints, each joint's value; the other robots folded at first) and the world's objects and assets, a filter and a search over all of them; the details of the one selected (a link's mass and inertia, a joint's limits and its slider, an object, an asset with its sensors' values live); with nothing selected, the chosen robot's sliders (the preview), *Move the robot there*, *Clear the preview*, *Initial pose*, *From the robot* |
| Project | the project (file, robots, world, Save, Reload); a card per robot (its config, URDF, mass, joints, base, runner, controller, topics, its config's text); the world's objects; what to show in 3D; the project file's text |
| Design | the world, shared by every robot: add a box, cylinder or sphere, edit its name, shape, size, position, rpy, colour and collision; duplicate, remove; the ground. **Assets** (robotnode/assets: conveyors, a diverter, a wheel sorter, an elevator, chutes, IR sensors, laser banners): pick one of the library and *Add*; its name, position, rpy and numbers (bold: changed from the library's), its sensors' values live, *Remove*. The selected object or asset gets a gizmo in the 3D view: drag it to move or turn it. A card per robot with its base position (the world frame): a runner takes a new place when it starts again. *Save* writes both into the project file |
| Kinematics | a card per robot with its tool's pose, live; the chosen robot's tool frame (position, rpy, the Jacobian's singular values, manipulability, condition); inverse kinematics to a typed pose, or to a gizmo dragged in 3D (*target in 3D*); the controller's points, each with *go* |
| Link | a card per robot (its state topic, rate, the controller's status, drive); the chosen robot's sensors (link.sensors: its own, and every world sensor's beams, red where blocked); its topics, the mode (broadcast or queue), rate, states read and missed; the run's status; drive |
| Checks | a card per robot with its verify result and *Verify*; *Verify all*; the chosen robot's report (below) |
| Tasks | ask a robot's nodes for tasks (control: hold, home, teleop, replay; alongside: disturb, record) and follow them: below |
| Monitor | what a recording keeps; recordings plotted, looked at closer, sliced and exported: below |

**Tasks** (robotnode/tasks.py):
In order, top to bottom:
- **Now.** The chosen robot's two nodes (controller, runner), up or down, and its control task (kind, phase,
  progress, message, Stop). With none, the controller holds the arm.
- **Tasks table.** Each task as its node says it goes: state (pending, running, done, stopped, error), phase,
  progress, how long it took, message, result (samples, the file saved). A task asked for and not taken by its node
  yet shows as pending (*asked*), and after 3 s as an error (*is it running?*). *Active* (the default: what runs) or
  *All*; *Clear ended* hides the tasks that ended. *Stop* on what runs; *Monitor* opens a task's recording.
- **Control:** one task at a time; starting one stops the one running. Its title shows what drives the arm now (a
  pulsing dot, the kind, state, phase, progress; or *holding*) and quick *Hold*, *Home* (the config's home) and
  *■ Stop*. The start button says what it does (*Hold*, *Go home*, *Start teleop*, *Start replay*), and the line under
  it what the task does and what it would stop.

  | task | what you set |
  |---|---|
  | Hold | nothing: the arm comes to rest as quickly as its limits allow, and is held |
  | Home | the joints (typed, from the robot, or the config's `controller.home`, else `robot.initial`), *Show* draws them; done when there |
  | Teleop | the end-effector (any frame that moves) and the planner (*Joint space*, *Cartesian line*, or the config's own) |
  | Replay | the trajectory, described below |

  - **Teleop commands**, with Teleop chosen: the target typed (Enter sends), taken from the tool, jogged (x y z,
    roll pitch yaw) or dragged as a frame in 3D (the tool's path: the toolbar); the distance and angle to the target; per joint
    −/+ jogs (a joint target). A line says whether a teleop task runs. A command when none runs starts one when the
    arm holds (or runs nothing), then is sent; while a home or replay task runs it is refused (stop that first).
  - **Replay.** The initial state; a generator per joint (hold, sine, chirp, smoothed square, triangle, keyframes
    `t:angle, …`) or a CSV's waypoints (`t`, then the joints' names); the taper, so it starts and ends at rest; the
    steady rule; feed-forward. The preview shows the plots and the checks (out of range blocks the start; over the
    speed or acceleration limit, or a jump from the initial state, warns), and the see-through robot, scrubbed or
    played. Started, it goes to the initial state, waits until steady, replays, and holds at the end; every step is
    recorded, with the design that made it (and its name) kept beside the recording. **Designs in the config:** a
    design is saved by name into the robot's config (`replays:`, *Save to config*), loaded back (*Load*) or removed;
    `python -m robotnode task CONFIG --replay NAME` runs it the same way from a terminal (robotnode/replay.py).
- **Alongside:** tasks that run beside the control task.
  - *Disturb* (the runner): a force and torque on a link (world frame, at its centre of mass), for a duration or
    until stopped, ramped on and off (MuJoCo and Isaac runners). While it acts, a red arrow at the link shows it in the 3D view.
  - *Record* (the controller): every control step, for a duration or until stopped (what it keeps: Monitor).

**Monitor:**
- **Record.** What a record task keeps, every control step: the joints' **position**, **velocity**, **torque**
  (measured), the **joint command** (angle, speed, feed-forward torque), the **teleop target** (the pose target, and
  the joints the controller is going to), the **sensors** (the robot config's `sensors:`, simulated by the MuJoCo
  runner: robotnode's README). For a duration (until stopped, 5, 10, 30 s); *● Record* (or the toolbar's ● Rec).
- **Recordings.** Every record and replay task's samples, as the controller streams them (`link.record`, and the
  target and sensors on `link.record` + `_signals`). Each recording says what it kept, and has:
  - plots per joint (measured against commanded), and below them the target, the goal and each sensor (a group each);
  - **a closer look** (⤢ at a joint or a group): large plots, dragged over to zoom in, double-click for all of it, a
    tooltip with every value at the time under the pointer;
  - **a slice:** drag over any plot, type from and to, *Replay part* (the replay phase alone), or *All*. *Save slice*
    keeps it as a recording of its own; *Delete*; a name you can edit;
  - **export of the slice** as CSV, JSON or NPZ (`GET /api/export?robot=&id=&format=&all=1`). Columns: `x` (s from
    the recording's start), `t` (the robot's time), `tr` (the replay's time), `phase`, then q, dq, tau, q_cmd,
    dq_cmd, tau_ff per joint (NaN where not kept), then the target, goal and sensor values it kept.

**Signing in** is the studio's: from this machine and its user there is none. From another machine (`--host 0.0.0.0`),
through a proxy, or by a domain name (`--allowed-host NAME`), the page asks for the access key (`--access-key`, or
one made and printed at the start) and gives a session cookie for 30 days. By a domain name the cookie is `Secure`
(an HTTPS proxy is expected in front). viser's internal port refuses a websocket that does not come through the page.

**Save** rewrites only the project file's top-level `robots:` and `world:` blocks (with no project file: the first
config's `world:` block) and keeps the rest of the file as it is, comments included. Comments inside those blocks are
not kept.

Following `state` beside the controller needs fastmq's **broadcast** mode (fastmq's `multi-consumer` branch), where
every reader gets every frame. On a queue topic a second reader would take frames from the controller. The studio
then reads the first `link.state_copies` topic if the config has one, and otherwise says why it is not following.

## Known

- Once the drive stops, the runner holds with the actuator's kp alone and the arm sags. After a drive, shoulder_lift
  and elbow sat 32 and 60 mrad from the sliders, which is more than verify's 20 mrad sag estimate for the initial
  pose. Still to check.
- When following, the clearances are at the measured pose. When driving, they are at the sliders' pose.
- The runner reports no world contacts in its log: the arm simply stops at an object. Driven toward a box added in
  Design, the UR5e stopped at shoulder_pan 0.274 rad, where Coal puts the wrist 0.1 mm into the box.

## Environments (w1)

The page runs in `~/.venv-studio` (viser, pinocchio, coal). The runner and the controller run in the sim venv
(`run.sh setup`: mujoco, pin, coal, pydantic, trimesh, pycollada). Neither needs dryrun: robotnode has its own copy
of what it used (`robotnode/urdf/`, `actuator.py`, `model.py`), with caches in `~/.cache/robotnode/`. For the new
fastmq: `PYTHONPATH=~/dev/fastmq-multi/build/python`. Inside this repository `linkmsg/` and `robotnode/` are put on
the path when they are not installed.

```bash
worldstudio/run.sh test
```
