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
worldstudio/run.sh tasks              # studio + a runner and a task controller for the UR5e and the CRX-10iA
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
| `tasks [CONFIG ...]` (or `teleop`) | the page with every config's robot, and a runner and a task controller each (default: `ur5e_teleop.yaml`, `crx10ia_teleop.yaml`) |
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
`PYTHONPATH=worldstudio/src:~/dev/fastmq-multi/build/python python -m worldstudio CONFIG [--port 8090] [--verify] [--access-key KEY]`.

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

- **Top bar**: the config file, the robot and its compiled mass, *Save* (the world into the file), *Reload*,
  *Sign out* (when signed in).
- **Link bar**: the state topic's rate and time, the run's status (`RunStatus`), *Follow* (the runner's measured
  state) or *Sliders*, and **drive**: the sliders sent as `JointCommand`s, moving from the measured pose at
  `controller.max_speed`. fastmq allows one writer a topic, so drive is refused while a controller runs.
- **View bar**: Top, Front, Side, Iso; the closest self pair and the closest world object at the pose shown.

| tab | |
|---|---|
| Explore | the URDF's tree (links, joints) and the world's objects, a filter and a search; the details of the one selected (a link's mass and inertia, a joint's limits and its slider, an object); with nothing selected, every joint's slider, *Initial pose*, *From the robot* |
| Project | the config: robot, runner (actuator, collision check), controller; what to show in 3D; the file's text |
| Design | the world: add a box, cylinder or sphere, edit its name, shape, size, position, rpy, colour and collision; duplicate, remove; the ground. The selected object gets a gizmo in the 3D view: drag it to move or turn it. *Save* writes the `world:` block into the config |
| Kinematics | the tool frame at the pose shown (position, rpy, the Jacobian's singular values, manipulability, condition); inverse kinematics to a typed pose, or to a gizmo dragged in 3D (*target in 3D*); the controller's points, each with *go* |
| Link | the topics, the mode (broadcast or queue), rate, states read and missed; the run's status; drive |
| Checks | verify (below) |
| Tasks | ask a robot's nodes for tasks (control: hold, home, teleop, replay; alongside: disturb, record) and follow them: below |
| Monitor | the joints live; recordings sliced and exported: below |

**Tasks** (robotnode/tasks.py):
- **Robot.** Choose a robot: the studio takes several configs; the first is the one the other tabs show. Both of its
  nodes (controller, runner) are shown up or down, with the control task running (kind, phase, progress, message,
  Stop). With none, the controller holds the arm.
- **Control:** one task at a time; starting one stops the one running.

  | task | what you set |
  |---|---|
  | Hold | nothing: the arm comes to rest as quickly as its limits allow, and is held |
  | Home | the joints (typed, from the robot, or the config's `controller.home`, else `robot.initial`), *Show* draws them; done when there |
  | Teleop | the end-effector (any frame that moves) and the planner (*Joint space*, *Cartesian line*, or the config's own) |
  | Replay | the trajectory, described below |

  - **Teleop controls.** While a teleop task runs, they appear: the target typed, taken from the tool, jogged (x y z,
    roll pitch yaw) or dragged as a frame in 3D; the tool's path; the distance and angle to the target; and per joint
    −/+ jogs (a joint target). Without a teleop task the studio refuses targets.
  - **Replay.** The initial state; a generator per joint (hold, sine, chirp, smoothed square, triangle, keyframes
    `t:angle, …`) or a CSV's waypoints (`t`, then the joints' names); the taper, so it starts and ends at rest; the
    steady rule; feed-forward. The preview shows the plots and the checks (out of range blocks the start; over the
    speed or acceleration limit, or a jump from the initial state, warns), and the see-through robot, scrubbed or
    played. Started, it goes to the initial state, waits until steady, replays, and holds at the end; every step is
    recorded.
- **Alongside:** tasks that run beside the control task.
  - *Disturb* (the runner): a force and torque on a link (world frame, at its centre of mass), for a duration or
    until stopped, ramped on and off (MuJoCo and Isaac runners). While it acts, a red arrow at the link shows it in the 3D view.
  - *Record* (the controller): every control step, for a duration or until stopped.
- **Tasks table.** Each task as its node says it goes: state (pending, running, done, stopped, error), phase,
  progress, message, result (samples, the file saved). *Stop* on what runs; *Monitor* opens a task's recording.

**Monitor:**
- **Live.** Per joint, position, velocity and torque, commanded (dashed; torque: feed-forward) against measured,
  over the last 5, 10 or 30 s. A crosshair with a tooltip; *CSV*. *● Record* starts a record task and
  *■ Stop recording* ends it.
- **Recordings.** Every record and replay task's samples, as the controller streams them (`link.record`, every
  control step). Each recording has:
  - plots per joint (measured against commanded);
  - **a slice:** drag over any plot, type from and to, *Replay part* (the replay phase alone), or *All*. *Save slice*
    keeps it as a recording of its own; *Delete*; a name you can edit;
  - **export of the slice** as CSV, JSON or NPZ (`GET /api/export?robot=&id=&format=&all=1`). Columns: `x` (s from
    the recording's start), `t` (the robot's time), `tr` (the replay's time), `phase`, then q, dq, tau, q_cmd,
    dq_cmd, tau_ff per joint.

**Signing in** is the studio's: from this machine and its user there is none. From another machine (`--host 0.0.0.0`),
through a proxy, or by a domain name (`--allowed-host NAME`), the page asks for the access key (`--access-key`, or
one made and printed at the start) and gives a session cookie for 30 days. By a domain name the cookie is `Secure`
(an HTTPS proxy is expected in front). viser's internal port refuses a websocket that does not come through the page.

**Save** rewrites only the config's top-level `world:` block and keeps the rest of the file as it is, comments
included. Comments inside the `world:` block are not kept.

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
