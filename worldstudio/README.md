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
worldstudio/run.sh project            # the studio on the examples workspace, the two-arm cell open, its nodes running
worldstudio/run.sh project robotnode/examples/long_line   # the long line (no robots: parcels and belts)
```

**Which project or workspace opens.** `run.sh project [PATH] [studio options]`: PATH is a project folder (one with a
`project.yaml`; its parent is the workspace, so its neighbours open from the project name in the top bar), a
workspace folder (a folder of projects: the one opened last there, else the first, opens), or a `project.yaml` file.
Without a PATH the example `robotnode/examples/two_arm_cell` opens. A relative PATH is taken from where you run the
script; `~` and `..` work. The options after PATH go to the studio unchanged (`--no-run`: start no nodes; `--allowed-host
NAME`; `--no-link`; `--verify`). A project's own file paths (`cell_fieldbus.yaml`, PLC programs, the robots' configs)
are relative to its `project.yaml`, wherever the script runs from.

**Who may open the page, and the access key.** On `127.0.0.1` (the default) the page needs no sign-in for you on that
machine. Anything else needs the **access key**, which the script takes from the environment:

| setting | what it does |
|---|---|
| `HOST` (default `127.0.0.1`), `PORT` (default `8090`) | where the studio listens. `HOST=0.0.0.0` lets other machines in; it needs a key. From a Windows browser on a studio in WSL, `localhost:PORT` normally works through WSL's own forwarding |
| `ACCESS_KEY` | the sign-in key (`--access-key`). With none set and a non-loopback `HOST` or an allowed domain, the studio makes a random one and prints it at start. Use a long random key for anything reachable from outside (`python -c "import secrets; print(secrets.token_urlsafe(24))"`); do not commit it |
| `--allowed-host NAME` (after the path; repeat for each name) | a domain name that may be used for the page. Without it a request whose `Host` is a domain is refused (403 *unknown Host*): the check that stops a web page from reaching a local studio by rebinding its own domain to `127.0.0.1` |

Behind a **Cloudflare Tunnel** (or any reverse proxy) with a domain of your own:

```bash
cd ~/dev/world-studio
HOST=127.0.0.1 PORT=8092 ACCESS_KEY='<long random key>' ./worldstudio/run.sh project robotnode/examples/two_arm_cell \
  --allowed-host studio.example.com
```

- The tunnel's service (origin) is **plain HTTP**: `http://127.0.0.1:8092`. An `https://` origin fails, because the
  studio does not speak TLS; Cloudflare ends the HTTPS at its edge. Run `cloudflared` on the same machine as the studio
  (inside WSL for a studio in WSL: a Windows `cloudflared` reaches it through WSL's port forwarder, which can stall).
- Through the proxy every request counts as remote (the proxy's `CF-Connecting-IP`/`X-Forwarded-*` headers), so the key
  is always asked, and the session cookie is `Secure`, `HttpOnly`, `SameSite=Strict`, valid 30 days. The 3D view's
  websocket goes through the studio, so one hostname and one port are enough.
- The studio can start nodes and move robots: put the hostname behind Cloudflare Access (or another login) as well, so
  the key is not the only gate. The host check stays on: it protects the no-sign-in path from this machine, which
  the key does not.
- `run.sh` in a working copy may set `ACCESS_KEY` itself near its top; check that line before exposing a port, since
  a value written there wins over the environment.

## Workspaces and projects

How a project runs as a whole (why the `cell` node has to run, what each config file says and when it is read, the
edit-run cycle, Windows and WSL): [docs/project-workflow.md](../docs/project-workflow.md).

The studio is started on a **workspace**, a folder of projects (`workspace.py`; each project a folder with a
`project.yaml`, robotnode/project.py): `python -m worldstudio WORKSPACE` opens the project last opened there (else the
first), `python -m worldstudio WORKSPACE/PROJECT` that one (its parent the workspace), `--new NAME` a new one. In the
page the project's name in the top bar opens the **switcher**: the workspace's projects (robots, assets, a line, a
cell), a search, *+ New* (a project folder with a ground). Opening a project builds its app first (one that does not
load leaves the open one as it is), then the page reloads on it (`studio.py`). A project may have **no robots**: its
world and its line (parcels and belts); the robot tabs (Kinematics, Link, Checks, Tasks, Monitor) are hidden then.

The studio **runs the open project's nodes** (`nodes.py`, as run.sh did): the cell (`robotnode cell`) or each robot's
runner (MuJoCo, Isaac, the real motors), the line, the fieldbus gateway and its PLC stand-ins, then a controller per
robot, and the project's own tasks; opening another project stops them and starts its own, **the ones that
autostart**. The simulation bar: *nodes n/m* (click: each node, its state, ▶ or ■ for it alone, *auto*: whether it
starts with the project, its output), *▶ Run* (the ones that autostart), *■ Stop* (all), and the **TCP indicator**
when the project has a fieldbus (below). `--no-run`: the studio starts none (each can still be started from the list).

**Which start with the project**: the project file's `nodes:` (robotnode/project.py), written by the *auto* boxes too:

```yaml
nodes:
  gateway: {autostart: true}            # a node the project plans: autostarts unless autostart: false
  plc plc: {autostart: false}           #   (also delay: s, args: [...] added to its command, python: sim | isaac)
  controller ur5e: {enabled: false}     # enabled: false: not run, not listed (a PLC outside does the control: no Python
                                        #   controller, no PLC stand-in; leave `plc:` out of the fieldbus block, and an
                                        #   override of a node the project does not plan now is ignored, said in the log)
  belt demo: {run: robotnode.fieldbus.demo_client, args: [--channel, demo], autostart: false}
                                        # a task of its own: a module (-m) or a .py beside the project; by hand
                                        # unless autostart: true (a fieldbus module or a .py gets the project first)
```

A node's output line `[stats] {json}` is its performance: kept apart from its log (the newest in the state, the last
15 min for the charts: `nodes_stats`). The **TCP indicator** (the gateway's): *TCP off* (red when it should be
running), *TCP 0 clients* or *no sim* (amber), *TCP n · out/s · round trip p95* (green; amber over 20 ms or with
refused images; red for 10 s after a watchdog trip: a writer that went silent); its tooltip each channel's numbers;
click: the Fieldbus tab, whose **Gateway** card starts and stops the gateway and its clients (PLC stand-ins, the
project's tasks), shows each channel (clients, writer, images a second each way, round trip p50 / p95 / max, the
newest output's age, dropped, refused, rejected, watchdog trips, safe states on a disconnect), each client, the demo's
phase and feedback, charts of the last 3 minutes, and where the performance log is (`logs/gateway_perf.csv` beside
the project, a row a channel a second).
The nodes' Python: `WORLDSTUDIO_SIM_PY` (run.sh sets it to the sim venv's), Isaac's `ISAAC_PY`. Robot configs given
directly (`python -m worldstudio CONFIG ...`) still open as before: no workspace, no switching, no nodes.

The example workspace, `robotnode/examples` ([its README](../robotnode/examples/README.md)): a project folder each
(`two_arm_cell/`, `long_line/`), the robots' configs they share in `robots/`. `run.sh new NAME` makes a project in it
(or *+ New* in the switcher).

| command | what |
|---|---|
| `setup` | the sim venv at `$SIM_VENV` (mujoco, pin, coal, pydantic, pytest, pybind11); fastmq built in `$FASTMQ/build` when it has no build |
| `verify [CONFIG]` | the report (below) |
| `studio [CONFIG] [--verify] [--no-link]` | the page alone |
| `sim [CONFIG] [--backend isaac]` | the runner alone |
| `control [CONFIG]` | the controller alone; it exits when done |
| `demo [CONFIG]` | the page, then the runner, then the controller; the page and the runner stay up after the controller exits |
| `drive [CONFIG]` | the page and the runner |
| `project [PROJECT \| CONFIG ...]` (or `tasks`, `teleop`) | the page with a project's robots (default `robotnode/examples/two_arm_cell`), or the configs given, and a runner and a task controller per robot; a project's runners and controllers get `--project` (its world, each robot's place) |
| `local [CONFIG]` | runner and controller in one process, as fast as it goes: a check, exit 0 when every point is reached |
| `isaac [CONFIG]` | the same in Isaac Sim |
| `test` | worldstudio's tests (studio venv), then linkmsg's and robotnode's (sim venv) |

`demo` and `drive` prefix each program's output (`[studio]`, `[sim]`, `[control]`); Ctrl-C stops them all. CONFIG is a
robotnode config, `robotnode/examples/robots/ur5e_reach.yaml` by default. The settings are environment variables:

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
the project with `--project` (`python -m robotnode runner ur5e_teleop.yaml --project two_arm_cell`), so it simulates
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
  At its right, **the simulation's pace** (robotnode/perf.py): the line's (or the cell's) loop, else the chosen robot's
  runner: the real-time scale reached (×, red when behind the one asked), steps a second, a step's work against its
  dt (hover: its parts: traction, physics, scan, publish, robots), the **real-time budget** used (green under 70%,
  amber under 100%, red over: it cannot keep up), the parcels on the line; a **speed selector** for the line or the
  cell (¼, ½, 1×, 2×, 4×, max: as fast as it goes); and the studio's own 3D view (frames a second, a frame's work).
  The parcels are one batched mesh in the 3D view (their poses sent as two arrays a frame), so hundreds stay cheap.
- **3D view**: the assets drawn where the world places them; a sensor's beams green, red where a runner says blocked
  (each runner simulates its own robot: a beam is red when any robot crosses it).
- **View bar**: Top, Front, Side, Iso, around the chosen robot or the whole *Cell*; the closest self pair and the
  closest world object at the pose shown (the preview's while it is on).
- **Undo, redo** (↶ ↷ in the top bar, Ctrl+Z, Ctrl+Shift+Z): every change to the world (objects, assets, the ground)
  and the layout, back to 100 steps. **Keys** on every tab (not while typing): Delete removes the chosen object or
  asset, Ctrl+D duplicates it, Esc stops a layout tool, Enter ends a line chain. A **click on an asset or object** in
  the 3D view chooses it (while no layout tool takes the clicks).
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
| Layout | the floor plan, drawn and edited like CAD in a **2D plan** over the 3D view (*2D plan* / *3D* at its top; below). **Drawings**: *Import DXF…* (saved beside the project, drawings/), then **crop and place** (the whole drawing; drag a rectangle to keep part of it; its units; where its anchor, the crop's lower-left corner, goes and its turn; *Pick position*: a click in the plan), its layers shown or not, its height (a drawing is read once: its lines kept in drawings/.cache). **Sketches**, each with a height, drawn in the page (line chains, rectangles turned or by 3 points, circles, arcs; trim, extend, erase with a selection; *Walls from it*), **placing** the asset library (a straight conveyor's start and end, a curve's centre, start and end, *Along a line*, a sensor or a source across a conveyor, the rest where clicked), *Measure* |
| Line | robotnode line (below): running or not, time, parcels on the line; sources on or off, *Clear parcels*, *Reset*; each conveyor's speed and run, a diverter's push, a sorter's steer, an elevator's level; sources (on, interval), chutes (count, *Empty*), sensors (blocked, how many seen); the PLC programs, their state and log |
| Fieldbus | the line on a PLC's fieldbus (robotnode/fieldbus), edited here (robotnode/fieldbus/editor.py): *+ Channel*, a channel's name, TCP port, node, watchdog and the program run by robotnode's PLC stand-in (empty: a PLC of your own connects); the line's devices with a checkbox per signal (inputs: the PLC reads, outputs: it writes; an output another channel writes is greyed), each chosen signal's type and name on the channel, a device's name on it; checked as you go (sizes, layout fingerprints, each field's offset and IEC address %IX0.0 / %QD1, the findings); *Save* writes the config beside the project and its `line: fieldbus:` (config, a program per channel) to match (restart the simulation for the gateway and the PLC to read it); *Download &lt;channel&gt;.st* (SIMATIC AX structured text, or AxUnit tests; a namespace of your own) and the *I/O map* of what is in the editor, saved or not; *Write the whole line's config*; the line's side live: the gateway connected, the PLC's outputs arriving, the round trip |
| Project | the project (file, robots, world, Save, Reload); a card per robot (its config, URDF, mass, joints, base, runner, controller, topics, its config's text); the world's objects; what to show in 3D; the project file's text |
| Design | the world, shared by every robot: add a box, cylinder or sphere, edit its name, shape, size, position, rpy, colour and collision; duplicate, remove; the ground. **Assets** (robotnode/assets: conveyors, a diverter, a wheel sorter, an elevator, chutes, IR sensors, laser banners): pick one of the library and *Add*; its name, position, rpy and numbers (bold: changed from the library's; a number that is one of a few, as a sorter's or a conveyor's open side, a banner's mount and beams, a chute's mode, a diverter's side, a conveyor's traction: a drop-down), its sensors' values live, *Duplicate*, *Remove*. The selected object or asset gets a gizmo in the 3D view: drag it to move or turn it. A card per robot with its base position (the world frame): a runner takes a new place when it starts again. *Save* writes both into the project file |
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

### The line: conveyors moving parcels

`worldstudio/run.sh project` starts `robotnode line` too when the project has a `line:` (robotnode's README). The
studio reads its topics: the parcels and moving parts (a pusher's plate, an elevator's carriage, a sorter's wheels) are
drawn where it says (the assets' own copies of what moves hidden while it runs), its sensors join the robots' runners'
(a beam is red when a parcel or a robot crosses it), and the Line tab drives it.

### One simulator, or each its own

With a `cell:` in the project (robotnode's README), `run.sh project` runs `robotnode cell` (the robots and the line
in one MuJoCo, where they touch each other) and, standalone, what the cell leaves out: a robot in MuJoCo or Isaac, the
line in robotnode line; with the line's fieldbus, the gateway and robotnode's PLC stand-in for each channel that names
a program. Without one, every robot and the line run each in its own simulator as before. The studio is
the same either way: it reads every robot's and the line's topics.

### Compared with the main studio (robot_studio)

What came over (copied code, the same behaviour): the equipment generators and their numbers, the material flow (the
parcels, the traction, chutes, sensors, PLC programs and their blocks), the DXF reader and the sketch geometry, the
snaps and typed points, placing conveyors by clicks, along a line, sensors on a conveyor, undo, Delete, duplicate.

Better here: several robots (each its own config, runner and controller) in one project and one world, and a robot bar
that every tab follows; tasks (hold, home, teleop with commands that start it, replay with designs kept in the config,
record with chosen channels, disturb) on the robots' own nodes, so the same requests drive a simulator or a robot; the
robots' sensors (MuJoCo and Isaac, checked against each other) and the world's beams seen by the robots; the live plots
over the 3D view on every tab; recordings sliced, zoomed, exported; the line in a node of its own, so a PLC beside it
sees the same topics a real line would give.

Not here yet (the main studio has them): polygon belts and closed shapes, paste at a click, pallets and depalletizing, control panels in 3D, grasping a parcel (a suction tool; robotnode cell has the robots and the parcels in one simulator, so they
already push and block each other), and a project browser. The fieldbus (framed TCP to a PLC, its channel editor, the
I/O map, SIMATIC AX structured text) is here.

## The plan editor (the Layout tab), next to AutoCAD

The Layout tab's 2D plan (`web/plan.js`) draws the floor plan top-down on a canvas and does what CAD does as the
pointer moves: the crosshair, the snap and its mark, tracking guides, the tool's rubber band with its dimensions, a box
by the pointer with the coordinates (dynamic input).

**The sketches are edited in the page.** Drawing, trimming, erasing, undo and redo of the sketches happen in the
browser (`web/cad.js`: the sketch geometry, the same as `cad/sketch.py`), so a line is there as the click lands. A
moment after an edit (0.8 s), and before anything that needs them on the server (Save, placing along a line, walls,
another project, leaving the tab), the page sends all the sketches at once (`layout_sketches`: one undo step on the
server; refused if the sketches changed elsewhere since they were read, and then read again). The sync state shows
beside *Sketches* (*not sent yet*, *syncing…*, *saved to the project*); closing the page with edits not sent asks
first. Ctrl+Z undoes the page's own sketch steps first, then the server's. Placing equipment and a drawing's position
stay the server's tools (each click sends the snapped point; the 3D view takes them too, without the live preview).
The plan reads from the server only the part that changed (drawings, sketches, equipment: `layout_plan {parts}`),
draws the drawings and the equipment once per view (a bitmap) and the sketches and the tool on top, and hides the 3D
view while it is shown.

**Sketches and heights.** A project has any number of sketches (`layout.sketches`: name, `z`, shown or not, lines,
arcs). The *Sketches* card chooses the active one (drawn into; the height that placed equipment and *Walls from it*
take), renames it, sets its height, hides it, removes it (asked first), and opens its lines and arcs as a table of
numbers to edit (hovering a row lights it in the plan). A drawing has a height too (its card's *z*). Sketches and
drawings at another height than the active sketch are drawn faded. A two-floor building: a sketch and a drawing at
z 0, another pair at z 4.

**Erase** picks: a click toggles a line or an arc (red), a window adds what it holds (left to right: inside;
right to left: crossing, dashed green); Enter, Delete or *Erase N* asks before it erases; Esc lets them go.

| AutoCAD | here |
|---|---|
| LINE, RECTANG, CIRCLE, ARC, TRIM, EXTEND, ERASE, DIST | Line **L**, Rect **R**, Circle **C**, Arc **A** (centre, start, end), Trim **T**, Extend **X**, Erase **E**, Measure **M**; Place **P** (the asset library) |
| RECTANG's Rotation option; a rectangle by 3 points | *rect turned* (degrees; or type `a30` before the first corner), *Rect 3 pts* (a corner, its first side's end, its width: a point or a typed number) |
| ERASE's selection: pick, window, crossing | the same, then a confirmation |
| layers of the drawing (by height: levels) | sketches, each with a height, shown or not, the active one drawn into |
| Enter / Space ends a command, repeats the last | the same |
| Esc cancels | Esc: the piece in progress, a second Esc the tool |
| LINE's Undo and Close options | **U** takes the last segment back, **C** closes the chain to its first point |
| the command line: absolute, @relative, polar `length<angle` | the same (`x,y`, `@dx,dy`, `length<angle`); a bare number: a length towards the pointer (direct distance entry), or a radius |
| dynamic input by the cursor | a box by the pointer: x, y, the snap, the length and angle (a radius, a sweep) |
| OSNAP marks: □ endpoint, △ midpoint, ○ centre, ✕ intersection, ⧗ nearest | the same marks (green), the object snaps chosen in the panel |
| F3 OSNAP, F8 ORTHO, F9 SNAP (grid), F10 POLAR, F11 OTRACK | the same keys, the same status bar |
| object snap tracking, polar tracking (15°) | aligned x / y with a point (orange guides), polar angles in 15° steps |
| grips (the ends, an arc's centre) | drawn on the sketch (squares, +) |
| wheel zoom at the cursor, middle-button pan, double-click wheel: zoom extents | the same (right drag pans too; Home, *Fit*) |
| XREF / attached DXF, layers on and off, clip | drawings: layers shown or not (the list folded), crop (*Crop & place*), position, turn, height |
| not here | grip editing (drag a grip), MOVE / COPY / ROTATE of the sketch, OFFSET, FILLET, text, hatches, dimension objects |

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
