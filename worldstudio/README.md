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
worldstudio/run.sh project examples/long_line_plc   # the long line (no robots: parcels and belts)
```

In WSL, `run.sh` puts Windows' NVIDIA driver (`/usr/lib/wsl/lib`) first for all it starts, so Steel and MuJoCo's GPU mode find the card:
[Running across Windows and WSL](../docs/project-workflow.md#5-running-across-windows-and-wsl).

**Which project or workspace opens.** `run.sh project [PATH] [studio options]`: PATH is a project folder (one with a
`project.yaml`; its parent is the workspace, so its neighbours open from the project name in the top bar), a
workspace folder (a folder of projects: the one opened last there, else the first, opens), or a `project.yaml` file.
Without a PATH the example `examples/two_arm_cell` opens. A relative PATH is taken from where you run the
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
HOST=127.0.0.1 PORT=8092 ACCESS_KEY='<long random key>' ./worldstudio/run.sh project examples/two_arm_cell \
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
world and its line (parcels and belts); the robot tabs (Kinematics, Link, Checks, Control, Monitor) are hidden then.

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
Two Python environments: MuJoCo's, for the page and the nodes (`WORLDSTUDIO_SIM_PY` names another for the nodes), and Isaac's (`~/.venv-isaac`, or `ISAAC_PY`). Robot configs given
directly (`python -m worldstudio CONFIG ...`) still open as before: no workspace, no switching, no nodes.

The example workspace, `examples` ([its README](../examples/README.md)): a project folder each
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
| `project [PROJECT \| CONFIG ...]` (or `tasks`, `teleop`) | the page with a project's robots (default `examples/two_arm_cell`), or the configs given, and a runner and a task controller per robot; a project's runners and controllers get `--project` (its world, each robot's place) |
| `local [CONFIG]` | runner and controller in one process, as fast as it goes: a check, exit 0 when every point is reached |
| `isaac [CONFIG]` | the same in Isaac Sim |
| `test` | worldstudio's, linkmsg's and robotnode's tests |

`demo` and `drive` prefix each program's output (`[studio]`, `[sim]`, `[control]`); Ctrl-C stops them all. CONFIG is a
robotnode config, `examples/robots/ur5e_reach.yaml` by default. The settings are environment variables:

| variable | default | |
|---|---|---|
| `SIM_VENV` | `~/.venv`, else `~/.venv-mujoco4` | MuJoCo's environment: the page with its 3D viewer, the MuJoCo runner, the controllers (`setup` makes it) |
| `ISAAC_PY` | `~/.venv-isaac/bin/python` | Isaac Sim's environment: its runner (the page runs there too: viser is in both) |
| `STUDIO_PY` | `SIM_VENV`'s | the page's Python, when it is to be another |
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
  The chip clicked is the robot every tab shows: Explore's details, Kinematics, Link, Checks, Control and Monitor.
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
  page keeps its place and size). It never opens by itself: **📈 Plots** opens it, on every page load it starts closed.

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
| Tasks | the project's nodes (start, stop) and the tasks they run, each as its node says it goes: below |
| Control | a robot's controller and runner: the robot to control (chips: its control task, a ■ to stop it), the control task (hold, home, teleop, replay; one at a time) and the tasks alongside (disturb, record): below |
| Monitor | what a recording keeps; recordings plotted, looked at closer, sliced and exported: below |

**Tasks and Control** (robotnode/tasks.py): the Tasks tab holds the Nodes card and the Tasks table; the Control tab
starts with the robot to control (the same choice as the robot bar above the tabs) and has four pages: **Operate** (Control, Push the
arm, Record), **Loads** (Load check, Bearing loads), **Tests** (Load test, Drive study, Push test, Benchmark, Agreement; folded until
opened) and **Setup** (Springs, where the URDF has one; Drives, Actuator library, Model). A link in a card's *?* opens the right page.
- **Charts** (web/jointmon.js, web/cmplot.js): one dock under the 3D view, on every tab, opened and closed with the chart button in the top
  bar. *Joints*: every joint's torque against its limits, now and at its worst; *Tool*: the tool, its target and its planned path; *Error*
  (*Force* in a force mode); *Difference*: only with the mirror on. On a phone-sized window it comes after the controls.
  *Hide* leaves only the dock's bar, *Show* brings the charts back. Under the robot list of the Control tab, *Torque*, *Names* and *Load %* switch the
  joints' torque rings, their names (J1, J2, ...) and the numbers (the share of the rated torque, a spring's pull) in the 3D view, each on its own; *Clear path* clears the tool's blue line.
  A yellow bar at the top of the panel says when the studio's files are newer than the program running: restart it.
- **Robots in the Layout tab** (robots.py): the Place card's robot tiles are the workspace's robot configs. Choose one, click its place in the 2D plan (or
  the 3D view, or type `x,y`), then *Add it here*. It stands on the bench, work table or floor under the click. The project file is saved and opened again, so all
  its robots stop and start. The same robot again: a small config beside the project file (`extends: ../rebot_b601_rs/rebot_b601_rs.yaml`, its own
  `robot.name`), with data link topics of its own; it shares the first one's model and drive file. *Remove*: the robot's card in Project or Explore. Move one:
  *Edit*, drag it in the 2D plan (Esc while dragging: back; Ctrl+Z: undone), or click it in the 3D view and drag the arrows at its base, or type its place on
  its card, then *Save and restart*: the simulation has it at the
  old place until then. The frame that teleoperates the tool shows in *Play* only; there a click on a robot chooses the one to drive. A base
  has a position only, no turn. Real arms (`runner.kind: hardware`) are not offered: their motors would start with the project.
- **Charts** float over the lower edge of the 3D view, which keeps its size when they are shown or hidden. The parts' icons: icons.js.
- **Lost connections**: a browser that hangs up before its answer (a page closed, loaded again, asleep) is no error of the studio's and prints nothing; an
  action that took over a second leaves one line. The page says so when the studio does not answer, does not send an action again by itself, and reads the
  state again once the link is back. A sketch whose answer was lost stays on the page and is sent again every 3 s until it arrives. What fails inside a request is in the Debug panel.
- **A tab in the background** lets the live data and the 3D view go after 20 s, and takes them again, with the same camera, when it is seen (app.js,
  `LIVE`). Why: a tab the browser has put to sleep keeps its connections but reads nothing; behind WSL, Windows' relay (wslrelay) then waits for it once
  the studio has stopped, and passes nobody on to the next studio on that port (inside WSL it answers, from Windows the page never loads). `run.sh`
  notices such a stuck port, says so and takes the next free one (with `PORT` set it only says so); closing the old tabs frees it.
- **Robots and mirror** (mirror.py): a row per robot. Its switch, or *all*, sends the chosen robot's commands to it too, to any number of arms with
  the same kinds of joint. Where an arm's joint turns the other way in its URDF, the sign is turned; an angle it cannot reach is refused and named.
- **Tasks table.** Each task as its node says it goes: state (pending, running, done, stopped, error), phase,
  progress, how long it took, message, result (samples, the file saved). A task asked for and not taken by its node
  yet shows as pending (*asked*), and after 3 s as an error (*is it running?*). *Active* (the default: what runs) or
  *All*; *Clear ended* hides the tasks that ended. *Stop* on what runs; *Monitor* opens a task's recording.
- **Control:** one task at a time; starting one stops the one running; with none, the controller holds the arm. A node that is down is named here. Its title shows what drives the arm now (a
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
- **Push the arm** (alongside): tasks that run beside the control task (disturb; a recording runs beside it too). Its title says which run (a pulsing dot,
  the kind, its progress, or *nothing alongside*) and *■ Stop* stops them all; the control task goes on.
  - *Disturb* (the runner): a force and torque on a link (world frame, at its centre of mass), for a duration or
    until stopped, ramped on and off (MuJoCo and Isaac runners). While it acts, a red arrow at the link shows it in the 3D view.
  - *Record* (the controller): every control step, for a duration or until stopped (what it keeps: Monitor).
- **Record** (its own card): *● Record* (or *■ Stop*) with what to keep (the Monitor's channels) and how long. **Live**:
  a row per joint with the command (position, speed, feed-forward torque) and the feedback (position, speed, torque)
  now (Loads page, Load check). **Recording**: pick one of the robot's recordings, slice it (from / to, *All*), choose the data to export (the
  feedback and command quantities, the joints, the signal groups: target, goal, sensors) and get it as CSV, JSON or NPZ
  (`GET /api/export` takes `cols=q,dq,tau,q_cmd,dq_cmd,tau_ff`, `joints=a,b` and `signals=target,goal,<sensor>`, each
  optional). The plots, the closer look and *Save slice* stay in Monitor (*Monitor* opens the recording there).
- **Model** (the last card): what the chosen robot is made of and how its joints are driven. The **URDF**: file, root
  link, links and joints (and how many the config drives), mass, collision shapes, tool frame, base position, and per
  joint its type, range, effort and velocity. The **actuator**, as the runner builds it (the config's `runner.actuator`,
  a PACE model file read in, the URDF's limits where the config has none, `runner.kp`/`kd` over the gains): its name and
  kind (*implicit*: the simulator's joint drive; *pd_dc_motor*: explicit PD, a DC motor's torque-speed line and a torque
  delay), the delay, the encoder bias, and per joint kp, kd, effort, no-load speed, stall torque, armature, damping and
  friction. A spec the runner would refuse shows why.

**Model** (web/model.js, solidcraft.py): 3D modelling with [SolidCraft](https://github.com/tangency-labs/solidcraft)'s web build
(parametric CAD in Rust and wasm, MIT or Apache-2.0), hosted by the studio itself at `/solidcraft/` so the page can drive
the editor in a frame (its `window.solidcraft`, docs/browser-api.md in its repository). The site is 276 MB, so it is not in the
repository: `python tools/get_solidcraft.py` downloads the pinned release (0.62.0), checks its SHA-256 against the
release's list and the pin in the script, and unpacks it to `worldstudio/vendor/solidcraft` (git-ignored; `WS_SOLIDCRAFT`
chooses another folder). The releases are not signed. *Open editor* puts the editor over the page (*Back to the studio*
hides it; the design stays open in it); *New* starts an empty design. *Save* (Ctrl+S) keeps the design, its timeline and
parameters, as `models/NAME.sc.json` beside the workspace's `sketches/` folder (`model_list`, `model_save`, `model_load`,
`model_delete`); a click in the list opens one. The editor is the full app (its File menu is what exports a robot), so it
keeps its own recovery copies in the browser; the design that counts is the saved one. The first load downloads about
110 MB (the wasm, 248 MB unpacked: served in chunks, not gzipped). Other exports (STEP, STL, glTF, MJCF) are the editor's own
File, Export, then the browser's download: the page cannot read the files the editor writes to its in-memory file system.

*Robot to the studio* is the robot designer's last step. Design the robot in the editor: a component for each link,
`joint.create` for each joint (revolute or slider, with limits), `joint.dynamics` for effort, velocity, damping and friction
(without them the editor writes 1000 N m and 10 rad/s, and the import warns), mass from the material or
`component.physical_override`. The button drives File, Export, Simulation & Robotics, URDF in the editor, catches the
URDF and the mesh of each link it downloads (no download reaches the browser), saves the design, and sends them to
`model_robot_import` (solidcraft.py: `import_robot`). That writes `robots/NAME/` (URDF and meshes), a robotnode config
`robots/NAME.yaml` (task controller, MuJoCo, implicit drives with gains from each joint's effort: kp 13 x effort,
kd kp / 20; the tool is the end of the chain) and a project `NAME/project.yaml` holding it; the page then offers to open
that project. The config is yours to edit like any other. Tested end to end: a three-joint arm designed in the editor
passed *Verify* and followed a joint command in the simulator to the commanded pose.

**Monitor:**
- **Record.** What a record task keeps, every control step: the joints' **position**, **velocity**, **torque**
  (measured), the **joint command** (angle, speed, feed-forward torque), the **teleop target** (the pose target, and
  the joints the controller is going to), the **sensors** (the robot config's `sensors:`, simulated by the MuJoCo
  runner: robotnode's README). For a duration (until stopped, 5, 10, 30 s); *● Record* (or the toolbar's ● Rec).
- **Recordings.** Every record and replay task's samples, as the controller streams them (`link.record`, and the
  target and sensors on `link.record` + `_signals`). Each recording says what it kept, and has:
  - **a safety check** (web/safety.js) of the slice, above the plots: per joint the command's range, its own speed
    (the step between samples over the time, so a jump shows) and feed-forward torque, and the feedback's range, speed
    and torque, against the robot's limits (the URDF's range, speed and effort; the actuator's effort limit where it has
    one; a full-turn placeholder range is not checked), and the tracking error (peak / rms of command minus measured).
    Each cell is green, amber (inside the margin: position within 5 % of the range, speed or torque at 90 % / 80 % of
    the limit, error over 3 °; all editable, kept in the browser) or red (over the limit); the verdict says whether the
    run is within limits, close, or over. *First time at each limit* lists where it happened (click: a slice of 1 s
    around it); a row opens the closer look. It checks what was recorded: a teleop or replay run in the simulator
    predicts a robot's, it does not certify it;
  - plots per joint (measured against commanded), and below them the target, the goal and each sensor (a group each);
  - **a closer look** (⤢ at a joint or a group): large plots, dragged over to zoom in, double-click for all of it, a
    tooltip with the values of the chart under the pointer at that time;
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
I/O map, SIMATIC AX structured text, Siemens TIA Portal sources) is here.

## The plan editor (the Layout tab), next to AutoCAD

The Layout tab's 2D plan (`web/plan.js`) draws the floor plan top-down on a canvas and does what CAD does as the
pointer moves: the crosshair, the snap and its mark, tracking guides, the tool's rubber band with its dimensions, a box
by the pointer with the coordinates (dynamic input). With no tool on, a click chooses a robot, a piece of equipment or
an object (a bench, a wall, a box) and shows its card; in *Edit* a drag moves it (Esc: back; Ctrl+Z: undone; Delete;
Ctrl+D: a copy, not for robots). What stands on a bench is not carried along. While something is placed or moved, the grid lines drawn at this
zoom hold it when it comes within 10 pixels; between them it goes by the grid step (which can be finer than the lines).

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

## The Design tab: strength studies (finite elements)

The Design tab checks a robot design in two ways. The **design check** (the settings in the workspace's `design/`
folder, or `python -m worldstudio design-check SPEC.yaml`, `worldstudio/design_check.py`) does the mass budget, each
joint's torque against its motor and gearing, and the payload the motors carry, from a URDF. The **CAD parts** card
(`design_web.py`, `step_parts.py`, `fea_part.py`, `web/design.js`, `web/study.js`) is a finite-element workbench for
one part, or a few parts bonded together, of a model.

**Bill of materials.** `python -m worldstudio bom-check ASSEMBLY.step README.md [--rules R.yaml]` (`worldstudio/bom_check.py`)
compares an assembly STEP's parts with its BOM (Markdown tables or CSV): counts, made parts by file name, bought parts by their
specification, what is in one and not the other; `--html` adds the exploded assembly as one page, each part clicked for its BOM row. In the Design tab, the **CAD model** card (its BOM check tab)
runs it (`bom_web.py`, `web/bom.js`) and opens the exploded page over the studio window; there joints can be defined (axes from a
part's cylinders), moved, checked for collisions and swept for their stops (`bom_motion.py`, Coal). The workflow: [docs/bom-check-workflow.md](../docs/bom-check-workflow.md);
a case study on both reBot B601 arms, with the gripper's rack-and-pinion check that followed: [docs/bom-check-rebot/](../docs/bom-check-rebot/README.md).

**The model.** Choose a *STEP* file (an assembly of solids), a *URDF* (its meshes and its joints) or a *folder of STL
files* from the list (the repository's `examples/`, the workspace's `cad/` folder, the CAD folders added in the CAD model card (or `WORLDSTUDIO_CAD`)
separated by `:`), or *Load a model file…*. *Scan* reads the parts; the meshes are made once and kept. The part list is at
the top: filter it, tick parts, *Check all listed*, *Invert*; in the 3D view a click chooses a part, **Shift + drag** a
box chooses the parts inside it (Ctrl + Shift adds). *Isolate* hides the others. A URDF's **joints** are sliders under
the list: the parts move with them, and a study is made at the pose it was set. A STEP part is cut into its CAD faces; a mesh
into faces by a 35° angle between triangles.

**The study** (*Setup, Solve, Results*) of the chosen part:

| | |
|---|---|
| Material | steel, aluminium, titanium, magnesium, and printed PLA, PETG, PA12, PLA-CF along or across the layers (a print is weak across them); yield and stiffness from the list |
| Failure criterion | von Mises (ductile metals), max principal (a print, a casting: it cracks in tension), Tresca; the safety factor is yield over that stress, away from the supports and loads (a patch load makes a local peak the mesh keeps raising) and at the peak |
| Supports | fixed; cylindrical (a bore or shaft: the axial and the tangential direction fixed or free); frictionless; a displacement; elastic (springs normal and along the surface) |
| Loads | a force on faces; a force at a clicked point; a remote force (a force and a moment at a point, spread rigidly on the faces: what a bearing seat or a flange carries); a torque about an axis (from a bore or a flange, or typed); a pressure; the part's own weight, or an acceleration |
| Load cases | each load belongs to a case; combinations multiply the cases (rated, peak, with and without payload): the cases are solved once each, a combination is their sum (the problem is linear), and the one with the lowest safety factor decides. *Find the limit of* a case gives how many times that case the part takes before the safety factor falls to the one wanted, with the other cases as in the first combination (exact, no more solving) |
| Natural frequencies | the first modes of the part on its supports (*Natural frequencies*), the mode shapes animated |
| Assembly | other parts bonded to the part (penalty ties, no slip, no separation), each with its own material; *Touching this part* lists the parts within 0.5 mm; the contact tolerance field widens it |
| Mesh | element size, a smaller size at the supports and loads, *Converge* (the study again at four sizes, with the verdict on the change) |
| Results | the stress, the displacement, the safety factor on the part; the deformation (exaggerated, with the original shape faint), a section plane, a probe; the reactions against the loads (the check that the solution holds the load); a Markdown report |

**What solves it.** The part is meshed in quadratic tetrahedra by gmsh; the elasticity problem is assembled by scikit-fem
and solved by a direct solver (cuDSS on an NVIDIA GPU if it is there, else Pardiso; `WORLDSTUDIO_FEM_SOLVER=cudss|pardiso`).
A STEP solid is meshed from its CAD (the picked faces are found again by their centres). A **mesh model** (STL, URDF)
has no CAD faces: a picked patch is found again on the solid by where it is, and the solid is made from the surface. A
closed mesh is filled by gmsh; **a mesh that gmsh cannot fill, or that is not closed (a print's STL often has small gaps), is
rebuilt on a grid of cubes the size of the mesh, each cut into six tetrahedra** (the surface is then stepped about a cube: the
stress at edges is approximate, and the cubes need a size that holds the part's thinnest wall). Pieces of the mesh that touch
nothing that holds the part are left out (a loose piece would float free); supports and loads on two pieces that do not touch
are refused. A run is a process of its own with its memory capped at 70 % of the machine's: a model too fine ends with a message,
not the machine (a WSL virtual machine). About 250 000 unknowns need a few GB; the element limit of a study is 400 000.

**A study is a file.** *Export / import* writes `NAME.study.yaml` (the settings, the parts by name and size, the faces by
where they are and their area, the parts shown and chosen, and the arm's pose) to the design folder's `studies/`, and
opens one again on another copy of the model; studies found in the examples are listed too. `examples/design_check/studies/`
has the OpenArm's J4 link under its J5 motor's torque (a STEP assembly), `examples/parol6/studies/` the PAROL6's upper arm.

**The arm** (a URDF model): *Arm statics and payload* under the joints gives, at the pose, the weight of the arm beyond a link
and of a payload carried at the tool as the force and moment on that link's joint (the loads of a study), and the static torque
each joint holds against its motor's torque x ratio x efficiency, and so the payload the motors allow.

Linear elastic, small displacements: no contact that can open, no bolt preload, no fatigue, no buckling, no creep (a printed
part creeps). A screening of the weight, strength and torque of a design, not a certification.

**An example, with the PAROL6**: `examples/parol6/` (README there). `python tools/build_parol6.py --src DIR` builds its model from
the two Source Robotics repositories, `worldstudio/run.sh project examples/parol6`.

## Joint torque limits from the motor data

A joint's `effort_limit` (the peak torque the drive gives, in the URDF as `effort` and in the actuator spec) and `rated_torque` (the
continuous torque it holds) are what the safety checks (the Monitor's recordings, the Control tab's live table, the live plots, the
Design tab's arm statics) compare the measured torque with. They are worked out from the motor, the gearing and the driver's current
setting, in joint-side N m:

```
peak at the joint       = motor torque at the moving current  x ratio x efficiency
                        = holding torque x (moving current / rated current) x ratio x efficiency
continuous at the joint = peak x (holding current / moving current)         (the hold multiplier)
```

* **holding torque**: the motor's datasheet torque at its rated current (a NEMA17 "65 N cm" is 0.65 N m).
* **current**: a stepper's torque follows the winding current (below magnetic saturation), so a driver set to 85 % of the rated current
  gives 85 % of the holding torque; a hold current of 70 to 88 % of that gives the torque the arm can *stand* on. If the datasheet's
  rated current is not known, the driver's maximum current is the best guess (say so where you use it).
* **ratio**: the gearbox's, times any belt stage (J3 of the PAROL6: a 20:1 planetary, then a belt 38:42: 20 x 38 / 42 = 18.095 : 1).
* **efficiency**: of the belts and gears, 0.7 to 0.95; a guess unless it is measured. It lowers the torque the joint gets, not what the
  motor gives.
* a stepper's torque falls with its speed (the pull-out curve): these are low-speed values; a servo's peak torque is taken from its
  datasheet at the current limit the drive allows, the continuous one from its rated torque.

Example, PAROL6 shoulder (J2): 0.65 N m x 0.85 x 20 x 0.8 = **8.84 N m** peak; holding at 80 % of the moving current: x 0.8 = **7.07 N m**.
The arm's six joints: 2.83, 8.84, 5.54, 1.22, 1.22, 1.09 N m peak; 1.98, 7.07, 4.43, 0.98, 0.98, 0.96 N m continuous
(`examples/parol6/parol6_actuator.yaml`, `README.md` there: the table and where each number comes from). The same numbers go into the
design check (`motors:` catalog, motor side before the efficiency) and the Design tab's *Arm statics* (*PAROL6 motors*).

In the actuator spec the same formula is the config: give the motor and the limits are worked out (a list in joint order, or
`{joint: value, "*": default}`):

```yaml
motor_torque: [0.65, 0.65, 0.45, 0.45, 0.45, 0.16]   # N m, the motor's holding torque at its rated current
current: 0.85                                         # the driver's moving current, of the rated current (the torque follows it)
hold: [0.70, 0.80, 0.80, 0.80, 0.80, 0.88]            # the holding current, of the moving current
ratio: [6.4, 20.0, 18.095, 4.0, 4.0, 10.0]            # the reduction, motor to joint
efficiency: 0.8
# effort_limit = motor_torque x current x ratio x efficiency   (the peak)
# rated_torque = effort_limit x hold                           (the continuous torque)
```

`motor_torque` and `ratio` go together (one without the other is refused); `current`, `hold` and `efficiency` count 1 where not given. An
explicit `effort_limit: [..]` or `rated_torque: [..]` in the file wins over the worked-out value (for a drive given by its torque limits
alone). The simulator clips the drive's torque at `effort_limit`; `rated_torque` is only for the checks. The torque checks use the rated
torque where it is known (a warning at the threshold, a failure at 100 %), else the peak.

**What if a different motor or reduction?** The Control tab's *Drives* card shows each joint's motor torque, current, hold, ratio and
efficiency and the peak and rated torque they give. Change one (a stronger motor, a higher reduction) and the live table, the bottleneck
line and the live plots are compared with the new limits at once; *max seen* is the largest torque the load asked of the joint. The torque
the load needs does not change (it is the weight and the disturbance, not the drive), so a bigger limit moves the bottleneck to the next
joint, and a higher ratio lowers the speed the joint can reach, which the card does not show. *As YAML* gives the lines to put in the
actuator file; restart the runner to make the simulation itself use them.

## Seeing the bottleneck: the Control tab's live monitor

Apply a disturbance to the end point (Control tab, *Push the arm*: a force and a torque on the tool link, held for a time) and
watch the *Live* table of the Record card: for every joint the command and the feedback now, the margin to the nearest position limit, the
speed and the torque as a share of the limits, the largest torque since *Reset peaks*, and above the table the joint that is nearest its
torque limit (*bottleneck now*). Green is within the threshold, amber over it (the Monitor's thresholds: position margin 5 %, speed 90 %,
torque 80 %), red at or past the limit. *Live plots* opens the live window: a plot of each joint's position, velocity and torque, the
command dashed and the feedback solid. In the torque plots the command is what the drive is asked for (the PD torque plus the
feed-forward, with the actuator's gains: the feed-forward alone does not know a load pushing on the arm) and the rated and the peak torque
are drawn as lines; a plot whose joint is near a limit gets an amber or red frame (the why in its tooltip) and the window's head says
which. The same limits are in the Monitor's recordings (hover the plots for the values).

**When the arm stands still.** Above the table, *collision hold* says the runner's collision check tripped (`runner.collision.on_hit:
hold`: the arm is held where it is and every command is ignored, until a reset) and which pair of shapes touched; *at its limit* names
joints at the end of their range (a command past it cannot move them). *Reset joints* is the way out in a simulation: the runner puts the
joints back at the initial pose at rest (task kind `reset`, params `q` and `joints` to choose where and which), clears the hold and any
disturbance, and the controller then holds there. A real arm cannot be put anywhere: the runner refuses.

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
