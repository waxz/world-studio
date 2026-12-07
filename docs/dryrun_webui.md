# The dry-run in the web app: an evaluation

How to run the dry-run workflow (`studio dryrun`, [dryrun.md](dryrun.md)) from the studio's web app, as an external
controller that does nothing until the user presses Start. This page weighs the ways to do it against the code as it
is. Nothing here is built yet, except the SIGTERM fix below.

## What the workflow needs from a UI

| step | today (CLI) | what a UI must give |
|---|---|---|
| choose | the spec file, `--simulator`, `--only`, `--controls` | a spec picker, the simulator, the commands to run |
| simulate | `studio dryrun SPEC`: about 10–25 s per command in a worker, no output until each command ends | Start, Stop, progress per command, the verdicts |
| robot | `--on hardware`: the gate (a passing dry-run), then "Type yes" on stdin | the gate's answer shown, an explicit confirmation, then Start |
| operator go | `initial.confirm`: Enter on stdin, per command | a Go button while the robot holds at the pose |
| stop | Ctrl-C: the loop damps the joints (kp = 0, kd = damping) | a Stop that damps, never a plain kill |
| results | `NAME.npz`, `NAME.log.npz`, `result.json`, `report.html`, `NAME.gif` | links to the report and GIFs, the verdict table |
| compare | `--compare HWDIR` | a button on a hardware run |

## What the web app has

The background survey found the following, with file references:

- **Server.** Standard-library HTTP:
  - `studio/web.py`: routes in `do_GET` and `_post`; state-changing requests serialised by the `SERIAL` set;
  - live updates by server-sent events, `GET /api/events`, which `StudioApp.emit(type, ...)` feeds;
  - every POST carries the per-run `X-Studio-Token`.
- **Frontend.** Plain JavaScript (`studio/web/app.js`, `index.html`). A tab is three pieces:
  - a `data-tab` button;
  - a `tabpane` section;
  - a `renderX()` function and a `case` in `onEvent`.
- **External controllers** (`studio/external.py`):
  - each is a project entry `{use, type: external, args, enabled}`;
  - its process runs in a process group of its own, with its log kept and shown by level, and dies with the studio;
  - the Project tab shows a card with Stop / Restart and "Stop all";
  - a command needs an "Allow" once per entry, remembered in `trusted_controllers.json`.
- **Auto-start.** `ExternalControllers.sync()` starts every enabled, trusted entry as soon as the project is open
  and built (external.py:310–343). There is no "manual" entry: this is what the request asks to change.
- **Stop.** `Process.stop()` sends SIGTERM to the group, then SIGKILL (external.py:66–88).
- **Live robot.** viser draws the scene; `StudioApp.set_poses` and the `joints` / `sim` events move it. External robot
  programs already publish joint state on fastmq topics (`studio/robot_link.py`).
- **Workers.** One request, one reply (`studio/protocol.py`, `worker_client.py`). A dry-run command is one blocking
  request: no progress messages, no cancel op. Closing or killing the worker is the only way to stop it.

## Found and fixed now: SIGTERM did not damp

Ctrl-C raises KeyboardInterrupt, which the run loop catches: it sends the damping command, then ends. SIGTERM, which
the studio's Stop sends, ended Python at once. The robot was left to its own watchdog, and nothing was saved.

`main_hardware` now handles SIGTERM as Ctrl-C (`term_as_interrupt` in `dryrun/src/dryrun/session.py`). Tested on the
emulator: SIGTERM 6 s into `wrist_sine` gives:
- "stopped by the operator: damping";
- the command's abort `operator`;
- the next command not run;
- the results saved.

Any UI must still stop with SIGTERM or SIGINT, never SIGKILL first. The external controllers' 2 s grace before
SIGKILL is enough for the damping command.

## Three ways

### A. An external controller with a manual start

Run `studio dryrun` as an external controller entry, with a new field that keeps it from starting by itself:

```yaml
controllers:
  - use: studio:dryrun
    type: external
    start: manual                      # new: not started by sync(); a Start button on its card
    args: examples/dryrun/ur5e_arm.yaml --on hardware --after dryrun-ur5e_arm-mujoco
```

To build:
- **`start: manual`.** `sync()` creates the process in a `ready` state without starting it. The card shows
  **Start**; `POST /api/external {use, action: "start"}` starts it, once, after the usual Allow. A finished run goes
  back to `ready`, not to a restart.
- **`studio:dryrun` as a built-in name.** It maps to `python -m studio.cli dryrun ARGS` in the project's folder.
- **No stdin.** Two prompts need replacing:
  - "Type yes": the card's Start asks with `confirm()` and passes `--yes` for `--on hardware`; the gate still runs;
  - the operator's go: a `--go-file PATH` or a fastmq topic the card's **Go** button writes, read by `_Operator`
    instead of stdin.
- **Progress.** It is already in the log: `[6 simulate] NAME: ... PASS` and `[hardware] ...` lines show on the card.
- **Results.** Links to `report.html` and the GIFs from the output folder.

The cost is small: about 150 lines in `external.py`, `run.py` and the card in `app.js`. It reuses:
- the process groups;
- the log viewer;
- the Allow step;
- Stop (SIGTERM now damps).

The limits:
- the settings are a text line of arguments, not a form;
- there is no live robot in viser, only the log;
- one entry per configuration.

### B. A Dry-run tab, the engine run inside the studio

A tab of its own:
- the spec picker and the simulator;
- a checklist of commands;
- Start, Stop, Go;
- a live table of verdicts.

`POST /api/dryrun {action: start | stop | go}` runs `DryRun` / `main_hardware` on a thread, as `play()` runs the
simulation (app.py), with `log=lambda m: self.emit("dryrun", line=m)`.

Problems:
- **Stop.** The simulator run is one blocking worker request per command (up to 25 s; Isaac's start takes minutes),
  and the worker has no cancel. A stop means killing that worker, which is its own process (not the studio's scene
  worker), so this is safe but coarse.
- **Damping.** On the robot the loop runs in the studio process. Stop must reach it as a flag the loop checks every
  tick: signals only reach the main thread, so the KeyboardInterrupt path does not work from a thread.
  `sequence.run` would take a `stop()` callable beside `ready()`.
- **Live view.** The hardware loop can publish the joints (about 30 Hz) through `emit("joints")`, so viser shows the
  robot moving. The simulator run cannot, without a streaming worker op.
- **Risk.** A 500 Hz hardware loop on a thread of the web server shares the GIL with the HTTP handlers, viser and
  the SSE queues. Timing would get worse than in a process of its own (2.00 ms mean, p99 2.05 ms on the emulator
  today).

This is the best experience, at the most cost: about 600 lines, and the hardware loop's timing at risk.

### C. Both: the tab as a front end to the managed process (recommended)

Build A first. Then make B's tab a form over A's process:
- **The tab writes the command line.** The spec picker, simulator, commands, `--gif` and the output folder become a
  `studio dryrun ...` command.
- **Start** runs it through `ExternalControllers` as a one-off manual process:
  - the same group, log, Allow and Stop;
  - for `--on hardware`, a confirmation in the page that names the robot (driver, host:port) and the gate's result.
- **Go and Stop** go to the process: Go through the go-file or topic, Stop as SIGTERM (damping, as tested above).
- **Live view, robot.** The hardware loop publishes `{joints, velocities}` on the robot link's state topic, already
  in the format external robot programs use, throttled to 30 Hz. viser then shows the robot moving, with no new
  drawing code.
- **Live view, simulator.** No live view. The run's GIF (`--gif`) and the report are linked when it ends: a dry-run
  in the simulator takes seconds, and its value is the result, not watching it.
- **Results.** The verdict table is read from `result.json` when the process exits; `report.html` and `NAME.gif` are
  served from the output folder.

Why C:
- the hardware loop keeps its own process (its timing, and SIGTERM handled on its main thread);
- a crash of the run cannot take the studio down, and the reverse: it dies with the studio and damps first;
- it reuses the approval and process machinery the studio already trusts for robot programs;
- the CLI and the UI run the same code path, so a run from the UI matches a run from the terminal.

## Safety rules for any of them

1. **Nothing starts by itself.** A dry-run entry is never started by `sync()`, a rebuild or a project load. A run
   that ended stays ended.
2. **Starting a robot run asks first.** The page shows the robot (driver, host:port), the gate's result (the passing
   simulator dry-run, by command hash) and the safety settings. The user confirms. `--force` stays CLI-only.
3. **Stop damps.** SIGTERM (or SIGINT), then the 2 s grace, then SIGKILL. Leaving the page or the SSE stream does not
   stop a robot run. Closing the studio does: the parent-death signal is SIGTERM, which now damps.
4. **One robot run at a time** per robot (host:port); a second Start is refused while one runs.
5. **The operator's go stays per command** (`initial.confirm`), as a button that is live only while the robot waits.
6. **The robot's watchdog stays the last line.** If the studio and the run both die, the robot damps after
   `safety.watchdog` without commands.

## Order of work

1. `start: manual` external entries with a Start button (useful beyond the dry-run).
2. `studio:dryrun` built-in, `--go-file`, the hardware confirmation dialog.
3. The hardware loop's joint state on the robot link (live viser view).
4. The Dry-run tab as the form over 1–3, with the results table, report and GIF links.
