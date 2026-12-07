# dryrun

Joint commands on a robot, simulated or real, run and recorded the same way.

One YAML spec says:
- which robot and joints;
- how the joints are driven (the actuator);
- where each command starts;
- which commands (waves, chirps, steps, replays; positions, speeds or torques);
- how each command stops;
- the safety limits.

The run loop takes every command through the same phases, with a safety monitor on every tick:

> approach → hold → settle → ready → **record** → stop → finish → release

It records the same files with every robot:
- `NAME.npz`: the command alone, from t = 0;
- `NAME.log.npz`: the whole run;
- `result.json`.

The core needs numpy, PyYAML and pydantic, and nothing from robot_studio. It runs on a PC or on a robot's own
computer (Python 3.10 or newer):

```bash
pip install ./dryrun                # in robot_studio's repository: the core, the tcp and python drivers
pip install './dryrun[mujoco]'      # + MuJoCo in the same process, and the emulator
pip install './dryrun[xacro]'       # + .xacro robots
pip install './dryrun[pinocchio]'   # + Pinocchio for the holding torques (else MuJoCo's)
pip install './dryrun[analysis]'    # + dryrun analyze, the report, dryrun curve (Pinocchio with Coal, plotly)
```

The robot's computer needs the core and its driver only. The analysis runs on a PC, on a copy of the run's folder.

## The command

```bash
dryrun run spec.yaml --on mujoco -o runs/sim            # 1. run and record, in the simulator
dryrun analyze runs/sim                                 # 2. the checks: analysis.json, report.html
dryrun run spec.yaml --on hardware --after runs/sim -o runs/robot   # 3. the robot, after a passing 2
dryrun analyze runs/robot                               # 4. the robot's run through the same checks
dryrun gif runs/robot [--view side]                     # NAME.gif per command (MuJoCo, offscreen)
dryrun export runs/sim --format csv,json,npz,pt         # the run's joint angles as files (export/)
dryrun run spec.yaml --studio anymal --live            # 1. shown live on a studio robot, at the robot's speed
dryrun run spec.yaml --analyze                          # 1 and 2 at once, folder dryrun-NAME-SIMULATOR
dryrun emulate spec.yaml --port 5555                    # the spec's robot in MuJoCo, real time, behind TCP
dryrun curve preview spec.yaml -o curves.html           # the commands as the simulator gets them
dryrun curve fit rec.npz --key des_dof_pos -o cmd.yaml  # a recording's targets as a wave command
```

- **Run.** Each run writes `NAME.npz` (the command alone), `NAME.log.npz` (the whole run) and `result.json` (events,
  the monitor's trips, timing; `"analysed": false`). With a spec `reference` that has `targets_key`, a simulator run
  also replays the reference's targets (`reference.log.npz`): the analysis takes its peak speed and torque-limit
  time as the allowance. `--only NAME` runs one command. With `controls: true` and Pinocchio installed, the positive
  controls run too.
- **Analyze.** It reads the folder and the spec (the copy in `result.json`, or `--spec`) and writes:
  - `analysis.json`: per command, the precheck on the targets, the findings (joint stop, command beyond a limit, the
    torque limit, speed, self-contact, outside the reference's range), the risks and margins (below), the verdict
    against `expect`, the Pinocchio cross-check's residual, and the readiness for the robot;
  - `media/`: the robot as it moved, from three viewpoints (three_quarter, front, side; `--views`), one JPEG of all
    frames per command and view (needs `[mujoco]`; `--no-media` skips it);
  - `report.html` (`--no-report` to skip), next to `media/`: keep the folder together.

  A command whose spec changed since the run is not analysed. The exit code is 1 when an expectation is not met.
- **Readiness.** Per command, from its run:
  - *not for the robot*: it failed, the safety monitor would stop it, or a serious finding (nan, contact,
    joint_limit, command_limit, torque); the gate refuses it;
  - *with care*: another finding (speed, range), or a risk: tracking (the angle more than `checks.tracking_error`
    from its target in the command), drift (the error's mean over `checks.drift_window` above `checks.drift`: a slow
    offset, e.g. gravity against a low kp), settle (still `checks.settle_error` off at the end), torque or speed above
    `checks.margin` of the limit, within `checks.limit_margin` of a real stop, shapes closer than
    `checks.clearance_warn`;
  - *ready* otherwise. Commands with `expect` (the positive controls) are made to fail and are counted apart.
- **The report** says it first (a banner and a table per command), then one command at a time: the robot from three
  viewpoints and the charts per joint, moving together (play, scrub, or hover a chart: the picture follows; the
  charts' cursor follows the picture), the command's risk checklist with its worst values, how the command is made
  (its settings, the targets' range, peak speed, acceleration and torque), then the robot (mass, links, joints,
  collision shapes, the actuator per joint, the start, stop and finish) and what each check means on the robot.
- **Stop and finish.** After the command the joints are brought to rest (`stop`), then taken back to the pose held
  before the command (`finish: {pose: initial}`, the default) and held there: each run ends where its command
  started. `finish: {pose: none}` ends where the stop leaves them.
- **Export.** `dryrun export FOLDER` writes each command's whole run as `export/NAME.csv` (time, phase, the URDF
  joint angles), `.json` (the same and the targets), `.npz`, and `.pt` with PACE's names (time, dof_pos,
  des_dof_pos, joint_names). robot_studio plays a `.json`, `.csv` or `.npz` in its 3D view:
  `python -m studio.dryrun.player PROJECT --robot ID export/NAME.json --loop`, a robot program for a robot element
  with `control: external` (an external controller entry, so the web app needs no change).
- **The collision guard.** `safety.collision_margin` (3 mm): two of the robot's own URDF collision shapes closer
  than that (Pinocchio + Coal, only the pairs that can come close) stop the robot, checked every tick at the measured
  angle and the target; after a simulated run the analysis applies it to every tick (`collision`, serious). A robot
  run needs Pinocchio; `controls: true` adds `control_collision`. See docs/dryrun.md, "The collision guard".
- **The simulator's contacts against Coal.** The report compares them per pair of links: both (a contact), only the
  simulator (its shapes differ from the URDF's, a mesh's hull: a warning), only Coal (the simulator did not collide
  them: a finding). `physics.self_collisions: false` turns the simulator's self-collisions off where its hulls give
  false contacts. See docs/dryrun.md, "The simulator's contacts against Coal".
- **Live in the studio.** `dryrun run SPEC --studio ROBOT` sends every tick's URDF angles to the robot element ROBOT
  of a running robot_studio (`control: external` in its project), over fastmq on its `command` topic (`view.py`;
  needs `dryrun[studio]`). One way: the run never waits for the studio, and its arrays are the same with or without
  it. A message goes at most every 4 ms, and the last pose always goes. A simulated run is faster than real time
  (ANYmal in MuJoCo, about 13x), so the studio shows it fast-forward; `--live [SPEED]` paces the simulator to the
  wall clock (1 = the robot's speed). On the robot (`--on hardware`) it shows the measured angles, live.
  Checked on the PACE spec's `real_commands` (8 397 ticks) with a studio worker: every pose the studio showed was a
  pose of the run (within 1.5e-6 rad), and it ended on the run's last pose; `--live 4` took 5.5 s for 21 s of motion.
  With the angles goes the run's state, in a robot program's status: the command, where it runs, its phase, the
  monitor's first trip, done or error. The studio's robot panel shows it, and the inner controller
  `studio:dryrun_link.py` logs it; robot_studio's `examples/anymal_dryrun` has both. `--studio-topic TOPIC` sends
  on that topic instead of the robot's own: the studio's dryrun link reads it, renames the joints, and moves the
  robot (several robots, other joint names; docs/dryrun.md, "The dryrun link").
- **The gate.** `--on hardware` first reads the simulator run's folder (`--after`, default `dryrun-NAME-SIMULATOR`):
  - in `result.json`, every command with the same hash (command, start, stop, finish, joints, dt), completed, with
    no error and no safety trip;
  - in `analysis.json`, the same commands with nothing serious found (nan, contact, joint_limit, command_limit,
    torque).

  Otherwise nothing moves and the exit code is 2. Copy the analysed folder to the robot's computer, or point
  `--after` at it. `--force` skips the gate; `--yes` skips the question before the robot moves.
- **Isaac Sim** runs in Isaac's own Python, with the package on its path:

  ```bash
  OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH=dryrun/src ~/.venv-isaac/bin/python -m dryrun run spec.yaml --on isaac
  ```

  The URDF is converted to USD once (NVIDIA's urdf-usd-converter) and cached in `~/.cache/dryrun/isaac/`.

## The modules

| module | what |
|---|---|
| `spec.py` | the spec |
| `waves.py`, `commands.py` | command shapes and kinds, and the plan the run loop runs |
| `sequence.py` | the run loop |
| `safety.py` | the safety monitor |
| `view.py` | the run shown live on a robot_studio robot (`--studio`, fastmq) |
| `actuator.py` | the PD + DC motor model a simulator applies |
| `record.py` | `NAME.npz`, `NAME.log.npz`, the loop's timing |
| `robot.py` | the robot from the URDF alone: joints in Pinocchio's order, limits, gravity torques, the link pairs a simulator must not collide |
| `session.py` | one run: prepare the commands, run them on a simulator or the robot, the gate, save |
| `cli.py` | the `dryrun` command |
| `urdf/` | xacro and `package://` resolved (`prepare.py`); the URDF in MuJoCo (`mujoco.py`) and in USD (`usd.py`, `usd_fixes.py`) |
| `backends/` | `mujoco.py`, `isaac.py` (simulators, in this process); `emulator.py` (MuJoCo behind TCP); real robots: the Driver interface and `Paced` (`base.py`), `tcp.py`, `user.py` |
| `analysis/` | the PC side: `model.py` (Pinocchio + Coal), `precheck.py`, `checks.py`, `analyze.py` (`dryrun analyze`), `report.py`, `render.py` (`dryrun gif`), `curve.py` (`dryrun curve`) |

A robot is a driver with five methods (`backends/base.py`): `connect`, `read`, `command`, `damp`, `close`.
`Paced(driver, joints, dt)` makes it the run loop's backend:

```python
from dryrun import sequence
from dryrun.backends import Paced, TcpDriver

backend = Paced(TcpDriver("192.168.0.10", 5555), joints, dt=0.004)
result = sequence.run(backend, plan, hardware=True)      # plan: commands.plan(...)
```

## With robot_studio

robot_studio imports this package from the repository (no install). `studio dryrun SPEC` runs and analyses at once,
with the simulator in a studio worker (its own venv), and writes the same files, `analysis.json` included.

The user guide is [docs/dryrun.md](../docs/dryrun.md). The rest of the split is in
[docs/dryrun_standalone.md](../docs/dryrun_standalone.md): the motorlab backend for Damiao motors over USB-CAN, then
the studio adapter.

Tests: `python -m pytest dryrun/tests`. With numpy, PyYAML, pydantic and pytest only, the MuJoCo and analysis tests
are skipped.
