# dryrun as a standalone program: design

## The goal

One program runs joint commands on a robot and records what happened, in any of three places:

| where | backend | what drives the joints |
|---|---|---|
| a PC, no robot | `mujoco` (or `isaac`) | the simulator, in the same process |
| a PC with a USB-CAN adapter | `motorlab` | the motors directly (Damiao, through motorlab's Python binding) |
| the robot's own computer | `motorlab`, `tcp` or `python` | its motors, its bridge, or its SDK |

The program is the same in all three. The spec (robot, actuator, start, commands, stop, safety) and the files it
writes (`NAME.npz`, `NAME.log.npz`, `result.json`) do not change with the backend.

robot_studio is a user of this program, not its host. The coupling is one adapter: a backend that runs in a studio
simulator worker, and the web app's view of a run. Nothing in the program imports `studio`.

## The folder

A top-level folder `dryrun/` in the robot_studio repository, with its own `pyproject.toml`. Installing it does not
install robot_studio:

```
robot_studio/
  dryrun/                          the standalone program (package `dryrun`, command `dryrun`)
    pyproject.toml
    README.md
    src/dryrun/
      spec.py                      the YAML spec (pydantic)
      waves.py, commands.py        the commands: shapes, modes, the plan for the run loop
      sequence.py                  the run loop: approach, hold, settle, ready, record, stop, finish, release
      safety.py                    the safety monitor
      actuator.py                  the PD + DC motor model (the simulators' actuator)
      record.py                    NAME.npz (the command), NAME.log.npz (the whole run), result.json
      cli.py                       dryrun run | analyze | gif | curve | emulate | check
      backends/
        base.py                    the Backend and Driver interfaces; Paced: calibration, joint map, real-time ticks
        mujoco.py                  the robot hung in MuJoCo, in this process
        isaac.py                   the same in Isaac Sim (run inside Isaac's Python)
        motorlab.py                Damiao motors over USB-CAN (MIT mode: q*, dq*, kp, kd, tau_ff)
        tcp.py                     the JSON-lines bridge client; emulator.py: MuJoCo behind it
        user.py                    a class of yours around the robot's SDK
      analysis/                    the PC side, optional
        model.py, precheck.py      the robot model (Pinocchio, Coal): mass, limits, collisions, gravity
        analyze.py                 the checks on a run, the residual cross-check
        report.py, curve.py        the HTML report, curve fit and preview (plotly)
        render.py                  the GIF (MuJoCo offscreen, Pillow)
    examples/                      ur5e_arm.yaml, pace_anymal_in_air/, damiao_arm6/
    tests/
  studio/
    dryrun_adapter.py              the only coupling: the `studio` backend (a studio simulator worker), the robot
                                   link's joint state for the live view, the external-controller entry
```

The rule `dryrun` never imports `studio` is a test: the package's tests run in a venv without robot_studio.

## Dependencies

| install | gives | needs |
|---|---|---|
| `pip install ./dryrun` | the spec, the commands, the run loop, the monitor, the recording, `tcp` and `python` backends | numpy, pyyaml, pydantic |
| `[motorlab]` | the `motorlab` backend | motorlab (built from motor-driver with `MOTORLAB_PYTHON=ON`) |
| `[mujoco]` | the `mujoco` backend, the emulator | mujoco |
| `[analysis]` | `dryrun analyze`, the report, `dryrun curve` | pinocchio, coal (cmeel), plotly |
| `[gif]` | `dryrun gif` | mujoco, pillow |
| `[torch]` | replaying `.pt` recordings | torch |
| Isaac Sim | the `isaac` backend | Isaac Sim's own Python: install the package there |

The robot's computer needs the first line and its backend's extra only. Today the core already uses nothing else:
`sequence.py`, `safety.py`, `waves.py`, `actuator.py`, `hardware.py` import numpy only, `spec.py` adds pydantic and
yaml.

## The workflow

Running and judging are two steps. A run can happen where the robot is, and the analysis where the tools are:

```bash
dryrun run spec.yaml --on mujoco -o runs/sim            # 1. control and collection, in the simulator
dryrun analyze runs/sim                                 # 2. the checks and report.html (PC, [analysis])
dryrun run spec.yaml --on motorlab --after runs/sim -o runs/arm  # 3. the robot, only after a passing step 2
dryrun analyze runs/arm                                 # 4. the robot's run through the same checks
dryrun gif runs/arm                                     # a GIF of any run ([mujoco])
```

- **`run`** only needs the core and one backend. It goes through the run loop, writes the files, and prints what
  the monitor saw. On a robot it checks the gate before it moves anything.
- **`analyze`** reads a run folder. It runs the model checks and the residual cross-check, writes `analysis.json`
  and `report.html`, and sets the verdict per command (`expect`).
- **The gate** for a robot run: a simulator run of the same commands (same hash) whose `analysis.json` passed. Copy
  the folder to the robot's computer, or point `--after` at it. Replaying a robot run in the simulator to compare
  the angles is still `studio dryrun SPEC --compare HWDIR`.

`studio dryrun` does steps 1 and 2 at once, as `dryrun run --analyze` does on a PC with both installed.

## The backend interface

The run loop already talks to a backend through three calls (`sequence.py`). It stays the contract:

```python
class Backend(Protocol):
    def state(self) -> dict      # {"q", "q_enc", "dq", "tau", "extra"...}: the state before this tick
    def apply(self, cmd) -> dict # {"q", "dq", "tau", "kp", "kd"} per joint; extras of this tick ({"stop": True} ends it)
    def damp(self, kd) -> None   # kp = 0, kd: what the robot does when the monitor stops it
    def close(self) -> dict      # what the run adds to result.json (contacts, info)
```

A real robot is a `Driver` (connect, read, command, damp, close) wrapped by `Paced`. `Paced` is today's
`HardwareBackend`:
- the joint map;
- the sign and offset calibration;
- one tick per dt on the wall clock, and the timing record.

Simulators implement `Backend` directly, unpaced. A new robot is one `Driver` class.

### motorlab

- **Connect.** `open_driver_file(motors.json)`; the motor names are matched to the spec's joints (`joint_map`), then
  each motor is enabled and checked.
- **Commands.** One MIT command per motor per tick: `send(i, Command(mode=Impedance, position, velocity, kp, kd,
  torque))`. The feedback of each send is the state for the next tick.
- **Damp.** kp = 0 with kd; on close or error every motor is disabled.
- **Rate.** 6 motors on one adapter at 921600 baud are about 250 Hz (`arm6_demo`'s 4 ms). The spec's `dt` must allow
  it: `dryrun check spec.yaml --on motorlab` measures the round trip before a run.
- **Two safety layers.** motorlab's `SafetyGuard` per motor in the driver, then the run's monitor.

## What robot_studio keeps

- **The `studio` backend.** It runs a plan in a studio simulator worker, as `studio dryrun` does now. The studio's
  venvs (one per simulator) then keep working without installing mujoco into the studio's own.
- **The web app.** As in [dryrun_webui.md](dryrun_webui.md):
  - `dryrun run ...` as a manually started external controller;
  - the run's joint state published on the robot link, for the live view;
  - the report and GIF linked from the run folder.
- **`studio dryrun SPEC`.** It stays as a thin wrapper, `dryrun run --on studio-mujoco --analyze`, so the docs and
  habits keep working.

## Moving there

The files move with `git mv`, so their history follows. Each step keeps the suite green:

1. **The package and its core.** Done:
   - `dryrun/src/dryrun/` holds spec, waves, commands, sequence, safety, actuator, record and backends (base with
     `Paced`, tcp, user);
   - its 14 tests pass in a bare Python 3.10 venv with numpy, PyYAML, pydantic and pytest;
   - a test checks that no module imports `studio` and that the core loads none of mujoco, pinocchio, plotly, torch
     or Pillow;
   - robot_studio imports it from the repository, through `studio/__init__.py` (no install needed, as with the
     workers).

   The plan was: `dryrun/` with `pyproject.toml`; spec, waves, commands, sequence, safety, actuator,
   record, the tcp and python drivers, `Paced`. `studio/dryrun/*` imports from `dryrun`. A test checks that `dryrun`
   imports no `studio`.
2. **In-process simulators.** Done:
   - `dryrun run SPEC --on mujoco | isaac | hardware` and `dryrun emulate SPEC` (`cli.py`, `session.py`);
   - the URDF code moved into the package (`urdf/`: prepare, packages, looks, mujoco, usd, usd_fixes), and the
     backends (`backends/mujoco.py`, `isaac.py`, `emulator.py`); the studio's workers import them from there;
   - `robot.py` reads the joints from the URDF alone, in Pinocchio's order (depth first, children by name, mimic
     joints left out). On 8 robots (ANYmal, GrandTour, UR5e, IRB 1200, CRX-10iA, LR Mate, FR3, KR 6) the joints,
     limits, effort, speed, placeholders and holding torques equal the studio's;
   - holding torques from Pinocchio (with mimic joints) if installed, else MuJoCo's `qfrc_bias`;
   - the link pairs a simulator must not collide come from the URDF: links on one rigid body, or on two bodies
     across one moving joint. Isaac needs them (without, ANYmal's legs did not settle);
   - the caches moved to `~/.cache/dryrun/{urdf,mujoco,isaac}`;
   - the command hash adds the stop only when it differs from the default, so older runs still pass the gate;
   - checked: in a venv with `dryrun[mujoco]` only, the PACE spec runs in 7 s and its arrays equal the studio's
     MuJoCo run; the Isaac run equals the studio's Isaac run; on UR5e the gate refuses a command the simulator has
     not run, then the run on the emulator passes. The package's tests pass in a bare Python 3.10.
3. **The split of run and analysis.** Done:
   - `analysis/` holds the PC side, moved from `studio/dryrun/`: `model.py` (Pinocchio + Coal, with its own small
     Pinocchio wrapper instead of `studio.kinematics`), `precheck.py`, `checks.py` (was `analyze.py`, with `as_sim`
     from `hardware.py`), `report.py`, `render.py`, `curve.py`; and `analyze.py`, new: `Analysis`, the steps of the
     studio's `DryRun` without the simulator, and `Analysis.from_folder`;
   - `dryrun analyze FOLDER` writes `analysis.json` (and `report.html`) from a run's folder: the spec from
     `result.json` (its folder made absolute) or `--spec`; a robot's run (`on: hardware`) goes through `as_sim`;
   - a simulator run also replays the spec reference's targets (`reference.log.npz`), the allowance the torque and
     speed checks need;
   - with `controls: true` and Pinocchio installed, `dryrun run` runs the positive controls too;
   - the gate reads `analysis.json`: a run not analysed does not pass; a studio folder from before keeps its
     findings in `result.json` and still counts;
   - `dryrun gif FOLDER` draws in this process; `dryrun curve fit | preview`; `dryrun run --analyze --gif`;
   - robot_studio: `DryRun` is a subclass of `Analysis` that adds the worker's simulation; `studio dryrun` writes
     `analysis.json` too, and its GIFs are the package's drawn in the MuJoCo worker;
   - checked on `anymal_d_pace_real.yaml` (10 commands with the positive controls, a reference with its replay):
     `dryrun run --on mujoco --analyze` in a venv with `dryrun[mujoco,analysis]` only and `studio dryrun` give the
     same findings, verdicts (10/10), precheck, reference allowance and residuals, and the same arrays. `dryrun
     analyze` of the studio's folder gives its `analysis.json` again.
   - then the report for the decision before the robot: the readiness per command (not / with care / ready) with
     its reasons; risks besides the findings (tracking, drift, the error left at the end, the margins to torque,
     speed and stops, clearance); a risk checklist and the command's make per command; a robot card; the robot
     from three viewpoints in `media/`, played with the charts (a cursor on every chart; hovering a chart moves the
     picture); `dryrun gif --view`; `dryrun export` (csv, json, npz, PACE's .pt) and `studio/dryrun/player.py`,
     which plays an export in the studio's 3D view as an external robot program;
   - the finish defaults to `initial`: after the stop the joints go back to the pose held before the command.
4. **The motorlab backend.** Plus `examples/damiao_arm6/`, the 6-joint arm's spec and motor file. It is tested
   against motor-driver's fake Damiao adapter on a pty, so no motors are needed in CI.
5. **The studio adapter.** `studio dryrun` becomes the wrapper; the old `studio/dryrun` code goes away; the docs
   move to `dryrun/README.md` and `dryrun/docs/`.

## Open points

- **URDF preparation.** Settled in step 2: `prepare.py` moved into the package (`dryrun/urdf/`); the studio imports
  it from there.
- **Python on the robot's computer.** 3.10 or newer is assumed (the code uses `X | Y` types).
- **Real-time.** The loop is Python with a sleep-then-spin wait (p99 2.05 ms at 500 Hz on this PC). On a small ARM
  computer, `dryrun check` should measure it first. A C++ loop is out of scope.
