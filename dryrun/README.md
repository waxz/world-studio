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
dryrun gif runs/robot                                   # NAME.gif per command (MuJoCo, offscreen)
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
    torque limit, speed, self-contact, outside the reference's range), the verdict against `expect`, and the
    Pinocchio cross-check's residual;
  - `report.html` (`--no-report` to skip).

  A command whose spec changed since the run is not analysed. The exit code is 1 when an expectation is not met.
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
