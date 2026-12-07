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
```

## The command

```bash
dryrun run spec.yaml                           # in the spec's simulator: folder dryrun-NAME-SIMULATOR
dryrun run spec.yaml --on mujoco -o runs/sim   # a simulator, a folder
dryrun run spec.yaml --on hardware --after runs/sim   # the robot (spec `hardware`), after a passing simulator run
dryrun emulate spec.yaml --port 5555           # the spec's robot in MuJoCo, real time, behind the TCP protocol
```

Each run writes `NAME.npz`, `NAME.log.npz` and `result.json` per command. `--only NAME` runs one command.

- **The gate.** `--on hardware` first reads the simulator run's `result.json` (`--after`, default
  `dryrun-NAME-SIMULATOR`). Every command must be there with the same hash (the same command, robot, actuator,
  start and stop), completed, with no error and no safety trip. Otherwise nothing moves and the exit code is 2.
  `--force` skips the gate; `--yes` skips the question before the robot moves.
- **Isaac Sim** runs in Isaac's own Python, with the package on its path:

  ```bash
  OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH=dryrun/src ~/.venv-isaac/bin/python -m dryrun run spec.yaml --on isaac
  ```

  The URDF is converted to USD once (NVIDIA's urdf-usd-converter) and cached in `~/.cache/dryrun/isaac/`.
- **No analysis yet.** `result.json` holds the events, the monitor's trips and the timing (`"analysed": false`). The
  model checks, the residual cross-check, the report and the GIF are still robot_studio's (`studio dryrun`).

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

A robot is a driver with five methods (`backends/base.py`): `connect`, `read`, `command`, `damp`, `close`.
`Paced(driver, joints, dt)` makes it the run loop's backend:

```python
from dryrun import sequence
from dryrun.backends import Paced, TcpDriver

backend = Paced(TcpDriver("192.168.0.10", 5555), joints, dt=0.004)
result = sequence.run(backend, plan, hardware=True)      # plan: commands.plan(...)
```

## With robot_studio

robot_studio imports this package from the repository (no install). `studio dryrun` adds:
- the robot model's checks (Pinocchio, Coal);
- the simulators in their own venvs, through the workers;
- the analysis, the HTML report and the GIFs.

The user guide is [docs/dryrun.md](../docs/dryrun.md). The rest of the split is in
[docs/dryrun_standalone.md](../docs/dryrun_standalone.md): `run` and `analyze` as separate steps, then the motorlab
backend for Damiao motors over USB-CAN.

Tests: `python -m pytest dryrun/tests`. With numpy, PyYAML, pydantic and pytest only, the MuJoCo test is skipped.
