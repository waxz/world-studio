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

This package is the core: numpy, PyYAML and pydantic, and nothing from robot_studio. It runs on a PC or on a robot's
own computer:

```bash
pip install ./dryrun            # in robot_studio's repository; Python 3.10 or newer
```

| module | what |
|---|---|
| `spec.py` | the spec |
| `waves.py`, `commands.py` | command shapes and kinds, and the plan the run loop runs |
| `sequence.py` | the run loop |
| `safety.py` | the safety monitor |
| `actuator.py` | the PD + DC motor model a simulator applies |
| `record.py` | `NAME.npz`, `NAME.log.npz`, the loop's timing |
| `backends/` | real robots: the Driver interface and `Paced` (calibration, joint map, real-time ticks); the TCP and Python drivers |

A robot is a driver with five methods (`backends/base.py`): `connect`, `read`, `command`, `damp`, `close`.
`Paced(driver, joints, dt)` makes it the run loop's backend:

```python
from dryrun import sequence
from dryrun.backends import Paced, TcpDriver

backend = Paced(TcpDriver("192.168.0.10", 5555), joints, dt=0.004)
result = sequence.run(backend, plan, hardware=True)      # plan: commands.plan(...)
```

robot_studio uses this package for its `studio dryrun` command. The studio adds:
- the robot model's checks (Pinocchio, Coal);
- MuJoCo and Isaac Sim in their workers;
- the analysis, the HTML report and the GIFs.

The user guide is [docs/dryrun.md](../docs/dryrun.md). The plan for the rest of the split is in
[docs/dryrun_standalone.md](../docs/dryrun_standalone.md):
- a `dryrun` command;
- simulators in the same process;
- `run` and `analyze` as separate steps;
- the motorlab backend for Damiao motors over USB-CAN.

Tests: `python -m pytest dryrun/tests` with numpy, PyYAML, pydantic and pytest.
