"""`studio dryrun`: try joint commands on a robot hanging in a simulator before they go to the real one, and say what
would go wrong (joint stops, torque limit, speed, self-collision, beyond what the real robot already did).

The program is the standalone package `dryrun` (dryrun/ at the top of this repository; docs/dryrun_standalone.md):
  - the core: spec, waves, commands, the run loop (sequence.py), the safety monitor, the actuator model, the robot
    drivers, the recording; numpy, PyYAML and pydantic only, so it runs on a robot's own computer;
  - the simulators (backends/mujoco.py, isaac.py) and the emulator (backends/emulator.py);
  - the analysis (analysis/: the model with Pinocchio + Coal, the precheck, the checks and the cross-check, the
    report, the GIFs, the curve tools).
studio/__init__.py puts it on the path. What the studio adds here:
  run.py      DryRun: the run in a studio simulator worker (its own venv) and the analysis at once; the robot run with
              the studio's config (the emulator in the MuJoCo venv); the replay of a robot run in the simulator
  render.py   the GIFs drawn in the MuJoCo worker
"""
