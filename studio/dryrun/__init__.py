"""Dry-run: try joint commands on a robot hanging in a simulator before they go to the real one, and say what would
go wrong (joint stops, torque limit, speed, self-collision, beyond what the real robot already did).

One YAML spec (spec.py) drives seven steps; `studio dryrun SPEC` runs them all and writes an HTML report:

  1. model.py     the URDF, prepared (xacro, package://) and loaded with Pinocchio + Coal: mass, joints, limits
                  (placeholders flagged), effort and speed, gravity torque and inertia at the start, collision pairs
  2. commands.py  the targets: wave (waves.py: one shape of ramp, sine, chirp and sweep segments, a centre, amplitude
     waves.py     and sign per joint), chirp, PACE's chirp, sine, hold, step, replay of a recording; positive controls
     curve.py     made from the model's limits and efforts; `studio curve` fits a wave to a recording and previews
  3. precheck.py  the targets on the model alone (Pinocchio): beyond limits, too fast, the torque the motion needs
                  (RNEA + armature, damping, friction) against the motor, clearance (Coal)
  4. actuator.py  the actuator: PD on the encoder angle, Isaac Lab's DC-motor torque-speed clip, torque delay (PACE's
                  PaceDCMotor), or Isaac Lab's implicit PD in the solver; armature, damping and friction per joint;
                  or a PACE model file
  5. commands.py  the start: the pose each joint is held at before the command (its first target, zero, per joint, a
                  row of a recording), held against gravity or not; placed there, or a ramp or jump from another pose
  6. run.py       each command in the simulator (studio/workers/dryrun_mujoco.py in the MuJoCo worker, or
                  dryrun_isaac.py in the Isaac worker, Isaac Sim / PhysX; recorded as
     analyze.py   PACE records: the state before each step); checks; Pinocchio's inverse dynamics on the simulated
                  motion against the simulator's torques (a cross-check of the two models)
  7. report.py    one HTML file: tables and plotly charts per joint and command

The run loop (sequence.py: approach, hold, settle, ready, record, finish; safety.py's monitor on every tick) is shared
by the simulators' workers and the real robot (hardware.py: TCP or Python drivers, calibration, pacing; an emulator
in studio/workers/robot_emulator.py). `studio dryrun SPEC --on hardware` runs the spec on the robot after a passing
dry-run; `--compare HWDIR` replays the robot's run in the simulator.

The core (spec, waves, commands, sequence, safety, actuator, the recording and the robot drivers) is the standalone
package `dryrun` in dryrun/ at the top of this repository: numpy, PyYAML and pydantic only, no studio import, so it
runs on a robot's own computer (docs/dryrun_standalone.md). studio/__init__.py puts it on the path. This package adds
the model checks (pinocchio with Coal), the analysis, the report (plotly) and the GIFs; the simulator runs in its
worker (its own venv).
"""
