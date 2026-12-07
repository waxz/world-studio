"""Dry-run: try joint commands on a robot hanging in a simulator before they go to the real one, and say what would
go wrong (joint stops, torque limit, speed, self-collision, beyond what the real robot already did).

One YAML spec (spec.py) drives seven steps; `studio dryrun SPEC` runs them all and writes an HTML report:

  1. model.py     the URDF, prepared (xacro, package://) and loaded with Pinocchio + Coal: mass, joints, limits
                  (placeholders flagged), effort and speed, gravity torque and inertia at the start, collision pairs
  2. commands.py  the targets: chirp, PACE's chirp, sine, hold, step, replay of a recording; positive controls made
                  from the model's limits and efforts, each with the problems the checks must find
  3. precheck.py  the targets on the model alone (Pinocchio): beyond limits, too fast, the torque the motion needs
                  (RNEA + armature, damping, friction) against the motor, clearance (Coal)
  4. actuator.py  the actuator: PD on the encoder angle, Isaac Lab's DC-motor torque-speed clip, torque delay (PACE's
                  PaceDCMotor), or Isaac Lab's implicit PD in the solver; armature, damping and friction per joint;
                  or a PACE model file
  5. commands.py  the start: all zero, the URDF's zero, or set per joint; a ramp to the first target, a jump, or placed
  6. run.py       each command in the simulator (studio/workers/dryrun_mujoco.py in the MuJoCo worker, or
                  dryrun_isaac.py in the Isaac worker, Isaac Sim / PhysX; recorded as
     analyze.py   PACE records: the state before each step); checks; Pinocchio's inverse dynamics on the simulated
                  motion against the simulator's torques (a cross-check of the two models)
  7. report.py    one HTML file: tables and plotly charts per joint and command

The simulator runs in its worker (its own venv); this package needs numpy, pinocchio (with Coal), pydantic, PyYAML,
and plotly for the report.
"""
