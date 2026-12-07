"""dryrun: joint commands on a robot, simulated or real, the same way, recorded the same way.

One YAML spec (spec.py) says which robot, how its joints are driven, where each command starts, which commands, how
the run stops after each, and the safety limits. The core needs numpy, PyYAML and pydantic only, so it runs on a
robot's own computer:

  spec.py       the spec
  waves.py      command shapes: ramp, sine, chirp, sweep, square, triangle, PRBS, moves
  commands.py   the commands (wave, chirp, sine, hold, step, replay; position, velocity, torque modes) and the plan
                the run loop runs
  sequence.py   the run loop: approach, hold, settle, ready, record, stop, finish, release; one tick per dt
  safety.py     the safety monitor on every tick
  actuator.py   the PD + DC motor model a simulator applies
  record.py     NAME.log.npz (the whole run), NAME.npz (the command alone), the loop's timing
  backends/     real robots: the Driver interface, Paced (calibration, pacing), the TCP and Python drivers

It imports nothing from robot_studio. robot_studio uses it (studio/dryrun: the model checks, the simulator workers,
the report).
"""

__version__ = "0.1.0"
