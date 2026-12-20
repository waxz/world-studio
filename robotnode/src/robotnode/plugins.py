"""Your own code in robotnode: a planner for the teleop controller, a joint controller for the simulator runner, named
in the config by a path to a Python file (or a module) and a class:

    controller:
      planners:                                   # more planners, chosen like joint and line (a target's meta.path)
        quintic: plugins/quintic_planner.py:QuinticPlanner
      compliance:                                 # your control laws: more modes beside position, joint, impedance, force
        admittance: plugins/admittance.py:Admittance
    runner:
      joint_controller: plugins/pd_gravity.py:PDGravity    # the torque each physics step (MuJoCo)

A path is taken from the config file's folder; "package.module:Class" imports an installed module. The file is loaded
again when the process starts, so a change is picked up by restarting the controller or the runner.

The interfaces (examples/robots/plugins/ has one of each, the tests use them):

  planner    __init__(cfg, kin)          cfg: robotnode's Config; kin(frame) -> Kinematics (Pinocchio: tip_pose,
                                         jacobian, ik, inverse_dynamics; joints in the config's order)
             start(q, v, a, target)      a new target, from the joints commanded now (angle, speed, acceleration).
                                         target: {"pos": (3,), "R": (3, 3) or None, "frame": str} or {"joints": (n,)}
             step(dt) -> (q, v, a)       the joints commanded next
             done -> bool                at the target, at rest
             message -> str (optional)   said in RunStatus

  law        __init__(cfg, kin)          a control mode of the teleop controller (the Control tab shows a tab for it)
             label, help, params         class attributes: the tab's name, its hint, {setting: {default, unit, help}}
             needs                       "pd": a position setpoint is enough (the law moves q*); "mit" (default): kp, kd and
                                         torque each cycle: the Control tab disables the mode on a drive that cannot
             set(params)                 the settings (numbers named in params); raise ValueError to refuse
             reset()                     the mode starting
             step(t, dt, state, cmd, lam) -> cmd
                                         state: measured q, dq, tau; cmd: what position control sends {q, dq, tau_ff, kp, kd};
                                         lam 0..1, the ramp in. Returns the MIT-style command {q, dq, tau_ff, kp, kd}:
                                         tau = kp (q* - q) + kd (dq* - dq) + tau_ff, the same for a PD drive and an MIT drive
             info (optional)             {"force": [6], "error": [6], "note": str}: shown, plotted and recorded (examples:
                                         examples/robots/plugins/admittance.py, sine_wrench.py)

  joint      __init__(cfg, names)        names: the joints, in the config's order
  controller __call__(t, q, dq, cmd)     the torque (N m, or N) per joint now; q, dq measured (the encoder's angle);
               -> tau                    cmd: the newest command (q, dq, tau_ff, kp, kd per joint; NaN: none) or None.
                                         It is clipped to the effort limits afterwards.
             reset() (optional)          the runner starting
"""

from __future__ import annotations

import importlib
import importlib.util
import sys
from pathlib import Path


def load(spec: str, base: Path | None = None):
    """The class a spec names: "path/to/file.py:Class" (a path from base) or "package.module:Class"."""
    if ":" not in spec:
        raise ValueError(f"{spec}: 'file.py:Class' or 'module:Class'")
    where, _, cls = spec.rpartition(":")
    if where.endswith(".py") or "/" in where or "\\" in where:
        path = Path(where).expanduser()
        if not path.is_absolute() and base is not None:
            path = (Path(base) / path).resolve()
        if not path.exists():
            raise FileNotFoundError(f"{spec}: no file {path}")
        name = f"robotnode_plugin_{path.stem}_{abs(hash(str(path)))}"
        mod_spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(mod_spec)
        sys.modules[name] = module
        mod_spec.loader.exec_module(module)
    else:
        module = importlib.import_module(where)
    try:
        return getattr(module, cls)
    except AttributeError:
        raise ValueError(f"{spec}: {where} has no {cls}") from None
