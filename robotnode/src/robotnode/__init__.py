"""robotnode: a robot as nodes on fastmq (docs/architecture.md, step 2).

Three parts, each usable alone:

  link     the data link, on linkmsg: a robot side (writes JointState, reads JointCommand) and a controller side
           (reads JointState, writes JointCommand and RunStatus); joint names mapped; fastmq, or an in-process bus
  control  controller algorithms: kinematics (Pinocchio), inverse kinematics, a planner, the reach controller (move
           the tool between points)
  runner   what plays the robot: a simulator (MuJoCo) now, the real hardware later; it steps, applies the newest
           command, publishes the state

One config file (config.py) for all of them; `python -m robotnode sim|control|local CONFIG`.

It does not need dryrun: the URDF import, the actuator models and the Pinocchio/Coal model it shares with dryrun are
copied here (urdf/, actuator.py, model.py). Inside this repository linkmsg/ is put on the path when not installed.
"""

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
_SRC = _REPO / "linkmsg" / "src"
try:
    _real = getattr(__import__("linkmsg"), "__file__", None) is not None  # not the repo's folder as a namespace package
except ImportError:
    _real = False
if not _real and _SRC.is_dir():
    sys.modules.pop("linkmsg", None)
    sys.path.insert(0, str(_SRC))

__version__ = "0.1.0"
