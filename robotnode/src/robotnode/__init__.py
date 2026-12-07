"""robotnode: a robot as nodes on fastmq (docs/architecture.md, step 2).

Three parts, each usable alone:

  link     the data link, on linkmsg: a robot side (writes JointState, reads JointCommand) and a controller side
           (reads JointState, writes JointCommand and RunStatus); joint names mapped; fastmq, or an in-process bus
  control  controller algorithms: kinematics (Pinocchio), inverse kinematics, a planner, the reach controller (move
           the tool between points)
  runner   what plays the robot: a simulator (MuJoCo) now, the real hardware later; it steps, applies the newest
           command, publishes the state

One config file (config.py) for all of them; `python -m robotnode sim|control|local CONFIG`.

Inside this repository the sibling packages (linkmsg/, dryrun/) are put on the path when not installed.
"""

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
for _pkg, _src in (("linkmsg", _REPO / "linkmsg" / "src"), ("dryrun", _REPO / "dryrun" / "src")):
    try:
        __import__(_pkg)
    except ImportError:
        if _src.is_dir():
            sys.path.insert(0, str(_src))

__version__ = "0.1.0"
