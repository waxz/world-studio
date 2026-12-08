"""worldstudio: a light studio for robotnode's robots and their world (docs/architecture.md).

It reads a runner's config (robotnode: the robot's URDF, the world), verifies the model (verify.py: Pinocchio and
Coal, no simulator), shows the robot and the world in the browser (viser), and follows the robot on the data link
(linkmsg on fastmq): the runner's state moves the model; the sliders pose it, or drive the robot.

Inside this repository the sibling packages (linkmsg/, dryrun/, robotnode/) are put on the path when not installed.
"""

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[3]
for _pkg, _src in (("linkmsg", _REPO / "linkmsg" / "src"), ("dryrun", _REPO / "dryrun" / "src"),
                   ("robotnode", _REPO / "robotnode" / "src")):
    try:
        _real = getattr(__import__(_pkg), "__file__", None) is not None  # not the repo's folder as a namespace package
    except ImportError:
        _real = False
    if not _real and _src.is_dir():
        sys.modules.pop(_pkg, None)
        sys.path.insert(0, str(_src))

__version__ = "0.1.0"
