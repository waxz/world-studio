"""The distance between neighbouring joint axes (common normal), and between the joint frames, of the two reBots.  PYTHONPATH=robotnode/src:linkmsg/src python tools/joint_lengths.py"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stop_map as sp  # noqa: E402

for n in ("current arm", "reBot DM"):
    J = sp.arm(n)[0].jacobian(np.zeros(6))
    ax = J[3:].T                                                       # axis directions, base frame, relative to the tool point
    pt = np.cross(ax, J[:3].T)                                         # the axis' nearest point to the tool: v = w x (tip - p) -> p - tip = w x v
    for i in range(5):
        a, b, d = ax[i], ax[i + 1], pt[i + 1] - pt[i]
        c = np.cross(a, b)
        dist = np.linalg.norm(np.cross(d, a)) if np.linalg.norm(c) < 1e-6 else abs(d @ c) / np.linalg.norm(c)
        print(n, f"axis {i + 1} to {i + 2}: {1e3 * dist:.1f} mm", "parallel" if np.linalg.norm(c) < 1e-6 else "not parallel")
