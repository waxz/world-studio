"""Link length is a trade-off: the workspace in which the arm really carries a load, for short to long links (motors, walls and everything else as today).

    PYTHONPATH=robotnode/src:linkmsg/src python tools/payload_workspace.py      -> docs/design-validation/workspace.json

Poses are drawn within the joint limits (the tool above the table). In each cell of reach and height (3 cm) the payload is the median over its poses of the mass moved at the
motors' peak torque at 2 m/s^2. The volume is the cells' turned about the base's axis (joint 1 turns nearly all the way round)."""
import json
import os
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do

H = .03
LENGTHS = [.7, .8, .9, 1.0, 1.1, 1.2, 1.3, 1.4]
LOADS = [0.0, 1.0, 2.0, 3.0, 4.0]


def chunk(a):
    from robotnode import drive_arch as da
    from robotnode.control.kinematics import Kinematics

    d, seed, n = a
    fd, p = tempfile.mkstemp(suffix=".urdf", dir="/dev/shm")
    os.close(fd)
    try:
        kin = Kinematics(do.urdf(d, p), do.JOINTS, do.TIP)
    finally:
        os.unlink(p)
    v = do.drives(d)
    peak, jr = np.array([x["peak"] for x in v]), np.array([x["jref"] for x in v])
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        q = rng.uniform(np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi))
        t = kin.tip_pose(q)[0]
        if t[2] >= 0:
            out.append((np.hypot(t[0], t[1]), t[2], da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, peak)))
    return out


def grid(P):
    P = np.array(P)
    c = (P[:, :2] / H).astype(int)
    cells = {}
    for k, m in zip(map(tuple, c), P[:, 2]):
        cells.setdefault(k, []).append(m)
    return {k: float(np.median(v)) for k, v in cells.items() if len(v) >= 3}


vol = lambda c, w: sum(2 * np.pi * (k[0] + .5) * H * H * H for k, m in c.items() if m >= w)  # noqa: E731

if __name__ == "__main__":
    D = {f"length {x:g}": {**do.BUILT, "lu": x, "lf": x} for x in LENGTHS}
    R = json.loads((do.OUT / "robust.json").read_text())
    D["best on paper"], D["robust"] = R["nominal"]["design"], R["robust"]["design"]
    jobs = [(n, (d, s, 750)) for n, d in D.items() for s in range(16)]
    with ProcessPoolExecutor(28) as ex:
        res = list(ex.map(chunk, [j[1] for j in jobs]))
    out = {}
    for n in D:
        P = [p for (m, _), r in zip(jobs, res) if m == n for p in r]
        c = grid(P)
        out[n] = dict(volume_m3={f"{w:g}": round(vol(c, w), 4) for w in LOADS}, reach=round(max(p[0] for p in P), 3), cells=[[*map(int, k), round(m, 2)] for k, m in c.items()])
        print(n, out[n]["reach"], out[n]["volume_m3"], flush=True)
    (do.OUT / "workspace.json").write_text(json.dumps(dict(cell=H, designs=out)))
