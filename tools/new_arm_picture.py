"""The strong one of the three new arms (tools/new_arm.py) over the reBot RS (pale blue), as the slides' overlap pictures: same scale and pose, new motor types orange; and where to put the marks.
PYTHONPATH=robotnode/src:linkmsg/src:tools MUJOCO_GL=egl python tools/new_arm_picture.py  ->  docs/group-meeting/media/overlap_new.png, overlap_rebot.png, overlap_new.json"""
import json
import os

import imageio
import mujoco
import numpy as np
from metric_animations import ROOT, Arm

import design_direct as dd
import design_optimize as do

OUT = ROOT / "docs/group-meeting/media"
W, H, D = 1300, 1000, 1.12
NEW = json.load(open(do.OUT / "new_arm.json"))["strong"]["design"]
do.BASE = next((ROOT / "examples/rebot_reference/model").glob("*.urdf"))     # its elbow motor is a part of its own
AT = np.array([.17, 0, .33])


def make(d, name):
    p = do.BASE.with_name(f"_pic_{name}_{os.getpid()}.urdf")
    do.urdf(d, p)
    try:
        return Arm(p, do.JOINTS, do.TIP, W, H)
    finally:
        p.unlink()


A = {n: make(d, n) for n, d in (("rebot", dd.REBOT), ("new", NEW))}
a = A["rebot"]
rng, lo, hi = np.random.default_rng(0), a.kin.lower, a.kin.upper


def cost(q):
    p = a.joints_at(q)
    e, w, t = p[2] - p[1], p[3] - p[2], a.kin.tip_pose(q)[0] - p[3]
    return abs(e[0]) + max(0, -e[2]) * 5 + abs(w[2]) + max(0, -w[0]) * 5 + abs(t[2]) * .6 + max(0, -t[0]) * 3


q = min((np.r_[0, rng.uniform(lo[1:4], hi[1:4]), 0, 0] for _ in range(6000)), key=cost)
for s in np.geomspace(.3, .002, 60):
    for _ in range(25):
        x = q.copy()
        x[1:4] = np.clip(x[1:4] + rng.normal(0, s, 3), lo[1:4], hi[1:4])
        q = x if cost(x) < cost(q) else q
f = H / 2 / np.tan(np.radians(22.5))
px = lambda p: [float(W / 2 + f * (p[0] - AT[0]) / (D + p[1])), float(H / 2 - f * (p[2] - AT[2]) / (D + p[1]))]  # noqa: E731


def shot(x):
    m = x.m
    m.geom_rgba[[i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX], 3] = 0
    x.view(AT, D, 90, 0)
    im = x.draw(q).copy()
    x.r.enable_segmentation_rendering()
    x.r.update_scene(x.d, x.cam)
    g = x.r.render()[:, :, 0].copy()
    x.r.disable_segmentation_rendering()
    return im, g > 0


x = A["new"]
x.d.qpos[x.qa] = q
mujoco.mj_forward(x.m, x.d)
red = [i for i in range(x.m.ngeom) if x.m.geom_type[i] == 7 and x.m.geom_rgba[i][0] > .6 and x.m.geom_rgba[i][1] < .2]
names = {i: mujoco.mj_id2name(x.m, mujoco.mjtObj.mjOBJ_BODY, x.m.geom_bodyid[i]) for i in red}
print({i: (names[i], x.d.geom_xpos[i].round(3).tolist()) for i in red})
J0 = x.joints_at(q)
for i in red:                                                                  # which joint is this motor: the body it hangs on and where (link2 carries two; link6's is the gripper's)
    b, pos = names[i], x.d.geom_xpos[i]
    j = {"link3": 4, "link4": 5, "link5": 6}.get(b) or (0 if b != "link2" else 2 if np.linalg.norm((pos - J0[1])[[0, 2]]) < np.linalg.norm((pos - J0[2])[[0, 2]]) else 3)
    new = j and NEW[f"m{j}"] != dd.REBOT[f"m{j}"]
    print(i, b, "joint", j, "new" if new else "as before")
    if new:
        x.m.geom_rgba[i] = [.93, .56, .05, 1]
G, mg = shot(A["rebot"])
I, mk = shot(x)
lum = G.mean(2, keepdims=True) / 255
ghost = (np.array([120, 165, 225]) * (.55 + .45 * lum)).clip(0, 255) * .6 + 255 * .4
C = np.full_like(I, 255)
C[mg] = ghost[mg]
C[mk] = I[mk]
B = np.full_like(G, 255)
B[mg] = G[mg]
ys, xs = np.nonzero(mg | mk)
y0, y1, x0, x1 = max(ys.min() - 6, 0), ys.max() + 6, max(xs.min() - 6, 0), xs.max() + 6
imageio.imwrite(OUT / "overlap_new.png", C[y0:y1, x0:x1])
imageio.imwrite(OUT / "overlap_rebot.png", B[y0:y1, x0:x1])
J = x.joints_at(q)
meta = dict(crop=[int(v) for v in (x0, y0, x1, y1)], joints=[px(p) for p in J], tip=px(x.kin.tip_pose(q)[0]), motors={str(i): px(x.d.geom_xpos[i]) for i in red}, design=NEW)
(OUT / "overlap_new.json").write_text(json.dumps(meta, indent=1), newline="\n")
print(meta)
