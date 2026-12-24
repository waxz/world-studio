"""The slides' pictures of the elbow motor's place: the reBot B601-RS twice, stretched out, only the elbow motor (red) moved: at the elbow, and on the shoulder's axis with a belt.
PYTHONPATH=robotnode/src:linkmsg/src:tools MUJOCO_GL=egl python tools/motor_place_pictures.py  ->  docs/group-meeting/media/place_elbow.png, place_shoulder.png, place.json
And, without the simulator, why a belt: python tools/motor_place_pictures.py belt  ->  belt_linkage.png"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/group-meeting/media"


def arms():
    import imageio
    import mujoco
    from metric_animations import Arm, load
    from PIL import Image, ImageDraw
    W, H, D = 1600, 900, 1.2
    c = load(ROOT / "examples/rebot_reference/rebot_reference.yaml")
    a = Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip, W, H)
    rng, lo, hi = np.random.default_rng(0), a.kin.lower, a.kin.upper

    def cost(q):
        p = a.joints_at(q)
        e, w, t = p[2] - p[1], p[3] - p[2], a.kin.tip_pose(q)[0] - p[3]
        return abs(e[2]) + 5 * max(0, -e[0]) + abs(w[2]) + 5 * max(0, -w[0]) + .6 * abs(t[2]) + 3 * max(0, -t[0])
    best = min((np.r_[0, rng.uniform(lo[1:4], hi[1:4]), 0, 0] for _ in range(8000)), key=cost)
    for s in np.geomspace(.3, .002, 60):
        for _ in range(25):
            q = best.copy()
            q[1:4] = np.clip(q[1:4] + rng.normal(0, s, 3), lo[1:4], hi[1:4])
            best = q if cost(q) < cost(best) else best
    q, m = best, a.m
    J = a.joints_at(q)
    at = np.array([.36, 0, J[1][2] - .02])
    f = H / 2 / np.tan(np.radians(22.5))
    px = lambda p: np.array([W / 2 + f * (p[0] - at[0]) / (D + p[1]), H / 2 - f * (p[2] - at[2]) / (D + p[1])])  # noqa: E731
    m.geom_rgba[[i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX], 3] = 0
    a.view(at, D, 90, 0)
    a.draw(q)
    red = [i for i in range(m.ngeom) if m.geom_type[i] == 7 and m.geom_rgba[i][0] > .6 and m.geom_rgba[i][1] < .2]
    P = {i: a.d.geom_xpos[i].copy() for i in red}
    print("q", q.round(3), "cost", round(cost(q), 4), {i: (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[i]), p.round(3).tolist()) for i, p in P.items()}, "shoulder", J[1].round(3), "elbow", J[2].round(3))
    el = min(red, key=lambda i: np.linalg.norm((P[i] - J[2])[[0, 2]]))
    for i in red:
        m.geom_rgba[i] = [.82, .13, .2, 1] if i == el else [.62, .65, .69, 1]

    def shot():
        im = a.draw(q)
        a.r.enable_segmentation_rendering()
        a.r.update_scene(a.d, a.cam)
        g = a.r.render()[:, :, 0].copy()
        a.r.disable_segmentation_rendering()
        im = im.copy()
        im[g <= 0] = 255
        return im
    box = (150, 190, 1450, 760)
    meta = dict(box=box)
    imageio.imwrite(OUT / "place_elbow.png", shot()[box[1]:box[3], box[0]:box[2]])
    meta["elbow_motor_at_elbow"] = px(P[el]).tolist()
    b = m.geom_bodyid[el]
    R = a.d.xmat[b].reshape(3, 3)
    new = np.array([J[1][0], min(P[i][1] for i in red) - .012, J[1][2]])                # on the shoulder's axis, on the near side
    m.geom_pos[el] += R.T @ (new - P[el])
    im = Image.fromarray(shot()).resize((2 * W, 2 * H), Image.LANCZOS).convert("RGB")
    s, e = px(np.array([J[1][0], new[1] - .03, J[1][2]])) * 2, px(np.array([J[2][0], new[1] - .03, J[2][2]])) * 2
    r = .030 * f / (D + new[1] - .03) * 2
    d = (e - s) / np.linalg.norm(e - s)
    n = np.array([-d[1], d[0]])
    g = ImageDraw.Draw(im)
    for k in (1, -1):
        g.line([tuple(s + k * n * r), tuple(e + k * n * r)], fill=(31, 95, 191), width=13)
    for c_, fillc in ((s, (31, 95, 191)), (e, (31, 95, 191))):
        g.ellipse([*(c_ - r - 6), *(c_ + r + 6)], outline=fillc, width=13, fill=(255, 255, 255))
        g.ellipse([*(c_ - 9), *(c_ + 9)], fill=fillc)
    im = im.resize((W, H), Image.LANCZOS)
    im.crop(box).save(OUT / "place_shoulder.png")
    meta |= dict(shoulder=px(J[1]).tolist(), elbow=px(J[2]).tolist(), tip=px(a.kin.tip_pose(q)[0]).tolist(), belt=[(s / 2).tolist(), (e / 2).tolist(), float(r / 2)])
    (OUT / "place.json").write_text(json.dumps(meta, indent=1), newline="\n")
    print(meta)


def belt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "Arial", "font.size": 13})
    B, R, K, G = "#1F5FBF", "#B01E2D", "#1A1A1A", "#C3C8CE"
    F = json.load(open(ROOT / "docs/design-validation/elbow_range.json"))["force_n"]
    f = plt.figure(figsize=(6.2, 5.6))
    r = .2
    for i, (name, c) in enumerate((("belt", B), ("linkage", R))):
        a = f.add_axes([.04 + i * .49, .6, .46, .36])
        t = np.radians(60)
        u, v = np.array([np.cos(t), np.sin(t)]), np.array([np.cos(np.radians(75)), np.sin(np.radians(75))])
        a.plot([0, 1], [0, 0], color=G, lw=17, solid_capstyle="round", zorder=1)
        a.plot([1, 1 + .72 * u[0]], [0, .72 * u[1]], color=G, lw=17, solid_capstyle="round", zorder=1)
        if i == 0:
            for s_ in (1, -1):
                a.plot([0, 1], [s_ * r, s_ * r], color=c, lw=3.5, zorder=3)
            for x in (0, 1):
                a.add_patch(plt.Circle((x, 0), r, fc="white", ec=c, lw=3.5, zorder=4))
        else:
            q = 1.6 * r * v
            a.plot([q[0], 1 + q[0]], [q[1], q[1]], color=c, lw=6, zorder=5, solid_capstyle="round")
            for x in (0, 1):
                a.plot([x, x + q[0]], [0, q[1]], color=K, lw=6, zorder=4, solid_capstyle="round")
                a.plot(x + q[0], q[1], "o", color="white", mec=c, mew=3, ms=10, zorder=6)
        for x in (0, 1):
            a.plot(x, 0, "o", color=K, ms=8, zorder=7)
        a.text(.5, -.42, name, color=c, fontweight="bold", ha="center", fontsize=15)
        a.set(xlim=(-.3, 1.55), ylim=(-.45, .85), aspect="equal")
        a.axis("off")
    a = f.add_axes([.14, .115, .83, .41])
    mid, x = 82.5, np.linspace(-6, 171, 400)
    a.axvspan(20, 145, color="#ECEEF1", zorder=0)
    a.text(mid, 3180, "95 % of the tasks: 20° to 145°", ha="center", fontsize=12.5)
    a.plot(x, F["linkage, middle"] / np.cos(np.radians(x - mid)), color=R, lw=3)
    a.plot([-18, 162], [F["belt"]] * 2, color=B, lw=3)
    a.text(mid, 1290, "belt", color=B, fontweight="bold", ha="center", fontsize=14)
    a.text(mid, 380, "linkage", color=R, fontweight="bold", ha="center", fontsize=14)
    a.set(xlim=(-18, 162), ylim=(0, 3600), xticks=[0, 45, 90, 135], yticks=[0, 1000, 2000, 3000], xlabel="elbow angle (degrees), 0 = straight")
    a.set_title("Force in the belt or bar (N)", fontsize=14, fontweight="bold", loc="left")
    a.spines[["top", "right"]].set_visible(False)
    f.savefig(OUT / "belt_linkage.png", dpi=180)


if __name__ == "__main__":
    belt() if "belt" in sys.argv else arms()
