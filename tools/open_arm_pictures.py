"""One picture of each open-source arm for the slides, all with the same camera and at the same scale -> docs/group-meeting/media/open_<name>.png
PYTHONPATH=robotnode/src:linkmsg/src:tools MUJOCO_GL=egl python tools/open_arm_pictures.py <folder with so101/ and ar4/>
Models: reBot (Seeed, see examples), PAROL6 (Source Robotics, CC BY 4.0), OpenArm 2.0 (Enactic, Apache-2.0): in examples/. Not in the project, fetched when needed:
SO-101 (TheRobotStudio/SO-ARM100, Simulation/SO101, Apache-2.0) as so101/so101.urdf + assets/; AR4 mk3 (ycheng517/ar4_ros_driver, annin_ar4_description, MIT) as ar4/ar_macro.xacro + STL."""
import math
import re
import sys
from pathlib import Path

import imageio
import mujoco
import numpy as np
from metric_animations import ROOT, Arm, load

OUT, W, H, SPAN = ROOT / "docs/group-meeting/media", 1200, 900, 1.02          # SPAN: the picture's height in metres


def ar4(folder):
    """The mk3's xacro written out as a plain URDF (its joint limits are not needed for a picture)."""
    t = (folder / "ar_macro.xacro").read_text(encoding="utf-8")
    t = re.sub(r"(?s)<!--.*?-->", "", t)
    L = re.findall(r'(?s)<link name="\$\{tf_prefix\}(\w+)">(.*?)</link>', t)
    J = re.findall(r'(?s)<joint name="\$\{tf_prefix\}(joint_\d)" type="revolute">(.*?)</joint>', t)
    s = '<robot name="ar4">'
    for n, _ in L:
        if (folder / f"{n}.STL").exists():
            s += (f'<link name="{n}"><inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><visual><geometry><mesh filename="{n}.STL"/></geometry>'
                  f'<material name="{n}_m"><color rgba="0.8 0.82 0.84 1"/></material></visual></link>')
    for n, b in J:
        o = re.search(r'<origin rpy="([^"]*)" xyz="([^"]*)"', b)
        x = re.search(r'<axis xyz="([^"]*)"', b)[1]
        rpy, xyz = o[1].replace("${pi}", str(math.pi)), re.sub(r"\$\{[^}]*l6_length[^}]*\}", "0.041", o[2])
        p, c = (re.search(rf'<{k} link="\$\{{tf_prefix\}}(\w+)"', b)[1] for k in ("parent", "child"))
        s += f'<joint name="{n}" type="revolute"><origin rpy="{rpy}" xyz="{xyz}"/><parent link="{p}"/><child link="{c}"/><axis xyz="{x}"/><limit lower="-3.1" upper="3.1" effort="10" velocity="1"/></joint>'
    f = folder / "ar4.urdf"
    f.write_text(s + "</robot>", encoding="utf-8")
    return f


def shot(a, q, at, az):
    m = a.m
    m.geom_rgba[[i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX], 3] = 0
    m.vis.global_.fovy = 12
    a.view(at, SPAN / 2 / math.tan(math.radians(6)), az, -8)
    im = a.draw(q).copy()
    a.r.enable_segmentation_rendering()
    a.r.update_scene(a.d, a.cam)
    g = a.r.render()[:, :, 0].copy()
    a.r.disable_segmentation_rendering()
    im[g <= 0] = 255
    ys, xs = np.nonzero(g > 0)
    return im, (xs.min(), xs.max(), ys.min(), ys.max())


if __name__ == "__main__":
    F = Path(sys.argv[1])
    ex = ROOT / "examples"
    P = {}
    for n, y in (("rebot_rs", "rebot_reference/rebot_reference.yaml"), ("rebot_dm", "rebot_b601_dm/rebot_b601_dm.yaml"), ("parol6", "parol6_stepper/parol6_stepper.yaml")):
        c = load(ex / y).robot
        P[n] = (c.urdf, list(c.joints), c.tip)
    P["openarm"] = (ex / "robots/openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link")
    so = F / "so101/so101.urdf"
    P["so101"] = (so, ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"], "gripper_link" if "gripper_link" in so.read_text(encoding="utf-8") else None)
    P["ar4"] = (ar4(F / "ar4"), [f"joint_{i}" for i in range(1, 7)], "link_6")
    for n, (u, j, tip) in P.items():
        a = Arm(u, j, tip, W, H, motors=n.startswith("rebot"))
        kin, rng = a.kin, np.random.default_rng(1)
        lo, hi = np.maximum(kin.lower, -3), np.minimum(kin.upper, 3)
        T = np.array([kin.tip_pose(rng.uniform(lo, hi))[0] for _ in range(3000)])
        R = np.hypot(T[:, 0], T[:, 1]).max()
        bodies = [b for b in range(1, a.m.nbody)]

        def cost(q):
            a.d.qpos[a.qa] = q
            mujoco.mj_kinematics(a.m, a.d)
            p, t = a.d.xpos[bodies], kin.tip_pose(q)[0]
            side = abs(p[:, 1] - p[0, 1]).max()                                    # in one plane, seen from the side
            return abs(t[0] - .62 * R) + abs(t[2] - .32 * R) + 1.5 * side + .8 * max(0, .75 * R - p[:, 2].max()) + .02 * np.abs(q[3:]).sum()
        if n == "openarm":
            q = np.array([-.5, -.15, 0, 1.1, 0, 0, 0])
        else:
            best = min((rng.uniform(lo, hi) for _ in range(4000)), key=cost)
            for s in np.geomspace(.4, .01, 40):
                for _ in range(40):
                    x = np.clip(best + rng.normal(0, s, len(best)), lo, hi)
                    best = x if cost(x) < cost(best) else best
            q = best
        im, b = shot(a, q, [.2, 0, .3], 100)
        print(n, "reach", round(float(R), 2), "q", np.round(q, 2).tolist(), "box", b, "size m", round((b[1] - b[0]) * SPAN / H, 2), "x", round((b[3] - b[2]) * SPAN / H, 2), flush=True)
        c = np.full((640, 700, 3), 255, np.uint8)                                  # the same window for all: the arm in the middle, its foot on the lower edge
        cut = im[b[2]:b[3] + 1, b[0]:b[1] + 1]
        h, w = min(cut.shape[0], 636), min(cut.shape[1], 696)
        x0, y0 = (700 - w) // 2, 638 - h
        c[y0:y0 + h, x0:x0 + w] = cut[-h:, :w]
        imageio.imwrite(OUT / f"open_{n}.png", c)
