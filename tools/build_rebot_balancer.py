"""Writes examples/rebot_balancer/model/rebot_balancer.urdf: the reBot B601-RS (examples/rebot_b601_rs, unchanged) with a balancer spring at
the shoulder (docs/urdf-linkage-belt-spring.md, section 4).

    PYTHONPATH=robotnode/src:linkmsg/src python tools/build_rebot_balancer.py

The spring pulls from a post on link1 (the turning base), A from the shoulder's axis, to a point on the upper arm, L from it. It gives
k A L sin(angle between them). K = k A L and the post's direction are fitted (least squares) to the empty arm's shoulder torque over random
poses with the tool in front of the arm, above its base: TIP. The free length is 0: the coil's own length sits behind a small roller."""
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SRC, OUT = ROOT / "examples/rebot_b601_rs/rebot_b601_rs.yaml", ROOT / "examples/rebot_balancer/model/rebot_balancer.urdf"
A, L = 0.060, 0.100   # m: post and arm point, from the shoulder's axis
SIDE = 0.030          # m along the shoulder's axis: beside the upper arm (its shells end at 0.007, the forearm's at 0.017)
POST = 0.15           # kg: the post, pin and roller with the coil (an assumption)
TIP = dict(x=(0.20, 0.65), z=0.0)


def shoulder(n=3000, seed=0):
    """Poses in TIP and the empty arm's holding torque of joint2 there."""
    from robotnode.config import load
    from robotnode.control.kinematics import Kinematics

    c = load(SRC)
    kin, rng, Q = Kinematics(c.robot.urdf, c.robot.joints, c.robot.tip), np.random.default_rng(seed), []
    while len(Q) < n:
        q = rng.uniform(kin.lower, kin.upper)
        q[0] = 0.0
        p = kin.tip_pose(q)[0]
        if TIP["x"][0] < p[0] < TIP["x"][1] and p[2] > TIP["z"]:
            Q.append(q)
    return np.array(Q), np.array([kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))[1] for q in Q])


def main():
    Q, g = shoulder()
    X = np.c_[np.cos(Q[:, 1]), np.sin(Q[:, 1])]
    (c, s), *_ = np.linalg.lstsq(X, g, rcond=None)      # g = K cos(q2 + t)
    K, t = float(np.hypot(c, s)), float(np.arctan2(-s, c))
    left = g - X @ [c, s]
    k = K / (A * L)
    text = (ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf").read_text(encoding="utf8")
    root = ET.fromstring(text)
    j2 = next(j for j in root.findall("joint") if j.get("name") == "joint2")
    o = np.array([float(v) for v in j2.find("origin").get("xyz").split()])
    # link2 at joint2 = q points to (-cos q, 0, sin q) in link1; the post stands where the arm needs no torque: q = 90 deg - t
    d = np.array([-np.sin(t), 0.0, np.cos(t)])
    post = o + [0, SIDE, 0] + A * d
    xyz = lambda v: " ".join(f"{x:.5g}" for x in v)  # noqa: E731
    text = re.sub(r"<robot\b[^>]*>", '<robot name="rebot_balancer">', text, count=1)
    text = text.replace('filename="meshes/', 'filename="../../rebot_b601_rs/model/meshes/')
    y = "1.570796 0 0"
    add = f"""
  <!-- the balancer (tools/build_rebot_balancer.py): post and pins, then the spring itself -->
  <material name="balancer_grey"><color rgba="0.35 0.38 0.42 1"/></material>
  <link name="balancer_post">
    <inertial><origin xyz="{xyz(A / 2 * d)}"/><mass value="{POST}"/><inertia ixx="6e-5" iyy="6e-5" izz="6e-5" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="{xyz(A / 2 * d - [0, .011, 0])}" rpy="0 {-t:.5f} 0"/><geometry><box size="0.022 0.004 {A + .02:.3f}"/></geometry><material name="balancer_grey"/></visual>
    <visual><origin xyz="{xyz(A * d - [0, .002, 0])}" rpy="{y}"/><geometry><cylinder radius="0.006" length="0.022"/></geometry><material name="balancer_grey"/></visual>
  </link>
  <joint name="balancer_post_mount" type="fixed"><parent link="link1"/><child link="balancer_post"/><origin xyz="{xyz(o + [0, SIDE, 0])}"/></joint>
  <link name="balancer_pin">
    <visual><origin xyz="0 0 -0.010" rpy="0 0 0"/><geometry><cylinder radius="0.005" length="0.028"/></geometry><material name="balancer_grey"/></visual>
  </link>
  <joint name="balancer_pin_mount" type="fixed"><parent link="link2"/><child link="balancer_pin"/><origin xyz="{xyz([-L, 0, SIDE])}"/></joint>
  <spring_link name="shoulder" stiffness="{k:.1f}" free_length="0">
    <link1 link="link1" xyz="{xyz(post)}"/>
    <link2 link="link2" xyz="{xyz([-L, 0, SIDE])}"/>
  </spring_link>
</robot>
"""
    assert text.count("</robot>") == 1
    OUT.write_text(text.replace("</robot>", add), encoding="utf8", newline="\n")
    print(json.dumps(dict(K_Nm=round(K, 2), tilt_deg=round(float(np.degrees(t)), 1), k_N_per_m=round(k), pull_max_N=round(k * (A + L)), shoulder_rms_Nm=[round(float(np.sqrt((x ** 2).mean())), 2) for x in (g, left)],
                          shoulder_max_Nm=[round(float(np.abs(x).max()), 2) for x in (g, left)], poses=len(Q))))


if __name__ == "__main__":
    sys.exit(main())
