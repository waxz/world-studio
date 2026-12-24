"""Writes examples/linkage_arm/model/linkage_arm.urdf: a small six-joint arm with a linkage, a belt and a spring, all in one URDF.

    python tools/build_linkage_arm.py

At zero the upper arm stands up (+z) and the forearm points forward (+x). Lengths in m, masses in kg; every number is a design choice of
this example (no real arm). Inertias: solid boxes and cylinders.
  linkage  the elbow motor sits in the turret and turns a crank about the shoulder axis; a rod, parallel to the upper arm, pulls the
           forearm's rear lever. Crank and lever have the same length C, rod and upper arm the same length L1: a parallelogram.
  belt     motor 4 sits on the upper arm at the elbow; its small pulley (R1) drives the large one on the wrist (R2) by a belt along the forearm.
  names    Pinocchio reads a branch's joints in alphabetical order and needs a leader before its follower: a follower's joint name begins
           with its leader's (elbow_joint, elbow_joint_crank).
  spring   a torsion spring between turret and upper arm. With this linkage the shoulder motor's gravity torque is G2 sin(q2) for every
           elbow angle, plus half of the wrist's moment (motor 4 sits on the upper arm: its reaction). k = G2 sin(Q) / Q balances the first
           part at q2 = 0 and at q2 = +-Q.
"""
from math import pi, sin
from pathlib import Path

L1, L2, C, R1, R2 = 0.30, 0.30, 0.08, 0.015, 0.030
YL, YB = 0.05, -0.045  # the linkage's plane and the belt's, beside the arm
Q = 0.8                # rad: the spring balances the shoulder here
M = dict(base=4.0, turret=3.0, upper=0.9, motor4=0.35, crank=0.15, rod=0.12, pulley=0.03, forearm=0.6, wrist=0.45, hand=0.35, tool=0.25)
OUT = Path(__file__).resolve().parents[1] / "examples/linkage_arm/model/linkage_arm.urdf"
COLOR = dict(grey="0.35 0.38 0.42 1", light="0.80 0.82 0.85 1", blue="0.10 0.42 0.75 1", orange="0.90 0.42 0.05 1", green="0.10 0.62 0.40 1", dark="0.12 0.12 0.14 1")

# the shoulder motor's gravity torque / sin(q2): the forearm's side counts as a mass at the elbow (its turning moment goes to motor 3), the rod
# moves with the upper arm plus a part that stays with the crank
G2 = 9.81 * (M["upper"] * L1 / 2 + (M["motor4"] + M["pulley"] + M["forearm"] + M["wrist"] + M["hand"] + M["tool"]) * L1 + M["rod"] * L1 / 2)
K = G2 * sin(Q) / Q


def box(m, s):
    x, y, z = s
    return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12


def cyl(m, r, h, axis):
    a, t = m * r * r / 2, m * (3 * r * r + h * h) / 12
    return tuple(a if k == axis else t for k in "xyz")


def shape(kind, size, xyz, color, rpy="0 0 0"):
    g = f'<box size="{size}"/>' if kind == "box" else f'<cylinder radius="{size[0]}" length="{size[1]}"/>'
    return f'<origin xyz="{xyz}" rpy="{rpy}"/><geometry>{g}</geometry>', f'<material name="{color}"/>'


def link(name, m, com, I, shapes, collide=()):
    out = [f'  <link name="{name}">', f'    <inertial><origin xyz="{com}"/><mass value="{m}"/><inertia ixx="{I[0]:.6g}" iyy="{I[1]:.6g}" izz="{I[2]:.6g}" ixy="0" ixz="0" iyz="0"/></inertial>']
    out += [f"    <visual>{g}{c}</visual>" for g, c in shapes]
    out += [f"    <collision>{shapes[i][0]}</collision>" for i in collide]
    return "\n".join(out + ["  </link>"])


def joint(name, parent, child, xyz, axis, lim=None, extra=""):
    if axis is None:
        return f'  <joint name="{name}" type="fixed"><parent link="{parent}"/><child link="{child}"/><origin xyz="{xyz}"/></joint>'
    lo, hi, eff, vel = lim
    return (f'  <joint name="{name}" type="revolute"><parent link="{parent}"/><child link="{child}"/><origin xyz="{xyz}"/><axis xyz="{axis}"/>\n'
            f'    <limit lower="{lo}" upper="{hi}" effort="{eff}" velocity="{vel}"/>{extra}</joint>')


def transmission(name, motor, j1, j2):
    role = lambda n, r: (f'    <joint name="{n}"><role>{r}</role><hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>'  # noqa: E731
                         f'<mechanicalReduction>1</mechanicalReduction></joint>')
    act = lambda n, r: f'    <actuator name="{n}"><role>{r}</role><mechanicalReduction>1</mechanicalReduction></actuator>'  # noqa: E731
    return "\n".join([f'  <transmission name="{name}">', "    <type>transmission_interface/FourBarLinkageTransmission</type>", role(j1, "joint1"), role(j2, "joint2"),
                      act(motor[0], "actuator1"), act(motor[1], "actuator2"), "  </transmission>"])


def urdf() -> str:
    Y = f"{pi / 2:.6f} 0 0"  # a cylinder along y
    p = ['<?xml version="1.0"?>', "<!-- made by tools/build_linkage_arm.py: change it there. The tags: docs/urdf-linkage-belt-spring.md -->", '<robot name="linkage_arm">']
    p += [f'  <material name="{k}"><color rgba="{v}"/></material>' for k, v in COLOR.items()]
    p += [link("base_link", M["base"], "0 0 0.05", cyl(M["base"], .09, .10, "z"), [shape("cyl", (.09, .10), "0 0 0.05", "grey")], [0]),
          joint("base_joint", "base_link", "turret", "0 0 0.10", "0 0 1", (-3.0, 3.0, 20, 3)),
          link("turret", M["turret"], "0 0 0.06", box(M["turret"], (.10, .10, .12)),
               [shape("cyl", (.075, .06), "0 0 0.03", "light"), shape("box", "0.07 0.05 0.12", "0 0 0.09", "light"), shape("cyl", (.045, .035), "0 -0.05 0.12", "grey", Y), shape("cyl", (.045, .02), f"0 {YL + .02} 0.12", "grey", Y)], [0]),
          "  <!-- the spring: torque -k (q - q0) beside the shoulder motor -->",
          joint("shoulder_joint", "turret", "upper_arm", "0 0 0.12", "0 1 0", (-0.9, 1.3, 40, 3), f'\n    <dynamics damping="0" friction="0" spring_stiffness="{K:.4g}" spring_reference="0"/>'),
          link("upper_arm", M["upper"], f"0 0 {L1 / 2}", box(M["upper"], (.05, .04, L1)), [shape("box", f"0.05 0.04 {L1}", f"0 0 {L1 / 2}", "blue"), shape("cyl", (.034, .012), "0 -0.03 0", "green", Y)], [0]),
          joint("motor4_mount", "upper_arm", "motor4", f"0 -0.075 {L1}", None),
          link("motor4", M["motor4"], "0 0 0", cyl(M["motor4"], .028, .04, "y"), [shape("cyl", (.028, .04), "0 0 0", "grey", Y)]),
          "  <!-- the linkage: turret - crank - rod - forearm. The crank hangs on the upper arm in the tree (same axis as the shoulder), so its angle is the elbow's -->",
          joint("elbow_joint", "upper_arm", "forearm", f"0 0 {L1}", "0 1 0", (-1.1, 1.1, 40, 3)),
          link("forearm", M["forearm"], f"{(L2 - C) / 2} 0 0", box(M["forearm"], (L2 + C, .035, .04)), [shape("box", f"{L2 + C} 0.035 0.04", f"{(L2 - C) / 2} 0 0", "light"), shape("cyl", (.008, .05), f"{-C} {YL / 2} 0", "dark", Y),
               shape("box", f"{L2} 0.008 0.002", f"{L2 / 2} {YB} 0.0225", "dark", f"0 {-(R2 - R1) / L2 * -1:.4f} 0"), shape("box", f"{L2} 0.008 0.002", f"{L2 / 2} {YB} -0.0225", "dark", f"0 {-(R2 - R1) / L2:.4f} 0")], [0]),
          joint("elbow_joint_crank", "upper_arm", "crank", "0 0 0", "0 1 0", (-1.1, 1.1, 40, 3), '<mimic joint="elbow_joint" multiplier="1" offset="0"/>'),
          link("crank", M["crank"], f"{-C / 2} {YL} 0", box(M["crank"], (C, .01, .025)), [shape("box", f"{C + .02} 0.01 0.025", f"{-C / 2} {YL} 0", "orange")]),
          joint("elbow_joint_rod", "crank", "rod", f"{-C} 0 0", "0 1 0", (-1.1, 1.1, 40, 3), '<mimic joint="elbow_joint" multiplier="-1" offset="0"/>'),
          link("rod", M["rod"], f"0 {YL} {L1 / 2}", box(M["rod"], (.012, .008, L1)), [shape("box", f"0.012 0.008 {L1}", f"0 {YL} {L1 / 2}", "orange"), shape("cyl", (.010, .014), f"0 {YL} 0", "dark", Y), shape("cyl", (.010, .014), f"0 {YL} {L1}", "dark", Y)]),
          "  <!-- closes the loop: the rod's end stays at the forearm's lever -->",
          f'  <loop_joint name="rod_pin"><link1 link="rod" xyz="0 {YL} {L1}"/><link2 link="forearm" xyz="{-C} {YL} 0"/></loop_joint>',
          "  <!-- the belt: the small pulley (motor 4's shaft) at the elbow, the large one on the wrist: ratio R2 / R1 -->",
          joint("wrist_pitch_joint", "forearm", "wrist", f"{L2} 0 0", "0 1 0", (-1.9, 1.9, 20, 5)),
          link("wrist", M["wrist"], "0.03 0 0", box(M["wrist"], (.08, .05, .05)), [shape("box", "0.07 0.05 0.05", "0.035 0 0", "blue"), shape("cyl", (R2 - .002, .012), f"0 {YB} 0", "green", Y), shape("box", f"{R2 - .004} 0.014 0.004", f"{R2 / 2} {YB} 0", "light")], [0]),
          joint("wrist_pitch_joint_pulley", "forearm", "pulley", "0 0 0", "0 1 0", (-4, 4, 20, 10), f'<mimic joint="wrist_pitch_joint" multiplier="{R2 / R1:g}" offset="0"/>'),
          link("pulley", M["pulley"], f"0 {YB} 0", cyl(M["pulley"], R1, .012, "y"), [shape("cyl", (R1 + .003, .012), f"0 {YB} 0", "green", Y), shape("box", f"{R1} 0.014 0.004", f"{R1 / 2} {YB} 0", "light")]),
          joint("wrist_yaw_joint", "wrist", "hand", "0.08 0 0", "0 0 1", (-1.8, 1.8, 6, 5)),
          link("hand", M["hand"], "0.02 0 0", box(M["hand"], (.06, .045, .045)), [shape("cyl", (.024, .06), "0 0 0", "grey"), shape("box", "0.05 0.04 0.04", "0.025 0 0", "light")], [1]),
          joint("wrist_roll_joint", "hand", "tool", "0.05 0 0", "1 0 0", (-3.1, 3.1, 6, 5)),
          link("tool", M["tool"], "0.03 0 0", cyl(M["tool"], .025, .06, "x"), [shape("cyl", (.025, .02), "0.01 0 0", "grey", f"0 {pi / 2:.6f} 0"), shape("box", "0.05 0.012 0.03", "0.045 0.018 0", "dark"), shape("box", "0.05 0.012 0.03", "0.045 -0.018 0", "dark")], [0]),
          joint("tcp_joint", "tool", "tcp", "0.07 0 0", None), '  <link name="tcp"/>',
          "  <!-- who turns what: motor 3 (turret) turns shoulder + crank; motor 4 (upper arm) turns elbow + small pulley -->",
          transmission("elbow_linkage", ("motor2", "motor3"), "shoulder_joint", "elbow_joint_crank"), transmission("wrist_belt", ("motor3_", "motor4"), "elbow_joint", "wrist_pitch_joint_pulley"), "</robot>", ""]
    return "\n".join(p)


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(urdf(), encoding="utf8", newline="\n")
    print(f"{OUT.name}: G2 = {G2:.2f} N m, spring k = {K:.2f} N m/rad, belt {R2 / R1:g}:1")
