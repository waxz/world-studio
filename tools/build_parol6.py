#!/usr/bin/env python3
"""Build the PAROL6 example project from the two Source Robotics repositories.

    python tools/build_parol6.py --src /path/to/parol6        (the folder holding robot_descriptions/ and PAROL6-Desktop-robot-arm/)

The two repositories describe the same arm in two ways, and neither alone is what a strength study needs:

* robot_descriptions (URDF, CC BY 4.0): the joints, the masses, the visual meshes of the links. The meshes are light shells of the
  assembly, several overlapping pieces each (a shaft inside its body): good to look at, not a solid to analyse.
* PAROL6-Desktop-robot-arm (STL): the parts as they are printed, each in the frame of its own print bed, with no place in the arm.

This script puts a printed part where it belongs: it finds the part's two joint axes in its mesh (the circle of the bearing seat and
the circle of the other end), maps them onto the URDF link's two joint axes (180 mm apart), and picks the side and height that match the
URDF mesh best (the mean distance of the better half of the part's points to the URDF surface is reported: under 1 mm when it is right).
The part is then thinned to about 50 000 triangles and written in the link's frame, and a second URDF, parol6_print.urdf, is written
that is the first one with that link's structure mesh replaced by the printed part. Open it in the Design tab: the joints, the pose, the
masses and the printed geometry are all there.

Needs trimesh, numpy, scipy and pyvista (the mesh thinning).
"""
from __future__ import annotations

import argparse
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# the printed parts put in place: the link they belong to, the URDF visual they replace
PARTS = [
    {"name": "upper_arm", "stl": "STL/UPPER_ARM/Upper_arm.STL", "link": "upper_arm_link", "replaces": "upper_arm_structure_visual", "ends": "plate"},
]
URDF = "parol6_flange.urdf"          # the arm with its tool flange (reach 408 mm)
URDF_GRIPPER = "parol6_pneumatic.urdf"  # the arm with the standard pneumatic gripper (TCP 434 mm)
TARGET_TRIS = 50000


def _circfit(P):
    A = np.c_[2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))]
    x = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
    return x[:2], float(np.sqrt(x[2] + x[0] ** 2 + x[1] ** 2))


def plate_ends(m):
    """The two joint axes of a printed plate (the upper arm lies flat, thin along z): the bearing seat is the round hole in its top face,
    the other joint is the centre of the rounded tip at the far end. Returns (centre of the hole, centre of the tip, hole radius, tip
    radius) in the print frame, mm."""
    import trimesh
    from scipy.spatial import ConvexHull

    V = np.asarray(m.vertices, float)
    ztop = V[:, 2].max()
    flat = np.all(np.abs(V[m.faces][:, :, 2] - ztop) < 0.05, axis=1)  # the triangles of the top face
    top = trimesh.Trimesh(V, m.faces[flat], process=False)
    top.remove_unreferenced_vertices()
    loops = [np.asarray(l)[:, :2] for l in top.outline().discrete if len(l) > 12]
    area = lambda L: 0.5 * abs(np.dot(L[:, 0], np.roll(L[:, 1], 1)) - np.dot(L[:, 1], np.roll(L[:, 0], 1)))
    loops.sort(key=area, reverse=True)
    outer, holes = loops[0], loops[1:]
    round_holes = []
    for L in holes:
        c, r = _circfit(L)
        if 8 < r < 40 and np.abs(np.hypot(L[:, 0] - c[0], L[:, 1] - c[1]) - r).max() < 0.4:  # a true circle
            round_holes.append((r, c))
    if not round_holes:
        raise SystemExit("the plate's round bearing seat was not found")
    r_hole, hole = max(round_holes, key=lambda x: x[0])
    far = outer[np.argmax(np.hypot(outer[:, 0] - hole[0], outer[:, 1] - hole[1]))]
    near = outer[np.hypot(outer[:, 0] - far[0], outer[:, 1] - far[1]) < 30]
    tip, r_tip = _circfit(near)
    return hole, tip, float(r_hole), float(r_tip)


def register_plate(m, dst, joint_sep_mm: float = 180.0):
    """The rigid transform (4x4, mm) putting the plate m in the link frame of the URDF mesh dst (mm), and its fit (mm)."""
    from scipy.spatial import cKDTree

    hole, tip, r_hole, r_tip = plate_ends(m)
    d = float(np.hypot(*(hole - tip)))
    if abs(d - joint_sep_mm) > 3.0:
        raise SystemExit(f"the plate's two ends are {d:.1f} mm apart, not the arm's {joint_sep_mm} mm: wrong part")
    tree = cKDTree(dst.sample(60000))
    s = m.sample(8000)
    best = None
    for a, b in ((hole, tip), (tip, hole)):  # which end is the link's own joint (the origin)
        v = b - a
        th = np.arctan2(-1.0, 0.0) - np.arctan2(v[1], v[0])  # the other joint lies along -y in the link frame
        Rz = np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1]])
        for flip in (False, True):
            R = Rz @ (np.diag([1.0, -1.0, -1.0]) if flip else np.eye(3))
            P = (s - np.array([a[0], a[1], 0.0])) @ R.T
            for dz in np.arange(-120, 140, 0.5):
                dd, _ = tree.query(P + [0, 0, dz])
                e = float(np.sort(dd)[: len(dd) // 2].mean())
                if best is None or e < best[0]:
                    best = (e, R, a, dz, flip, a is hole)
    e, R, a, dz, flip, own_is_hole = best
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = -R @ np.array([a[0], a[1], 0.0]) + [0, 0, dz]
    return T, e, dict(own_end="bearing seat" if own_is_hole else "tip", flipped=flip, seat_mm=round(r_hole, 2), tip_mm=round(r_tip, 2), sep_mm=round(d, 2))


def _limit_continuous(path: Path) -> None:
    """The URDF labels the last joint `continuous` (J6 turns 360 degrees); the studio's inverse kinematics wants revolute joints with
    limits: it is made revolute, -180 to 180 degrees. (A change to the supplied model, as the licence asks to be said.)"""
    tree = ET.parse(path)
    for j in tree.getroot().iter("joint"):
        if j.get("type") == "continuous":
            j.set("type", "revolute")
            lim = j.find("limit")
            if lim is None:
                lim = ET.SubElement(j, "limit", effort="300", velocity="3")
            lim.set("lower", "-3.14159")
            lim.set("upper", "3.14159")
    add_world(tree)
    unclash_names(tree)
    set_efforts(tree)
    ET.indent(tree)
    tree.write(path, encoding="utf-8", xml_declaration=True)


# The supplied URDF gives every joint `effort="300"` and `velocity="3"`, placeholders. The drives are in the manual
# (docs.source-robotics.com/PAROL-docs/1.1/03-technical-data: drives-and-ratios, operating-temperatures, specifications):
#   joint: (motor holding torque N m, gearing ratio, hold multiplier of the firmware, python API max speed deg/s)
# The firmware runs a motor at 85 % of its maximum current while moving and at the hold multiplier of that while holding; the
# torque of a stepper follows its current, so (taking the maximum current as the motor's rated one) the arm's peak torque at a joint
# is  holding torque x 0.85 x ratio x efficiency  and its continuous (holding) one  that x the hold multiplier. A stepper's torque
# falls with speed: these are low-speed values. The efficiency of belts and planetary gears is an assumption (0.8).
MOVE_CURRENT, EFFICIENCY = 0.85, 0.8
DRIVES = {"base_joint": (0.65, 6.4, 0.70, 132.0), "shoulder_joint": (0.65, 20.0, 0.80, 70.0), "elbow_joint": (0.45, 18.095, 0.80, 99.0),
          "wrist_1_joint": (0.45, 4.0, 0.80, 141.0), "wrist_2_joint": (0.45, 4.0, 0.80, 141.0), "wrist_3_joint": (0.16, 10.0, 0.88, 152.0)}


def peak_torque(joint: str) -> float:
    ncm, ratio, _, _ = DRIVES[joint]
    return ncm * MOVE_CURRENT * ratio * EFFICIENCY


def rated_torque(joint: str) -> float:
    return peak_torque(joint) * DRIVES[joint][2]


def set_efforts(tree) -> None:
    for j in tree.getroot().findall("joint"):
        lim = j.find("limit")
        if j.get("name") in DRIVES and lim is not None:
            lim.set("effort", f"{peak_torque(j.get('name')):.3f}")
            lim.set("velocity", f"{np.radians(DRIVES[j.get('name')][3]):.3f}")


def unclash_names(tree) -> None:
    """The supplied URDF names base_link's visual `base_link`, the link's own name: the viewer makes a node of each, and the mesh
    replaces the link's frame (every link above it then fails to move). The visual is renamed `base_link_visual`."""
    root = tree.getroot()
    links = {l.get("name") for l in root.findall("link")}
    for l in root.findall("link"):
        for tag in ("visual", "collision"):
            for v in l.findall(tag):
                if v.get("name") in links:
                    v.set("name", v.get("name") + "_" + tag)


def add_world(tree) -> None:
    """The studio's 3D viewer (viser) cannot draw a root link that has a mesh of its own: a massless `world` link, fixed to
    base_link, is made the root. (Another change to the supplied model.)"""
    root = tree.getroot()
    if any(l.get("name") == "world" for l in root.iter("link")):
        return
    child = {j.find("child").get("link") for j in root.findall("joint")}
    base = [l.get("name") for l in root.findall("link") if l.get("name") not in child][0]
    root.insert(0, ET.Element("link", name="world"))
    j = ET.Element("joint", name="world_fixed_joint", type="fixed")
    ET.SubElement(j, "parent", link="world")
    ET.SubElement(j, "child", link=base)
    ET.SubElement(j, "origin", xyz="0 0 0", rpy="0 0 0")
    root.insert(1, j)


def thin(m, tris: int):
    import pyvista as pv
    import trimesh

    p = pv.wrap(m)
    p = p.decimate(max(0.0, 1.0 - tris / len(m.faces)))
    return trimesh.Trimesh(np.asarray(p.points), np.asarray(p.faces).reshape(-1, 4)[:, 1:], process=True)


def main(argv=None) -> int:
    import trimesh

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", required=True, type=Path, help="the folder holding robot_descriptions/ and PAROL6-Desktop-robot-arm/")
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "examples" / "parol6", help="where the project goes")
    a = ap.parse_args(argv)
    desc = a.src / "robot_descriptions" / "urdf" / "parol6_description"
    hw = a.src / "PAROL6-Desktop-robot-arm"
    if not (desc / URDF).is_file() or not hw.is_dir():
        raise SystemExit(f"{a.src}: no robot_descriptions/urdf/parol6_description/{URDF} or PAROL6-Desktop-robot-arm there")
    out = a.out
    mdl = out / "model"
    if mdl.exists():
        shutil.rmtree(mdl)
    (mdl / "print").mkdir(parents=True)
    shutil.copytree(desc / "meshes" / "arm", mdl / "meshes" / "arm")
    shutil.copytree(desc / "meshes" / "flange", mdl / "meshes" / "flange")
    shutil.copytree(desc / "meshes" / "pneumatic", mdl / "meshes" / "pneumatic")
    for f in (URDF, URDF_GRIPPER):
        shutil.copy(desc / f, mdl / f)
        _limit_continuous(mdl / f)
    shutil.copy(a.src / "robot_descriptions" / "ATTRIBUTION.md", mdl / "ATTRIBUTION.md")
    tree = ET.parse(mdl / URDF_GRIPPER)  # (the gripper model, prepared: the printed-part URDF is made from it)
    root = tree.getroot()
    report = []
    for part in PARTS:
        link = next(l for l in root.iter("link") if l.get("name") == part["link"])
        vis = next(v for v in link.findall("visual") if v.get("name") == part["replaces"])
        dst_file = mdl / vis.find("geometry/mesh").get("filename")
        dst = trimesh.load(dst_file, force="mesh", process=False)
        sc = float(vis.find("geometry/mesh").get("scale", "1").split()[0])
        dst.apply_scale(1000 * sc)  # m -> mm
        src = trimesh.load(hw / part["stl"], force="mesh", process=True)
        T, err, info = register_plate(src, dst)
        src.apply_transform(T)
        small = thin(src, TARGET_TRIS)
        small.apply_scale(1e-3)  # mm -> m, the URDF's unit
        fn = f"print/{part['name']}.stl"
        small.export(mdl / fn)
        vis.set("name", part["name"] + "_printed")
        vis.find("geometry/mesh").set("filename", fn)
        vis.find("geometry/mesh").attrib.pop("scale", None)
        vis.find("origin").set("xyz", "0 0 0")
        vis.find("origin").set("rpy", "0 0 0")
        report.append((part["name"], len(src.faces), len(small.faces), err, info))
        print(f"{part['name']}: {len(src.faces)} -> {len(small.faces)} triangles, fit {err:.2f} mm to {part['replaces']}, {info}")
        if err > 1.5:
            print("  WARNING: the fit is poor: check the part and the URDF mesh", file=sys.stderr)
    for j in root.findall("joint"):  # the strength model holds the gripper's jaws still (open): the design check counts every moving joint as the arm's
        if j.get("name", "").endswith("_finger_joint"):
            j.set("type", "fixed")
            for tag in ("axis", "limit", "mimic", "dynamics"):
                for e in j.findall(tag):
                    j.remove(e)
    root.set("name", "parol6_pneumatic_print")
    ET.indent(tree)
    tree.write(mdl / "parol6_print.urdf", encoding="utf-8", xml_declaration=True)
    print(f"wrote {mdl / 'parol6_print.urdf'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
