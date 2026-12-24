"""The loads a robot puts on one of its links: what a strength study of a CAD part needs.

A link is held by its joint and carries the links beyond it and the payload. For a pose (the joint angles), a joint speed and
acceleration, and a payload, rigid-body dynamics (RNEA, Pinocchio) gives the force and moment every joint transmits. As a free
body the link then has:

  * its own weight and inertia: a body force, rho x (g - a) of its centre of mass,
  * at each joint beyond it, the opposite of the wrench that joint transmits (a force and a moment at the joint's origin),
  * the payload's weight and inertia, if the payload rides on this link,
  * and the wrench its own joint supplies (the reaction a fixed support in the study must reproduce: a check).

Everything is returned in the STEP's axes (mm, N, N m, m/s2) on the assumption that the CAD (STEP) is in the robot's zero pose
with its world axes the URDF's: the part sits where the link is at q = 0. `frame_check` tells how far the link's centre of mass
is from the part's box, so a CAD that does not match the URDF shows up. The loads are expressed in the link's own frame, so
they carry over to the pose by construction.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

G = 9.81


def _model(urdf: Path):
    import pinocchio as pin
    from robotnode.mechanism import read

    if read(urdf):
        raise ValueError(f"{Path(urdf).name} has springs, balancers, coupled motors or closed loops: the link loads here are of the plain "
                         "tree and would miss their forces")
    return pin.buildModelFromUrdf(str(urdf))


def describe(urdf: Path) -> dict:
    """The joints that move (name, limits, the link they carry, their parent) and the links that can be chosen."""
    import pinocchio as pin

    m = _model(urdf)
    joints, bodies = [], {}
    for f in m.frames:
        if f.type == pin.FrameType.BODY:
            bodies[f.name] = int(f.parentJoint)
    for j in range(1, m.njoints):
        if m.nqs[j] not in (1, 2) or m.nvs[j] != 1:
            continue  # (a joint of more than one dof is not a robot's joint)
        iv, iq = int(m.idx_vs[j]), int(m.idx_qs[j])
        lo, hi = float(m.lowerPositionLimit[iq]), float(m.upperPositionLimit[iq])
        joints.append(dict(name=m.names[j], id=j, parent=int(m.parents[j]), lower=lo if abs(lo) < 1e6 else None,
                           upper=hi if abs(hi) < 1e6 else None, effort=float(m.effortLimit[iv]), velocity=float(m.velocityLimit[iv]),
                           prismatic=bool(m.joints[j].shortname().startswith("JointModelP"))))
    links = [dict(name=n, joint=m.names[j], mass=float(m.inertias[j].mass)) for n, j in bodies.items() if j > 0]
    return dict(joints=joints, links=links)


def analyse(urdf: Path, link: str, q: dict | None = None, v: dict | float = 0.0, a: dict | float = 0.0,
            payload: dict | None = None, gravity: float = G, align: dict | None = None) -> dict:
    """The free-body loads of `link` (a body of the URDF) in the pose `q` ({joint name: angle rad or m}), joint velocity `v` and
    acceleration `a` (a number for every joint, or {name: value}), with `payload` {mass, com [x y z in `payload['link']`'s frame], link}."""
    import pinocchio as pin

    base = _model(urdf)
    base.gravity = pin.Motion(np.array([0.0, 0.0, -float(gravity)]), np.zeros(3))
    if not base.existFrame(link):
        raise ValueError(f"the robot has no link {link!r}")
    fl = base.frames[base.getFrameId(link)]
    j = int(fl.parentJoint)
    if j == 0:
        raise ValueError(f"{link} is not carried by a joint: it is the robot's base")
    names = list(base.names)

    def vec(src, nv):
        out = np.zeros(nv)
        for jj in range(1, base.njoints):
            if base.nvs[jj] == 1:
                out[base.idx_vs[jj]] = float(src.get(names[jj], 0.0)) if isinstance(src, dict) else float(src)
        return out

    def qvec(model):
        qq = pin.neutral(model)
        for jj in range(1, model.njoints):
            if model.nvs[jj] != 1:
                continue
            val = float((q or {}).get(names[jj], 0.0))
            iq = int(model.idx_qs[jj])
            if model.nqs[jj] == 2:  # a continuous joint: (cos, sin)
                qq[iq], qq[iq + 1] = np.cos(val), np.sin(val)
            else:
                qq[iq] = val
        return qq

    pl = payload or {}
    pm = float(pl.get("mass", 0.0) or 0.0)
    pj, pcom = j, np.zeros(3)
    if pm > 0:
        plink = str(pl.get("link") or link)
        if not base.existFrame(plink):
            raise ValueError(f"the payload's link {plink!r} is not in the robot")
        pf = base.frames[base.getFrameId(plink)]
        pj = int(pf.parentJoint)
        pcom = pf.placement.act(np.asarray(pl.get("com") or [0, 0, 0], float))  # in the payload joint's frame

    def run(with_payload: bool):
        m = pin.Model(base)
        if with_payload and pm > 0:
            m.appendBodyToJoint(pj, pin.Inertia(pm, pcom, np.zeros((3, 3))), pin.SE3.Identity())
        d = m.createData()
        qq, vv, aa = qvec(m), vec(v, m.nv), vec(a, m.nv)
        tau = pin.rnea(m, d, qq, vv, aa)
        f = [pin.Force(x) for x in d.f]
        net = [pin.Force(x) for x in f]
        for c in range(1, m.njoints):
            p = int(m.parents[c])
            if p > 0:
                net[p] = net[p] - d.liMi[c].act(f[c])
        return m, d, tau, f, net

    m0, d0, tau0, f0, net0 = run(False)
    m1, d1, tau1, f1, net1 = run(True)
    # the zero pose: where the CAD is taken to be
    dz = base.createData()
    pin.forwardKinematics(base, dz, pin.neutral(base))
    Ra, ta = np.eye(3), np.zeros(3)
    if align:  # the CAD's frame against the URDF's: a turn (roll, pitch, yaw in degrees) then a shift (mm)
        r, pch, y = np.radians([float(x) for x in align.get("rpy_deg", [0, 0, 0])])
        Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
        Ry = np.array([[np.cos(pch), 0, np.sin(pch)], [0, 1, 0], [-np.sin(pch), 0, np.cos(pch)]])
        Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
        Ra, ta = Rz @ Ry @ Rx, np.asarray(align.get("xyz_mm", [0, 0, 0]), float) * 1e-3
    R0, p0 = Ra @ dz.oMi[j].rotation, Ra @ dz.oMi[j].translation + ta
    mass = float(m0.inertias[j].mass)
    com_j = np.asarray(m0.inertias[j].lever)
    out = dict(link=link, joint=names[j], mass_kg=mass, origin_mm=(p0 * 1e3).tolist(), com_mm=((R0 @ com_j + p0) * 1e3).tolist())
    # (the link is a free body: the CAD axes are the zero pose's, the loads are the joint frame's, turned into them)
    acc_local = -net0[j].linear / mass if mass > 1e-9 else np.zeros(3)  # g - a of the centre of mass, in the joint frame
    out["body_accel"] = (R0 @ acc_local).tolist()
    fj = f1[j]
    out["reaction"] = dict(force=(R0 @ fj.linear).tolist(), moment=(R0 @ fj.angular).tolist(), at_mm=(p0 * 1e3).tolist())
    kids = []
    for c in range(1, m1.njoints):
        if int(m1.parents[c]) != j or m1.nvs[c] != 1:
            continue
        T = d1.liMi[c]
        fc_local = f1[c]  # the wrench the child's subtree gets from this joint c, in c's frame, about c's origin
        F = T.rotation @ fc_local.linear
        M = T.rotation @ fc_local.angular
        kids.append(dict(joint=names[c], point_mm=((Ra @ dz.oMi[c].translation + ta) * 1e3).tolist(),
                         force=(R0 @ -F).tolist(), moment=(R0 @ -M).tolist()))
    out["children"] = kids
    if pm > 0 and pj == j:  # the payload rides on this very link: what it loads it with is what its inertia and weight come to
        dn = net1[j] - net0[j]
        out["payload"] = dict(mass_kg=pm, point_mm=((R0 @ pcom + p0) * 1e3).tolist(), force=(R0 @ -dn.linear).tolist())
    out["joint_torque"] = {names[jj]: float(tau1[m1.idx_vs[jj]]) for jj in range(1, m1.njoints) if m1.nvs[jj] == 1}
    return out


def frame_check(res: dict, bbox_mm: list) -> dict:
    """How far the link's centre of mass is from the part's box (0 inside): a CAD in another frame than the URDF shows up here."""
    c = np.asarray(res["com_mm"], float)
    lo, hi = np.asarray(bbox_mm[:3], float), np.asarray(bbox_mm[3:], float)
    d = np.maximum(np.maximum(lo - c, c - hi), 0.0)
    return dict(distance_mm=float(np.linalg.norm(d)), part_centre_mm=((lo + hi) / 2).tolist())
