"""A drive's mass in the model: swap the motor on a joint and the link it sits on is heavier or lighter.

The URDF already has the mass of the drives it was drawn with. The actuator file says what they were (`urdf_drive_mass`, kg per joint) and what
the drives are now (`drive_mass`); the difference is put on the joint's parent link as a point mass at the joint's origin (a motor sits at its
joint: its stator is on the parent). The link's mass, centre of mass and inertia tensor follow (parallel axis). The result is a derived URDF
every backend reads (the studio's kinematics, MuJoCo, Isaac): `RobotConfig.urdf` points at it, `RobotConfig.source_urdf` at the original.

    delta = mass_delta(actuator_dict, n)                      # kg per joint, or None
    path  = derived_urdf(urdf, joint_names, delta)            # a plain URDF under the cache, named by content
"""
from __future__ import annotations

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from robotnode.urdf.prepare import CACHE, prepare


def mass_delta(act: dict, n: int) -> np.ndarray | None:
    """drive_mass - urdf_drive_mass (kg per joint) from an actuator's keys; None when either is missing or nothing differs."""
    dm, um = (act or {}).get("drive_mass"), (act or {}).get("urdf_drive_mass")
    if dm is None or um is None:
        return None
    out = []
    for name, v in (("drive_mass", dm), ("urdf_drive_mass", um)):
        a = np.broadcast_to(np.asarray(v, float), (n,)).copy() if np.ndim(v) == 0 else np.asarray(v, float).reshape(-1)
        if a.size != n or not np.all(np.isfinite(a)) or np.any(a < 0):
            raise ValueError(f"actuator.{name}: {n} masses (kg), none negative")
        out.append(a)
    d = out[0] - out[1]
    return d if np.any(np.abs(d) > 1e-9) else None


def _vec(s: str | None, n: int = 3) -> np.ndarray:
    return np.array([float(x) for x in (s or " ".join(["0"] * n)).split()], float)


def _rot(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _shift(r: np.ndarray) -> np.ndarray:   # the parallel-axis term per unit mass for an offset r
    return float(r @ r) * np.eye(3) - np.outer(r, r)


def add_point_mass(link: ET.Element, dm: float, p: np.ndarray) -> None:
    """dm kg (negative: removed) at p in the link's frame: mass, centre of mass and inertia tensor of the link updated."""
    inertial = link.find("inertial")
    if inertial is None:
        if dm <= 0:
            raise ValueError(f"link {link.get('name')} has no mass to take {-dm:.3g} kg from")
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", xyz=" ".join(f"{x:.9g}" for x in p), rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=f"{dm:.9g}")
        ET.SubElement(inertial, "inertia", ixx="1e-9", iyy="1e-9", izz="1e-9", ixy="0", ixz="0", iyz="0")
        return
    o, me, ie = inertial.find("origin"), inertial.find("mass"), inertial.find("inertia")
    m = float(me.get("value"))
    c = _vec(o.get("xyz") if o is not None else None)
    R = _rot(_vec(o.get("rpy") if o is not None else None))
    g = lambda k: float(ie.get(k, 0.0))  # noqa: E731
    I = R @ np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]]) @ R.T
    m2 = m + dm
    if m2 < 1e-4:
        raise ValueError(f"link {link.get('name')}: {m:.3g} kg, cannot take {-dm:.3g} kg off")
    c2 = (m * c + dm * p) / m2
    I2 = I + m * _shift(c - c2) + dm * _shift(p - c2)
    if dm < 0 and np.min(np.linalg.eigvalsh((I2 + I2.T) / 2)) <= 0:
        # the link cannot have held that much mass at the joint (its inertia is too small for it): the URDF spreads the drive through the link
        # (a lumped CAD mass). Take it off in proportion instead: the mass and the inertia scaled by m2/m, the centre of mass kept
        c2, I2 = c, I * (m2 / m)
    if np.min(np.linalg.eigvalsh((I2 + I2.T) / 2)) <= 0:
        raise ValueError(f"link {link.get('name')}: the inertia after adding {dm:.3g} kg is not physical")
    if o is None:
        o = ET.SubElement(inertial, "origin")
    o.set("xyz", " ".join(f"{x:.9g}" for x in c2))
    o.set("rpy", "0 0 0")
    me.set("value", f"{m2:.9g}")
    for k, (a, b) in {"ixx": (0, 0), "iyy": (1, 1), "izz": (2, 2), "ixy": (0, 1), "ixz": (0, 2), "iyz": (1, 2)}.items():
        ie.set(k, f"{I2[a, b]:.9g}")


def apply_deltas(text: str, joints: list[str], delta) -> str:
    """The URDF text with delta[i] kg put on the parent link of joints[i] at the joint's origin."""
    root = ET.fromstring(text)
    links = {l.get("name"): l for l in root.findall("link")}
    by_joint = {j.get("name"): j for j in root.findall("joint")}
    for name, dm in zip(joints, np.asarray(delta, float)):
        if abs(dm) < 1e-9:
            continue
        j = by_joint.get(name)
        if j is None:
            raise ValueError(f"no joint {name} in the model")
        parent = links.get(j.find("parent").get("link"))
        o = j.find("origin")
        add_point_mass(parent, float(dm), _vec(o.get("xyz") if o is not None else None))
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode")


def derived_urdf(urdf: Path | str, joints: list[str], delta) -> Path:
    """A plain URDF (absolute file references) with the drive masses changed; cached by content."""
    prep = prepare(Path(urdf))
    text = apply_deltas(prep.urdf.read_text(), joints, delta)
    key = hashlib.sha1(json.dumps([str(prep.source), [round(float(x), 9) for x in delta], text]).encode()).hexdigest()[:16]
    folder = CACHE / "drives"
    folder.mkdir(parents=True, exist_ok=True)
    out = folder / f"{prep.source.name.split('.')[0]}_{key}.urdf"
    if not out.exists():
        out.write_text(text)
    return out
