"""The loads a joint's bearings carry: the 6-DOF reaction at each joint, from the simulator's own force/torque API.

`runner.joint_loads: true` (off by default: a sensor per joint costs simulator time) puts a force_torque sensor at each joint of the robot
(config.load: MuJoCo's `torque`/`force` sensors on a site at the child link's frame, Isaac's `get_link_incoming_joint_force`). The wrench there
(F, M in the child link's frame, which is the URDF joint's frame) holds everything the joint transmits: gravity, inertia, the payload, a push.
Along the joint's axis M is the torque the drive (and its friction) gives; the rest is what the bearings and the housing carry:

  overturning moment  |M - (M.a) a|          radial shear  |F - (F.a) a|          axial force  F.a

`bearings:` (the robot config, per joint or `default`) says how the joint is supported:
  span          m   the distance between the two bearings (a straddle layout ~ 0.07, side by side at the output ~ 0.018)
  offset        m   from the joint origin to the middle of the pair, along the axis (default 0: the origin midway between them)
  rated_radial  N   what one bearing may carry (its static rating C0, or what you allow it)
  rated_axial   N   the axial rating of the pair
  rated_moment  N m the pair's rating against overturning (default rated_radial x span: both bearings at their rating, as a couple)

The two bearings' radial loads follow from statics (the shear and the moment about the joint origin shared by the two), not from M / span alone:
R1 + R2 = -F_r and z1 R1 + z2 R2 = a x M_o, with the bearings at z1, z2 = offset +- span / 2 along the axis.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

CHANNELS = ("fx", "fy", "fz", "tx", "ty", "tz")
BEARING_KEYS = ("span", "offset", "rated_radial", "rated_axial", "rated_moment")


def sensor_name(joint: str) -> str:
    return f"jl_{joint}"


def urdf_joints(path: Path | str) -> dict[str, tuple[str, list[float]]]:
    """{joint: (child link, axis)} of the URDF (the axis in the joint's frame, which is the child link's)."""
    out = {}
    for j in ET.parse(str(path)).getroot().iter("joint"):
        c, ax = j.find("child"), j.find("axis")
        axis = [float(x) for x in ax.get("xyz", "1 0 0").split()] if ax is not None else [1.0, 0.0, 0.0]
        if c is not None:
            out[j.get("name")] = (c.get("link"), axis)
    return out


def bearings_of(raw: dict | None, joints: list[str]) -> dict[str, dict]:
    """{joint: its bearing spec} from the config's bearings: (default, then the joint's own). Unknown keys and negative numbers are errors."""
    raw = raw or {}
    if not isinstance(raw, dict):
        raise ValueError("bearings: {default: {...}, <joint>: {span, offset, rated_radial, rated_axial, rated_moment}}")
    unknown = set(raw) - set(joints) - {"default"}
    if unknown:
        raise ValueError(f"bearings: {', '.join(sorted(unknown))}: not a joint of the robot (joints: {', '.join(joints)})")
    out = {}
    for j in joints:
        spec = {**(raw.get("default") or {}), **(raw.get(j) or {})}
        bad = set(spec) - set(BEARING_KEYS)
        if bad:
            raise ValueError(f"bearings.{j}: {', '.join(sorted(bad))}: use {', '.join(BEARING_KEYS)}")
        spec = {k: float(v) for k, v in spec.items()}
        if any(v < 0 for k, v in spec.items() if k != "offset"):
            raise ValueError(f"bearings.{j}: the spans and ratings are positive numbers")
        out[j] = spec
    return out


def split(F, M, axis) -> dict:
    """The wrench at a joint split along its axis: the axial force, the axis torque, the radial shear and the overturning moment."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    F, M = np.asarray(F, float), np.asarray(M, float)
    fa, ta = float(F @ a), float(M @ a)
    return {"axial": fa, "torque": ta, "Fr": F - fa * a, "Mo": M - ta * a, "a": a}


def bearing_loads(F, M, axis, span: float, offset: float = 0.0) -> tuple[float, float]:
    """The radial loads of the two bearings (N), the outer (at +span/2) then the inner (at -span/2), from the joint's wrench."""
    s = split(F, M, axis)
    z1, z2 = offset + span / 2.0, offset - span / 2.0
    X = np.cross(s["a"], s["Mo"])
    S = -s["Fr"]
    R1 = (X - z2 * S) / (z1 - z2)
    R2 = (z1 * S - X) / (z1 - z2)
    return float(np.linalg.norm(R1)), float(np.linalg.norm(R2))


def _share(v, rated):
    return None if not rated else float(v) / rated


class JointLoads:
    """The newest loads of the robot's joints and the largest since reset, from the sensors' values ({name.channel: value}, every frame)."""

    def __init__(self, cfg):
        info = urdf_joints(cfg.robot.urdf)
        self.joints = list(cfg.robot.joints)
        self.axis = {j: info[j][1] for j in self.joints if j in info}
        self.spec = bearings_of(getattr(cfg, "bearings", None), self.joints)
        self.reset()

    def reset(self) -> None:
        self.now: dict[str, dict] = {}
        self.peak: dict[str, dict] = {}

    def rated(self, j: str) -> dict:
        s = self.spec.get(j) or {}
        moment = s.get("rated_moment") or (s["rated_radial"] * s["span"] if s.get("rated_radial") and s.get("span") else None)
        return {"radial": s.get("rated_radial"), "axial": s.get("rated_axial"), "moment": moment, "span": s.get("span"), "offset": s.get("offset", 0.0)}

    def _one(self, j: str, v: dict) -> dict | None:
        try:
            F = [v[f"{sensor_name(j)}.{c}"] for c in CHANNELS[:3]]
            M = [v[f"{sensor_name(j)}.{c}"] for c in CHANNELS[3:]]
        except KeyError:
            return None
        if not all(math.isfinite(x) for x in (*F, *M)) or j not in self.axis:
            return None
        s = split(F, M, self.axis[j])
        sp = self.spec.get(j) or {}
        b = bearing_loads(F, M, self.axis[j], sp["span"], sp.get("offset", 0.0)) if sp.get("span") else (None, None)
        return {"moment": float(np.linalg.norm(s["Mo"])), "shear": float(np.linalg.norm(s["Fr"])), "axial": abs(s["axial"]),
                "torque": abs(s["torque"]), "b1": b[0], "b2": b[1]}

    def update(self, values: dict) -> None:
        for j in self.joints:
            x = self._one(j, values)
            if x is None:
                continue
            self.now[j] = x
            p = self.peak.setdefault(j, dict(x))
            for k, val in x.items():
                if val is not None and (p.get(k) is None or val > p[k]):
                    p[k] = val

    def state(self) -> dict:
        """For the page: per joint the loads now and the peak, the ratings and the shares of them."""
        rows = []
        for j in self.joints:
            r = self.rated(j)
            row = {"joint": j, "rated": r}
            for tag, src in (("now", self.now), ("peak", self.peak)):
                x = src.get(j)
                if x is None:
                    row[tag] = None
                    continue
                bear = max((b for b in (x["b1"], x["b2"]) if b is not None), default=None)
                row[tag] = {**{k: (None if v is None else round(v, 3)) for k, v in x.items()}, "bearing": None if bear is None else round(bear, 3),
                            "share": {"moment": _share(x["moment"], r["moment"]), "bearing": _share(bear, r["radial"]) if bear is not None else None,
                                      "axial": _share(x["axial"], r["axial"])}}
            rows.append(row)
        shares = [(row["peak"]["share"]["moment"] or 0, row["joint"]) for row in rows if row["peak"]]
        return {"joints": rows, "worst": max(shares)[1] if shares and max(shares)[0] > 0 else None}
