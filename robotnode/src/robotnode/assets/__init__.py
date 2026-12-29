"""The asset library: material-handling equipment and sensors (conveyors, a wheel sorter, a diverter, an elevator, a
chute; IR photo-eyes, laser banners) as assets a world places, each a URDF (its shapes) and an asset.yaml (what a URDF
cannot say: its kind and numbers, its sensors' beams, what it is for).

    world:
      assets:
        - {name: belt_in, asset: belt_conveyor, pos: [1.2, -0.8, 0], rpy: [0, 0, 0], params: {length: 2.0}}
        - {name: eye_1, asset: ir_sensor, pos: [2.9, -0.8, 0]}
        - {name: fixture, asset: my_parts/fixture.urdf, pos: [0.4, 0.6, 0]}   # any URDF of boxes, cylinders, spheres, STL meshes

`asset`: a name of the library (library.py: CATALOG; `params` change its numbers; or a folder of library/), or a URDF file
(relative to the config; an asset.yaml beside it names its sensors). An asset is fixed in the world (its origin at pos, turned by rpy,
rad); its parts collide as the URDF's collision shapes say. The conveyors do not move parcels here: robotnode has no
parcels (the main studio's flow does).

Sensors: a laser banner or an IR photo-eye is a set of beams (shapes.sensor_beams); the runners cast them every state
(MuJoCo mj_ray, Isaac PhysX scene queries) against everything (the robot, the world), and send, with the robot's own
sensors on link.sensors (Signals): an IR sensor `<name>.blocked` (0 or 1) and `<name>.distance` (m to what blocks it,
the beam's length when clear); a laser banner `<name>.count` (beams blocked) and `<name>.b00` ... a beam each.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SENSOR_KINDS = ("ir_sensor", "laser_banner")


@dataclass
class WorldAsset:
    name: str
    asset: str  # a library name, or a URDF file
    pos: np.ndarray
    rpy: np.ndarray
    params: dict = field(default_factory=dict)
    base: Path | None = None  # where a relative URDF path starts (the config's folder)
    group: str = ""  # the automation line (or cell) it belongs to; the studio's Explore groups by it


def _rot(quat) -> np.ndarray:
    w, x, y, z = quat
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _qmul(a, b):
    from robotnode.assets.shapes import _quat_mul

    return [float(v) for v in _quat_mul(a, b)]


def resolve(a: WorldAsset) -> dict:
    """An asset in its own frame: {"kind", "category", "params", "parts": [{"name", "type", "size", "pos", "quat",
    "rgba", "collide", "draw"}], "sensors": [{"kind", "beams": [(start, end)]}]}; one from files that moves or carries
    things has a "model" too (assets/model.py)."""
    from robotnode.assets.library import CATALOG, found, generate, load_urdf_asset, names

    if a.asset in CATALOG:
        return generate(a.asset, a.params)
    if "/" not in a.asset and (own := found().get(a.asset)) is not None:   # (a path is no library name: not looked for there)
        if a.params:
            raise ValueError(f"world.assets {a.name}: {a.asset} is made from files: it has no numbers to change (params)")
        return load_urdf_asset(own["file"])
    f = Path(a.asset).expanduser()
    if not f.is_absolute() and a.base is not None:
        f = a.base / f
    if not f.exists():
        raise ValueError(f"world.assets {a.name}: {a.asset} is neither a library asset ({', '.join(names())}) nor a file")
    return load_urdf_asset(f)


def placed(world) -> list[dict]:
    """The world's assets, in the world: [{"name", "kind", "parts" (world frame), "sensors" (beams in the world),
    "own": resolve()'s}]. What moves stands at its home."""
    from robotnode.world import rpy_quat

    from robotnode.assets.library import CATALOG

    out, files = [], {}   # files: the assets from files, each read once however many times it stands in the world
    for a in getattr(world, "assets", []) or []:
        key = None if a.asset in CATALOG or a.params else (a.asset, str(a.base))
        r = files.get(key) or resolve(a)
        if key is not None:
            files[key] = r
        q0 = [float(v) for v in rpy_quat(a.rpy)]
        R, p0 = _rot(q0), np.asarray(a.pos, float)
        parts = [{**p, "name": f"{a.name}/{p['name']}", "pos": (p0 + R @ np.asarray(p["pos"], float)).tolist(),
                  "quat": _qmul(q0, p["quat"])} for p in r["parts"]]
        sensors = [{**s, "beams": [((p0 + R @ np.asarray(s0, float)).tolist(), (p0 + R @ np.asarray(s1, float)).tolist())
                                                 for s0, s1 in s["beams"]]} for s in r["sensors"]]
        out.append({"name": a.name, "asset": a.asset, "kind": r["kind"], "category": r["category"], "parts": parts,
                    "sensors": sensors, "own": r})
    return out


def sensor_channels(name: str, kind: str, beams: int) -> list[str]:
    if kind == "ir_sensor":
        return [f"{name}.blocked", f"{name}.distance"]
    return [f"{name}.count", *[f"{name}.b{k:02d}" for k in range(beams)]]


def world_sensors(world, assets: list[dict] | None = None) -> list[dict]:
    """The world's beam sensors: [{"name", "kind", "beams": [(start, end)] (world), "channels"}]; an asset with
    several sensors names them <asset>, <asset>_1, ... or, where a sensor has a name of its own, <asset>_<name>. An asset
    that moves things keeps its name for itself: <asset>_0 is its first sensor without one. assets: placed(world), where the caller has it."""
    out = []
    for a in placed(world) if assets is None else assets:
        for k, s in enumerate(a["sensors"]):
            name = (f"{a['name']}_{s['name']}" if s.get("name") else
                    a["name"] if k == 0 and "model" not in a["own"] else f"{a['name']}_{k}")
            out.append({"name": name, "asset": a["name"], "kind": s["kind"], "beams": s["beams"],
                        "channels": sensor_channels(name, s["kind"], len(s["beams"]))})
    return out


def beam_values(kind: str, beams: list, hits: list[float]) -> list[float]:
    """A sensor's values from each beam's hit distance (m; NaN or more than the beam: clear)."""
    lengths = [float(np.linalg.norm(np.subtract(b, a))) for a, b in beams]
    blocked = [bool(np.isfinite(h) and h < L - 1e-6) for h, L in zip(hits, lengths)]
    if kind == "ir_sensor":
        return [1.0 if blocked[0] else 0.0, float(hits[0]) if blocked[0] else lengths[0]]
    return [float(sum(blocked)), *[1.0 if b else 0.0 for b in blocked]]


def asset_from_dict(d: dict, k: int, base: Path | None) -> WorldAsset:
    from robotnode.config import _vec

    where = f"world.assets[{k}]"
    bad = set(d) - {"name", "asset", "pos", "rpy", "params", "group"}
    if bad or not d.get("asset"):
        raise ValueError(f"{where}: asset (a library name or a URDF file), and name, pos, rpy (rad), params, group")
    params = d.get("params") or {}
    if not isinstance(params, dict):
        raise ValueError(f"{where}.params: the asset's numbers by name")
    return WorldAsset(str(d.get("name") or f"{Path(str(d['asset'])).stem}_{k}"), str(d["asset"]),
                      _vec(d.get("pos"), 3, f"{where}.pos", 0.0), _vec(d.get("rpy"), 3, f"{where}.rpy", 0.0),
                      dict(params), base, str(d.get("group") or ""))


def asset_dict(a: WorldAsset) -> dict:
    """As the config writes it."""
    out = {"name": a.name, "asset": a.asset, "pos": [round(float(v), 6) for v in a.pos]}
    if np.any(np.asarray(a.rpy, float) != 0):
        out["rpy"] = [round(float(v), 6) for v in a.rpy]
    if a.params:
        out["params"] = dict(a.params)
    if a.group:
        out["group"] = a.group
    return out
