"""The library: named assets (a kind of shapes.py and its numbers), written as a URDF and an asset.yaml each.

    python -m robotnode.assets list                 the library
    python -m robotnode.assets build [DIR]          every asset written (default robotnode/assets/library/):
                                                    DIR/<name>/<name>.urdf, DIR/<name>/asset.yaml, DIR/index.yaml
    python -m robotnode.assets show NAME [k=v ...]  one asset's numbers, parts and sensors

The URDF: one link (base_link, the asset's origin on the floor; a conveyor's start, travel along +x), its shapes as
the URDF's boxes and cylinders: a visual each that is drawn, a collision each that collides (a roller conveyor's
rollers are drawn, a flat surface under them collides). A URDF has no sensors and no conveyor motion: asset.yaml
keeps the kind, every number, the sensors' beams (the asset's frame) and what it is for.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from robotnode.assets import SENSOR_KINDS, _rot
from robotnode.assets.shapes import EQUIPMENT_DEFAULTS, expand, sensor_beams

CATALOG = {
    # conveyors (travel along +x from the origin; the surface at `height`, 0.75 m)
    "belt_conveyor": {"kind": "belt", "category": "conveyor", "params": {},
                      "description": "a straight belt conveyor, 3 m by 0.6 m, legs and side frames"},
    "roller_conveyor": {"kind": "roller", "category": "conveyor", "params": {},
                        "description": "a straight roller conveyor, 3 m, a roller every 0.1 m"},
    "curved_belt_90": {"kind": "curved_belt", "category": "conveyor", "params": {},
                       "description": "a 90 degree curved belt, radius 1 m (its origin: the circle's centre)"},
    "curved_roller_90": {"kind": "curved_roller", "category": "conveyor", "params": {},
                         "description": "a 90 degree curved roller conveyor, radius 1 m (origin: the circle's centre)"},
    "polygon_belt": {"kind": "polygon_belt", "category": "conveyor", "params": {},
                     "description": "a belt of any outline (a merge wedge, a triangle), travel along travel_deg; outline: x,y corners in m"},
    "pusher_diverter": {"kind": "diverter", "category": "conveyor", "params": {},
                        "description": "a belt section with a paddle pusher across it (pushes to +y)"},
    "wheel_sorter": {"kind": "wheel_sorter", "category": "conveyor", "params": {},
                     "description": "a wheel sorter: pop-up steerable wheels in a deck, 6 rows of 5"},
    "elevator_2_levels": {"kind": "elevator", "category": "equipment", "params": {},
                          "description": "a vertical lift: four masts, a roller carriage, two levels 1 m apart"},
    "chute_bin": {"kind": "chute", "category": "equipment", "params": {},
                  "description": "a bin on the floor with walls (parcels land in it)"},
    "chute_slide": {"kind": "chute", "category": "equipment", "params": {"slide": 0.6},
                    "description": "a bin with a slide from a conveyor's height (0.75 m) down into it (the slide on -x)"},
    "parcel_source": {"kind": "source", "category": "equipment", "params": {},
                      "description": "where parcels appear (robotnode line): an area on a conveyor's start, a parcel every 2 s"},
    # loaded pallet (a depalletizing source) and the devices of a cell
    "pallet_stack": {"kind": "pallet", "category": "equipment", "params": {},
                     "description": "a loaded pallet: boxes in layers, taken by a robot's gripper"},
    "control_panel": {"kind": "control_panel", "category": "device", "params": {},
                      "description": "an operator panel on a post: push buttons (PLC inputs) and lamps (PLC outputs)"},
    "e_stop_station": {"kind": "control_panel", "category": "device",
                       "params": {"style": "estop", "buttons": "estop:red", "leds": "", "height": 1.1},
                       "description": "an emergency-stop station: a yellow box with a red mushroom button (PLC input estop)"},
    "signal_tower": {"kind": "control_panel", "category": "device",
                     "params": {"style": "tower", "buttons": "", "leds": "green:green, amber:amber, red:red", "height": 1.3},
                     "description": "a stack light: green, amber and red lenses, each a PLC output (green, amber, red)"},
    "electrical_cabinet": {"kind": "cabinet", "category": "device", "params": {},
                           "description": "an electrical cabinet, 0.8 x 0.4 x 2 m: two doors, handles, a vent"},
    "safety_fence": {"kind": "safety_fence", "category": "safety", "params": {},
                     "description": "a guard panel, 2 m long and 2 m high: yellow posts, a see-through mesh, a kick plate"},
    "work_table": {"kind": "work_table", "category": "device", "params": {},
                   "description": "a work bench 1.2 x 0.8 m at 0.75 m, with a lower shelf"},
    "vision_camera": {"kind": "vision_camera", "category": "sensor", "params": {},
                      "description": "a vision camera on a stand with an arm, looking down at 1.8 m"},
    # sensors (across a conveyor: the beams along y, the origin under the beams' middle)
    "ir_sensor": {"kind": "ir_sensor", "category": "sensor", "params": {},
                  "description": "an IR photo-eye: an emitter and a reflector on posts, one beam across at 0.85 m"},
    "laser_banner": {"kind": "laser_banner", "category": "sensor", "params": {},
                     "description": "a laser banner (light curtain) beside a conveyor: 16 beams across, 0.8 to 1.1 m"},
    "laser_banner_top": {"kind": "laser_banner", "category": "sensor", "params": {"mount": "top", "beams": 24},
                         "description": "a laser banner looking down over a gap: 24 vertical beams across 0.9 m"},
}
COLOR = (0.55, 0.60, 0.66)  # a part's colour where it has none (a conveyor's frame)


def params_of(name: str, overrides: dict | None = None) -> tuple[str, dict]:
    """(kind, every number) of a library asset, the overrides on top (checked against the kind's)."""
    entry = CATALOG[name]
    kind = entry["kind"]
    p = {**EQUIPMENT_DEFAULTS[kind], **entry["params"]}
    bad = set(overrides or {}) - set(p)
    if bad:
        raise ValueError(f"{name}: no parameter {', '.join(sorted(bad))} (it has {', '.join(sorted(p))})")
    return kind, {**p, **(overrides or {})}


def generate(name: str, overrides: dict | None = None) -> dict:
    """A library asset, its frame: kind, category, params, parts, sensors (resolve()'s form)."""
    kind, p = params_of(name, overrides)
    raw = expand({"type": "generator", "kind": kind, "id": name, "params": p, "color": list(COLOR)})
    parts = [{"name": r["name"].split("/", 1)[1], "type": r["type"], "size": [float(v) for v in r["size"]],
              "pos": [float(v) for v in r["pos"]], "quat": [float(v) for v in r["quat"]], "rgba": list(r["rgba"]),
              "collide": bool(r.get("collide", True)), "draw": bool(r.get("draw", True)),
              **({"group": r["group"]} if r.get("group") else {}), **({"role": r["role"]} if r.get("role") else {}),
              **({"verts": [[float(x), float(y)] for x, y in r["verts"]]} if "verts" in r else {})}   # a prism's outline (its part frame)
             for r in raw if r.get("collide", True) or r.get("draw", True)]
    sensors = [{"kind": kind, "beams": [([float(v) for v in a], [float(v) for v in b]) for a, b in sensor_beams(kind, p)]}] \
        if kind in SENSOR_KINDS else []
    return {"kind": kind, "category": CATALOG[name]["category"], "params": p, "parts": parts, "sensors": sensors}


# ---- URDF ----------------------------------------------------------------------------------------------------------
def _rpy(quat) -> list[float]:
    R = _rot(quat)
    return [math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))), math.atan2(R[1, 0], R[0, 0])]


def _geometry(p: dict) -> str:
    s = p["size"]
    if p["type"] == "box":
        return f'<box size="{s[0]:.6g} {s[1]:.6g} {s[2]:.6g}"/>'
    if p["type"] == "cylinder":
        return f'<cylinder radius="{s[0]:.6g}" length="{s[1]:.6g}"/>'
    if p["type"] == "sphere":
        return f'<sphere radius="{s[0]:.6g}"/>'
    raise ValueError(f"{p['name']}: a {p['type']} has no URDF shape")


def to_urdf(name: str, asset: dict) -> str:
    """The asset's parts as one URDF link (a visual a drawn part, a collision a colliding one)."""
    lines = [f'<?xml version="1.0"?>',
             f'<!-- {name}: {asset["kind"]} from robotnode/assets (written by python -m robotnode.assets build); its '
             f'numbers and sensors: asset.yaml -->',
             f'<robot name="{name}">', '  <link name="base_link">',
             '    <inertial><origin xyz="0 0 0"/><mass value="100"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>']
    for k, p in enumerate(asset["parts"]):
        if p["type"] not in ("box", "cylinder", "sphere"):
            continue
        xyz = " ".join(f"{v:.6g}" for v in p["pos"])
        rpy = " ".join(f"{v:.6g}" for v in _rpy(p["quat"]))
        origin = f'<origin xyz="{xyz}" rpy="{rpy}"/>'
        if p["draw"]:
            rgba = " ".join(f"{v:.3g}" for v in (list(p["rgba"]) + [1.0])[:4])
            lines.append(f'    <visual name="{p["name"]}">{origin}<geometry>{_geometry(p)}</geometry>'
                         f'<material name="c{k}"><color rgba="{rgba}"/></material></visual>')
        if p["collide"]:
            lines.append(f'    <collision name="{p["name"]}">{origin}<geometry>{_geometry(p)}</geometry></collision>')
    lines += ["  </link>", "</robot>", ""]
    return "\n".join(lines)


def _quat_of_rpy(rpy) -> list[float]:
    from robotnode.world import rpy_quat

    return [float(v) for v in rpy_quat(rpy)]


def load_urdf_asset(path: Path) -> dict:
    """A URDF as an asset: every link joined to the root by fixed joints, its boxes, cylinders and spheres (meshes:
    left out, said in "skipped"); visuals drawn, collisions colliding. An asset.yaml beside it adds its sensors."""
    import yaml

    from robotnode.assets import _qmul

    path = Path(path)
    root = ET.parse(path).getroot()
    joints = root.findall("joint")
    moving = [j.get("name") for j in joints if j.get("type") != "fixed"]
    if moving:
        raise ValueError(f"{path.name}: an asset is fixed; joints {', '.join(moving)} move (a robot is a robot config)")
    children = {j.find("child").get("link"): j for j in joints}
    poses: dict[str, tuple[np.ndarray, list]] = {}

    def pose(link: str):
        if link in poses:
            return poses[link]
        j = children.get(link)
        if j is None:
            poses[link] = (np.zeros(3), [1.0, 0.0, 0.0, 0.0])
        else:
            pp, pq = pose(j.find("parent").get("link"))
            o = j.find("origin")
            xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
            q = _quat_of_rpy([float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()])
            poses[link] = (pp + _rot(pq) @ xyz, _qmul(pq, q))
        return poses[link]

    parts, skipped = [], []
    for ln in root.findall("link"):
        lp, lq = pose(ln.get("name"))
        for tag in ("visual", "collision"):
            for k, el in enumerate(ln.findall(tag)):
                g = el.find("geometry")
                shape = g[0] if g is not None and len(g) else None
                if shape is None or shape.tag not in ("box", "cylinder", "sphere"):
                    skipped.append(f"{ln.get('name')} {tag} {shape.tag if shape is not None else '?'}")
                    continue
                size = ([float(v) for v in shape.get("size").split()] if shape.tag == "box" else
                        [float(shape.get("radius")), float(shape.get("length", 0)), 0.0])
                o = el.find("origin")
                xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
                q = _quat_of_rpy([float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()])
                c = el.find("material/color")
                rgba = [float(v) for v in c.get("rgba").split()] if c is not None else [*COLOR, 1.0]
                parts.append({"name": f"{ln.get('name')}_{tag}{k}", "type": shape.tag, "size": size,
                              "pos": (lp + _rot(lq) @ xyz).tolist(), "quat": _qmul(lq, q), "rgba": rgba,
                              "collide": tag == "collision", "draw": tag == "visual"})
    meta = {}
    for f in (path.with_name("asset.yaml"), path.with_suffix(".yaml")):
        if f.exists():
            meta = yaml.safe_load(f.read_text()) or {}
            break
    sensors = [{"kind": s["kind"], "beams": [tuple(b) for b in s["beams"]]} for s in meta.get("sensors") or []
               if s.get("kind") in SENSOR_KINDS]
    return {"kind": meta.get("kind", "urdf"), "category": meta.get("category", "equipment"), "params": meta.get("params", {}),
            "parts": parts, "sensors": sensors, "skipped": skipped}


# ---- the library on disk -----------------------------------------------------------------------------------------
def asset_yaml(name: str, asset: dict) -> dict:
    P = np.array([p["pos"] for p in asset["parts"]]) if asset["parts"] else np.zeros((1, 3))
    return {"name": name, "kind": asset["kind"], "category": asset["category"],
            "description": CATALOG.get(name, {}).get("description", ""), "urdf": f"{name}.urdf",
            "params": {k: (float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else v)
                       for k, v in asset["params"].items()},
            "parts": len(asset["parts"]),
            "extent": {"min": [round(float(v), 3) for v in P.min(0)], "max": [round(float(v), 3) for v in P.max(0)]},
            "sensors": [{"kind": s["kind"], "beams": [[[round(v, 6) for v in a], [round(v, 6) for v in b]] for a, b in s["beams"]]}
                        for s in asset["sensors"]]}


def has_urdf(asset: dict) -> bool:
    """Whether an asset's parts have a URDF form (boxes, cylinders, spheres; not a prism, a polygon slab)."""
    return all(p["type"] in ("box", "cylinder", "sphere") for p in asset["parts"])


def build(out: Path) -> list[Path]:
    """Every library asset with a URDF form written into out (index.yaml lists them all); the files written."""
    import yaml

    out = Path(out)
    written, index = [], []
    for name, entry in CATALOG.items():
        a = generate(name)
        if not has_urdf(a):  # (a polygon belt's slab is a mesh made in code: no URDF form; listed, not written)
            index.append({"name": name, "kind": entry["kind"], "category": entry["category"],
                          "description": entry["description"], "urdf": None, "sensors": len(a["sensors"])})
            continue
        d = out / name
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{name}.urdf").write_text(to_urdf(name, a))
        meta = asset_yaml(name, a)
        (d / "asset.yaml").write_text(f"# {name}: written by python -m robotnode.assets build\n"
                                      + yaml.safe_dump(meta, default_flow_style=None, sort_keys=False, width=110))
        written += [d / f"{name}.urdf", d / "asset.yaml"]
        index.append({"name": name, "kind": entry["kind"], "category": entry["category"],
                      "description": entry["description"], "urdf": f"{name}/{name}.urdf",
                      "sensors": len(a["sensors"])})
    (out / "index.yaml").write_text("# the asset library (robotnode/assets/library.py): python -m robotnode.assets build\n"
                                    + yaml.safe_dump({"assets": index}, sort_keys=False, width=110))
    return written + [out / "index.yaml"]


LIBRARY = Path(__file__).resolve().parent / "library"
