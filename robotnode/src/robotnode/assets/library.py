"""The library: named assets (a kind of shapes.py and its numbers), written as a URDF and an asset.yaml each.

    python -m robotnode.assets list                 the library
    python -m robotnode.assets build [DIR]          every asset written (default robotnode/assets/library/):
                                                    DIR/<name>/<name>.urdf, DIR/<name>/asset.yaml, DIR/index.yaml
    python -m robotnode.assets show NAME [k=v ...]  one asset's numbers, parts and sensors (or a URDF file's)

A folder put into library/ is an asset of the library too, by its name: <name>/asset.yaml and the URDF it names, with
its meshes (model-crafter's Export Asset writes one from a STEP). Its numbers are fixed: only the generated have params.
Its asset.yaml can say what its joints and surfaces do (assets/model.py): the line then moves them.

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


def found(folder: Path | None = None) -> dict[str, dict]:
    """The library's assets from files: {name: {"kind", "category", "description", "file": its URDF}}: each folder with an
    asset.yaml and the URDF it names that no generator writes."""
    import yaml

    out = {}
    for f in sorted(Path(folder or LIBRARY).glob("*/asset.yaml")):
        name = f.parent.name
        if name in CATALOG:
            continue
        st = f.stat()
        key = (str(f), st.st_mtime_ns, st.st_size)
        if key not in _META:
            try:
                m = yaml.safe_load(f.read_text(encoding="utf-8"))
            except (OSError, yaml.YAMLError):   # (one bad file does not take the others away: it is not listed)
                m = None
            _META[key] = m if isinstance(m, dict) else {}
        m = _META[key]
        urdf = f.parent / str(m.get("urdf") or f"{name}.urdf")
        if m and urdf.is_file():
            out[name] = {"kind": str(m.get("kind") or "equipment"), "category": str(m.get("category") or "equipment"),
                         "description": str(m.get("description") or ""), "file": urdf}
    return out


def names() -> list[str]:
    """Every name of the library: the generated assets, then those from files."""
    return [*CATALOG, *found()]


_META: dict = {}   # found's asset.yaml files, read once a version
_MESH: dict = {}   # load_mesh's, the same


def load_mesh(path: Path, scale=(1.0, 1.0, 1.0)) -> tuple[np.ndarray, np.ndarray]:
    """An STL's points (n, 3), each once, and triangles; read once a version of the file."""
    st = path.stat()
    key = (str(path), st.st_mtime_ns, st.st_size, tuple(scale))
    if key in _MESH:
        return _MESH[key]
    b = path.read_bytes()
    n = int.from_bytes(b[80:84], "little") if len(b) >= 84 else -1
    if len(b) == 84 + 50 * n:
        T = np.frombuffer(b, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)["v"].reshape(-1, 3)
    else:   # (the text form)
        T = np.array([ln.split()[1:4] for ln in b.decode("ascii", "replace").splitlines() if ln.split()[:1] == ["vertex"]], float)
    if len(T) < 12 or len(T) % 3 or not np.isfinite(T).all():
        raise ValueError(f"{path}: not an STL mesh")
    pts, idx = np.unique(T.astype(float), axis=0, return_inverse=True)
    F = idx.reshape(-1, 3)
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    if np.prod(scale) < 0:
        F = F[:, ::-1]
    if len(_MESH) > 2000:
        _MESH.clear()
    _MESH[key] = out = (pts * np.asarray(scale, float), F.astype(np.int64))
    return out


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


def _origin(el) -> tuple[np.ndarray, list]:
    o = el.find("origin") if el is not None else None
    xyz, rpy = (o.get("xyz", "0 0 0"), o.get("rpy", "0 0 0")) if o is not None else ("0 0 0", "0 0 0")
    return np.array([float(v) for v in xyz.split()]), _quat_of_rpy([float(v) for v in rpy.split()])


def _moving_joints(joints, where: str) -> dict[str, dict]:
    """The URDF's joints that move, as assets/model.py reads them (SI)."""
    out = {}
    for j in joints:
        t, name = j.get("type"), j.get("name")
        if t == "fixed":
            continue
        if t not in ("prismatic", "revolute", "continuous"):
            raise ValueError(f"{where}: joint {name} is {t}: an asset's are fixed, prismatic, revolute or continuous")
        lim, a = j.find("limit"), j.find("axis")
        axis = np.array([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()])
        if not np.linalg.norm(axis) > 0:
            raise ValueError(f"{where}: joint {name} has no axis")
        val = lambda k: None if lim is None or lim.get(k) is None else float(lim.get(k))  # noqa: B023,E731
        ends = (None, None) if t == "continuous" else (val("lower") or 0.0, val("upper") or 0.0)
        out[name] = {"type": "slide" if t == "prismatic" else "hinge", "axis": axis / np.linalg.norm(axis), "lower": ends[0],
                     "upper": ends[1], "velocity": val("velocity"), "effort": val("effort")}
    return out


def _sensor(s: dict) -> dict:
    out = {"kind": s["kind"], "beams": [tuple(b) for b in s["beams"]]}
    if s.get("name") is not None:
        out["name"] = str(s["name"])
    if s["kind"] == "laser_banner" and s.get("mount") == "top":  # (hung over the conveyor: it measures the parcels)
        out["mount"] = "top"
    return out


def load_urdf_asset(path: Path) -> dict:
    """A URDF as an asset: its boxes, cylinders, spheres and STL meshes; visuals drawn, collisions colliding (a mesh as its
    convex hull: a hollow shape is several pieces, or boxes). Any other shape is an error: an asset with a part missing
    would let things through. An asset.yaml beside it adds its sensors, and what its joints and surfaces do
    (assets/model.py): then "model" says what moves and carries, and the parts stand with every joint at its home."""
    import yaml

    from robotnode.assets import _qmul
    from robotnode.assets.model import DEFAULT_INERTIA, DEFAULT_MASS, DEG, _name, _num, _rows, read_actuators

    path = Path(path)
    root = ET.parse(path).getroot()
    meta = {}
    for f in (path.with_name("asset.yaml"), path.with_suffix(".yaml")):
        if f.exists():
            meta = yaml.safe_load(f.read_text(encoding="utf-8")) or {}
            break
    joints = root.findall("joint")
    moves = _moving_joints(joints, path.name)
    actuators = read_actuators(meta, moves, path.name)
    drive = {j["name"]: (a, j) for a in actuators for j in a["joints"]}
    above = {j.find("child").get("link"): j for j in joints}
    poses: dict[str, tuple] = {}   # link: (position, quaternion, the moving link it goes with), every joint at its home
    links: list[dict] = []         # the moving ones, parents first

    def pose(link: str):
        if link in poses:
            return poses[link]
        j = above.get(link)
        if j is None:
            poses[link] = (np.zeros(3), [1.0, 0.0, 0.0, 0.0], None)
            return poses[link]
        pp, pq, with_ = pose(j.find("parent").get("link"))
        xyz, q = _origin(j)
        p, q = pp + _rot(pq) @ xyz, _qmul(pq, q)
        if (mv := moves.get(j.get("name"))) is not None:
            a, row = drive[j.get("name")]
            axis, home = mv["axis"], row["home"]
            links.append({"name": link, "parent": with_, "pos": p, "axis": _rot(q) @ axis, "type": mv["type"], "joint": row["name"],
                          **{k: row[k] for k in ("lower", "upper", "home", "speed", "force")}})
            if mv["type"] == "slide":
                p = p + _rot(q) @ axis * home
                links[-1]["pos"] = p
            else:
                h = home * DEG / 2
                q = _qmul(q, [math.cos(h), *(axis * math.sin(h))])
            with_ = link
        poses[link] = (p, q, with_)
        return poses[link]

    names = [ln.get("name") for ln in root.findall("link")]
    # the surfaces: which collisions carry, which way (the asset's frame), how fast
    surfaces, carry, seen = [], {}, set()
    for k, r in enumerate(_rows(meta, "surfaces", {"name", "link", "velocity", "parts", "turns"}, path.name)):
        w = f"{path.name}: surface {r.get('name') or k}"
        if r.get("link") not in names:
            raise ValueError(f"{w}: no link {r.get('link')} in the URDF (it has {', '.join(names)})")
        v = r.get("velocity")
        if not isinstance(v, list) or len(v) != 3 or not np.linalg.norm([_num(x, f"{w}: velocity") for x in v]) > 0:
            raise ValueError(f"{w}: velocity: [x, y, z] m/s in the link's frame, not all 0")
        cols = {c.get("name") or str(n) for n, c in enumerate(root.findall(f"link[@name='{r['link']}']/collision"))}
        parts_ = {str(x) for x in r["parts"]} if isinstance(r.get("parts"), list) else cols
        if not parts_ or parts_ - cols:
            raise ValueError(f"{w}: link {r['link']} has no collision {', '.join(sorted(parts_ - cols))}".rstrip())
        for c in parts_:
            if (r["link"], c) in carry:
                raise ValueError(f"{w}: {r['link']}'s collision {c} is in two surfaces")
            carry[r["link"], c] = k
        _, q, with_ = pose(r["link"])
        speed = float(np.linalg.norm(v))
        surfaces.append({"name": _name(r.get("name", f"surface{k}"), w, seen), "link": with_, "dir": _rot(q) @ np.array(v, float) / speed,
                         "speed": speed, "turns": bool(r.get("turns", False)) and with_ is not None})

    parts, mass = [], {}   # mass: of each moving link, with what is fixed to it: [(kg, centre, inertia about it)], the asset's frame
    for ln in root.findall("link"):
        lp, lq, with_ = pose(ln.get("name"))
        if with_ is not None and (inert := ln.find("inertial")) is not None and inert.find("mass") is not None:
            xyz, q = _origin(inert)
            ii = inert.find("inertia")
            g = (lambda a: float(ii.get(a, 0))) if ii is not None else (lambda a: 0.0)
            R = _rot(lq) @ _rot(q)
            mass.setdefault(with_, []).append((float(inert.find("mass").get("value", 0)), lp + _rot(lq) @ xyz, R @ np.array(
                [[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]]) @ R.T))
        for tag in ("visual", "collision"):
            for k, el in enumerate(ln.findall(tag)):
                g = el.find("geometry")
                shape = g[0] if g is not None and len(g) else None
                where, more = f"{path.name}: {ln.get('name')}'s {tag} {el.get('name') or k}", {}
                if shape is None or shape.tag not in ("box", "cylinder", "sphere", "mesh"):
                    raise ValueError(f"{where} is a {shape.tag if shape is not None else 'shape of no kind'}: an asset's are box, cylinder, sphere or mesh")
                if shape.tag == "mesh":
                    fn = shape.get("filename") or ""
                    if Path(fn).suffix.lower() != ".stl" or "://" in fn or not (path.parent / fn).is_file():
                        raise ValueError(f"{where}: {fn or 'no file'}: a mesh is an STL file, its path from the URDF's folder")
                    more["mesh"] = load_mesh(path.parent / fn, [float(v) for v in (shape.get("scale") or "1 1 1").split()])
                    size = [float(v) for v in np.ptp(more["mesh"][0], axis=0)]
                else:
                    size = ([float(v) for v in shape.get("size").split()] if shape.tag == "box" else
                            [float(shape.get("radius")), float(shape.get("length", 0)), 0.0])
                if with_ is not None:
                    more["group"] = f"link:{with_}"
                if tag == "collision" and (s := carry.get((ln.get("name"), el.get("name") or str(k)))) is not None:
                    more["role"], more["surface"] = "surface", s
                xyz, q = _origin(el)
                c = el.find("material/color")
                rgba = [float(v) for v in c.get("rgba").split()] if c is not None else [*COLOR, 1.0]
                parts.append({"name": f"{ln.get('name')}_{tag}{k}", "type": shape.tag, "size": size,
                              "pos": (lp + _rot(lq) @ xyz).tolist(), "quat": _qmul(lq, q), "rgba": rgba,
                              "collide": tag == "collision", "draw": tag == "visual", **more})
    for l in links:
        rows = [r for r in mass.get(l["name"], []) if r[0] > 0]
        m = l["mass"] = sum(r[0] for r in rows) or DEFAULT_MASS
        c = l["com"] = sum(r[0] * r[1] for r in rows) / m if rows else l["pos"]
        l["inertia"] = (sum(r[2] + r[0] * ((r[1] - c) @ (r[1] - c) * np.eye(3) - np.outer(r[1] - c, r[1] - c)) for r in rows)
                        if rows else DEFAULT_INERTIA * np.eye(3))
    sensors = [_sensor(s) for s in meta.get("sensors") or [] if s.get("kind") in SENSOR_KINDS]
    out = {"kind": meta.get("kind", "urdf"), "category": meta.get("category", "equipment"), "params": meta.get("params", {}),
           "parts": parts, "sensors": sensors}
    if links or surfaces:
        accel = _num(meta.get("accel", 1.0), f"{path.name}: accel")
        if accel <= 0:
            raise ValueError(f"{path.name}: accel: more than 0")
        out["model"] = {"links": links, "actuators": actuators, "surfaces": surfaces, "accel": accel}
    return out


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
