"""A simplified URDF from a robot's CAD parts: when all there is is a STEP or STL file.

The spec says how the parts group into links and where the joints are:

    {"name": "arm", "links": [
        {"name": "base", "parts": [3, 4, 9], "material": "aluminium 6061-T6", "mass_kg": null},
        {"name": "link1", "parts": [12, 13], "parent": "base", "mass_kg": 1.4,
         "joint": {"name": "joint1", "type": "revolute", "axis": [0, 0, 1], "origin_mm": [0, 0, 120],
                   "lower_deg": -170, "upper_deg": 170, "effort": 40, "velocity": 3.0}}, ...]}

Every link's frame is its joint's: the origin at the joint (the root's at `origin_mm`, default 0), axes those of the CAD, so the
URDF's joint origins are plain differences of positions and its axes are the CAD's. From the meshes of the link's parts:

  * mass: volume x density of the material (or `mass_kg`, which scales the density: a real link is hollow, has motors, covers),
  * centre of mass and the inertia about it (parallel-axis sum of the parts; the part meshes are closed shells from the CAD),
  * visual: the parts merged into one STL in the link's frame,
  * collision: the convex hull of the same (simple, fast, conservative).

Parts of one link overlap or not as the CAD has them; a part belongs to one link only. `build` writes the URDF and the meshes
to a folder and returns a table of what it made and warnings (an open mesh, a mass far from what the parts add up to).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

TYPES = ("revolute", "continuous", "prismatic", "fixed")


def _name(s) -> str:
    import re

    n = re.sub(r"[^\w\-]", "_", str(s or "")).strip("_")
    if not n:
        raise ValueError("every link and joint needs a name")
    return n[:60]


def _unit(v) -> np.ndarray:
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    if a.shape != (3,) or n < 1e-9:
        raise ValueError("a joint axis needs three numbers, not all zero")
    return a / n


def check(spec: dict) -> list[dict]:
    """The links in order (parents first), the spec's mistakes as a ValueError."""
    links = spec.get("links") or []
    if not links:
        raise ValueError("add at least one link")
    names, seen_parts = [], {}
    for L in links:
        n = _name(L.get("name"))
        if n in names:
            raise ValueError(f"two links are called {n}")
        names.append(n)
        for p in L.get("parts") or []:
            if p in seen_parts:
                raise ValueError(f"part {p} is in two links: {seen_parts[p]} and {n}")
            seen_parts[p] = n
        if not (L.get("parts") or []):
            raise ValueError(f"link {n} has no parts: assign the chosen parts to it")
    roots = [L for L in links if not L.get("parent")]
    if len(roots) != 1:
        raise ValueError("exactly one link is the root (the one with no parent): the base")
    by = {_name(L["name"]): L for L in links}
    order, done = [], set()

    def add(L, trail=()):
        n = _name(L["name"])
        if n in done:
            return
        if n in trail:
            raise ValueError("the links' parents form a loop")
        par = L.get("parent")
        if par:
            if _name(par) not in by:
                raise ValueError(f"link {n}: its parent {par} is not a link")
            add(by[_name(par)], trail + (n,))
        done.add(n)
        order.append(L)

    for L in links:
        add(L)
    jn = set()
    for L in order:
        if L.get("parent"):
            j = L.get("joint") or {}
            if j.get("type", "revolute") not in TYPES:
                raise ValueError(f"link {L['name']}: joint type is one of {', '.join(TYPES)}")
            jname = _name(j.get("name") or f"{_name(L['name'])}_joint")
            if jname in jn:
                raise ValueError(f"two joints are called {jname}")
            jn.add(jname)
            if j.get("type", "revolute") != "fixed":
                _unit(j.get("axis"))
            if not j.get("origin_mm") or len(j["origin_mm"]) != 3:
                raise ValueError(f"link {L['name']}: the joint needs its origin (pick its bore in the 3D view, or type it)")
    return order


def _shell(v, f, density: float):
    """A part's mass properties from its triangles (the signed volume under them: it does not need the mesh's vertices to be shared, which
    a CAD tessellation face by face does not give). A shell turned inside out is turned back; one with no volume falls back to its
    convex hull. -> (props dict, mesh, ok)"""
    import trimesh

    v, f = np.asarray(v, float), np.asarray(f, np.int64)
    ok = True
    pr = trimesh.triangles.mass_properties(v[f], density=density, skip_inertia=False)
    if pr["volume"] < 0:  # inside out
        f = f[:, ::-1]
        pr = trimesh.triangles.mass_properties(v[f], density=density, skip_inertia=False)
    if not pr["volume"] > 1e-12:
        ok = False
        hull = trimesh.Trimesh(v, f, process=False).convex_hull
        v, f = np.asarray(hull.vertices), np.asarray(hull.faces)
        pr = trimesh.triangles.mass_properties(v[f], density=density, skip_inertia=False)
    return pr, trimesh.Trimesh(v, f, process=False), ok


def inertial(parts: list[tuple[np.ndarray, np.ndarray]], density: float, mass_kg: float | None):
    """Mass, centre of mass and inertia about it (world axes) of closed parts at `density`; with `mass_kg` the density is scaled so the
    total comes to it. -> (mass, com, I, warnings, merged mesh)"""
    import trimesh

    warn, prs, ms = [], [], []
    for v, f in parts:
        pr, m, ok = _shell(v, f, density)
        if not ok:
            warn.append("a part with no closed volume was replaced by its convex hull")
        prs.append(pr)
        ms.append(m)
    mass = sum(float(p["mass"]) for p in prs)
    if mass <= 0:
        raise ValueError("the parts have no volume")
    com = sum(np.asarray(p["center_mass"]) * float(p["mass"]) for p in prs) / mass
    I = np.zeros((3, 3))
    for p in prs:  # parallel-axis: each part's own inertia, plus its mass at its distance from the link's centre
        d = np.asarray(p["center_mass"]) - com
        I += np.asarray(p["inertia"]) + float(p["mass"]) * ((d @ d) * np.eye(3) - np.outer(d, d))
    scale = 1.0
    if mass_kg:
        scale = float(mass_kg) / mass
        if scale > 5 or scale < 0.05:
            warn.append(f"the mass asked ({mass_kg:g} kg) is {scale:.1f} times what the parts' volume gives at this density ({mass:.2f} kg)")
    merged = trimesh.util.concatenate(ms) if len(ms) > 1 else ms[0]
    return mass * scale, com, I * scale, sorted(set(warn)), merged


def build(spec: dict, meshes, parts_info: list[dict], out: Path, materials: dict) -> dict:
    """Write `out`/<name>.urdf and the meshes; -> {urdf, links: [...], warnings}. `meshes` gives v{id} (metres) and f{id} (triangles)
    per part (an npz); `parts_info` the scan's part records (for the names); `materials` {name: {rho}}."""
    import trimesh

    order = check(spec)
    name = _name(spec.get("name") or "robot")
    out = Path(out)
    for d in ("visual", "collision"):
        (out / "meshes" / d).mkdir(parents=True, exist_ok=True)
    robot = ET.Element("robot", name=name)
    origins, rows, warnings = {}, [], []
    for L in order:
        ln = _name(L["name"])
        j = L.get("joint") or {}
        o = np.asarray(j.get("origin_mm") if L.get("parent") else (spec.get("origin_mm") or [0, 0, 0]), float) * 1e-3
        origins[ln] = o
        ids = [int(i) for i in L["parts"]]
        missing = [i for i in ids if f"v{i}" not in meshes.files]
        if missing:
            raise ValueError(f"link {ln}: part {missing[0]} has no mesh yet (Load all parts first)")
        mat = materials.get(L.get("material") or "") or {}
        rho = float(mat.get("rho") or L.get("density") or 2700.0)
        mass, com, I, warn, merged = inertial([(meshes[f"v{i}"].astype(float), meshes[f"f{i}"]) for i in ids], rho, L.get("mass_kg") or None)
        warnings += [f"{ln}: {w}" for w in warn]
        shift = trimesh.Trimesh(merged.vertices - o, merged.faces, process=False)
        vis = out / "meshes" / "visual" / f"{ln}.stl"
        col = out / "meshes" / "collision" / f"{ln}.stl"
        shift.export(vis)
        hull = shift.convex_hull
        hull.export(col)
        link = ET.SubElement(robot, "link", name=ln)
        inr = ET.SubElement(link, "inertial")
        c = com - o
        ET.SubElement(inr, "origin", xyz=" ".join(f"{x:.6g}" for x in c), rpy="0 0 0")
        ET.SubElement(inr, "mass", value=f"{mass:.6g}")
        ET.SubElement(inr, "inertia", ixx=f"{I[0, 0]:.6g}", ixy=f"{I[0, 1]:.6g}", ixz=f"{I[0, 2]:.6g}", iyy=f"{I[1, 1]:.6g}", iyz=f"{I[1, 2]:.6g}", izz=f"{I[2, 2]:.6g}")
        for tag, p in (("visual", vis), ("collision", col)):
            e = ET.SubElement(link, tag)
            ET.SubElement(e, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(e, "geometry"), "mesh", filename=f"meshes/{tag}/{p.name}")
        rows.append(dict(link=ln, parts=len(ids), mass_kg=round(mass, 4), com_mm=[round(float(x) * 1e3, 2) for x in c],
                         inertia_diag=[float(f"{I[k, k]:.4g}") for k in range(3)], visual_tris=int(len(shift.faces)),
                         collision_tris=int(len(hull.faces)), density=rho, joint=(j.get("name") if L.get("parent") else None)))
    for L in order:
        if not L.get("parent"):
            continue
        j = L.get("joint") or {}
        ln, pn = _name(L["name"]), _name(L["parent"])
        typ = j.get("type", "revolute")
        je = ET.SubElement(robot, "joint", name=_name(j.get("name") or f"{ln}_joint"), type=typ)
        ET.SubElement(je, "parent", link=pn)
        ET.SubElement(je, "child", link=ln)
        ET.SubElement(je, "origin", xyz=" ".join(f"{x:.6g}" for x in origins[ln] - origins[pn]), rpy="0 0 0")
        if typ != "fixed":
            ET.SubElement(je, "axis", xyz=" ".join(f"{x:.6g}" for x in _unit(j["axis"])))
        if typ in ("revolute", "prismatic"):
            k = math.pi / 180 if typ == "revolute" else 1e-3  # degrees, or millimetres
            lo, hi = float(j.get("lower", j.get("lower_deg", -180))) * k, float(j.get("upper", j.get("upper_deg", 180))) * k
            if lo >= hi:
                raise ValueError(f"joint {je.get('name')}: the lower limit must be below the upper")
            ET.SubElement(je, "limit", lower=f"{lo:.6g}", upper=f"{hi:.6g}", effort=f"{float(j.get('effort', 100)):.6g}", velocity=f"{float(j.get('velocity', 3.0)):.6g}")
        elif typ == "continuous":
            ET.SubElement(je, "limit", effort=f"{float(j.get('effort', 100)):.6g}", velocity=f"{float(j.get('velocity', 3.0)):.6g}")
    ET.indent(robot)
    urdf = out / f"{name}.urdf"
    urdf.write_text('<?xml version="1.0"?>\n' + ET.tostring(robot, encoding="unicode") + "\n", encoding="utf-8")
    return dict(urdf=str(urdf), links=rows, warnings=warnings, total_mass_kg=round(sum(r["mass_kg"] for r in rows), 4))
