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
    from the CAD's own triangles (exact for closed parts),
  * centre of mass and the inertia about it (parallel-axis sum of the parts; the part meshes are closed shells from the CAD),
  * visual: the parts merged into one binary STL in the link's frame, its vertices welded (a CAD tessellation repeats every
    vertex on each face it touches) and reduced to at most `visual_max_tris` triangles (default VISUAL_MAX_TRIS; 0: as the CAD has it),
  * collision, by `collision` (the spec's, or build()'s argument):
      "parts"      (default) a convex hull per CAD part, parts smaller than SMALL_PART of the link's size left out (screws, washers:
                   inside the parts they hold); over MAX_HULLS pieces, the link is decomposed instead
      "hull"       one convex hull of the link (the fastest, but it fills every concave gap: a fork's slot, the inside of an L)
      "decompose"  V-HACD convex decomposition of the link's welded mesh (vhacdx), at most MAX_HULLS pieces
    Each piece is an STL of its own and a <collision> of its own. A simulator collides each mesh as its convex hull anyway (MuJoCo,
    PhysX, Coal), so one hull per link there is what the simulator sees: per-part pieces follow the link's real shape.

Parts of one link overlap or not as the CAD has them; a part belongs to one link only. `build` writes the URDF and the meshes
to a folder and returns a table of what it made and warnings (an open mesh, a mass far from what the parts add up to).

From a STEP file, without the studio:

    python -m worldstudio.step_parts scan ARM.step CAD/                 the parts' list: CAD/parts.json (their ids and names)
    python -m worldstudio.step_parts mesh ARM.step CAD/ --ids 0,1,2,...  their meshes: CAD/meshes.npz
    python -m worldstudio.urdf_builder SPEC.json CAD/ OUT/ [--collision parts|hull|decompose] [--visual-max-tris N]
                                                                         OUT/<name>.urdf, OUT/meshes/{visual,collision}/*.stl
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

TYPES = ("revolute", "continuous", "prismatic", "fixed")
COLLISION = ("parts", "hull", "decompose")
VISUAL_MAX_TRIS = 60_000  # a link's visual mesh at most (a viewer and the simulators' drawing stay quick; the CAD's 500 000 do not)
SMALL_PART = 0.05         # a part whose box diagonal is under this share of its link's is left out of the collision pieces
MAX_HULLS = 32            # collision pieces of one link at most
NEARLY_CONVEX = 1.03      # decompose: a link whose convex hull is under this times its volume keeps the one hull, and the
                          # decomposition stops at the fewest pieces covering under this times it. Tight: a fork's slot with 3 mm
                          # beside the hub in it is only clear of the hub's link at about 1.02 (the Sculta arm's wrist, 2026-12-25)
VHACD = {"resolution": 2_000_000, "minimumVolumePercentErrorAllowed": 0.5, "maxNumVerticesPerCH": 64}   # (1 s a link; 400 000
                          # voxels, V-HACD's default, left a piece 3 mm into that slot)
WELD_M = 1e-6             # m: vertices this close are one (the CAD's faces share their edges' points to float32 rounding)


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


def _physical(I) -> bool:
    """Principal moments positive and each at most the sum of the other two (what a real body has, and MuJoCo checks)."""
    e = np.linalg.eigvalsh(np.asarray(I, float))
    return bool(e[0] > 0 and e[0] + e[1] >= e[2] * (1 - 1e-6))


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
    if pr["volume"] > 1e-12 and not _physical(pr["inertia"]):   # faces wound both ways (the signed volume partly cancels): wound again
        m = trimesh.Trimesh(v, f, process=True)
        m.fix_normals()
        pr2 = trimesh.triangles.mass_properties(m.vertices[m.faces], density=density, skip_inertia=False)
        if pr2["volume"] > 1e-12 and _physical(pr2["inertia"]):
            v, f, pr = np.asarray(m.vertices), np.asarray(m.faces), pr2
        else:
            pr = {"volume": 0.0}
    if not pr["volume"] > 1e-12:
        ok = False
        hull = trimesh.Trimesh(v, f, process=False).convex_hull
        v, f = np.asarray(hull.vertices), np.asarray(hull.faces)
        pr = trimesh.triangles.mass_properties(v[f], density=density, skip_inertia=False)
    return pr, trimesh.Trimesh(v, f, process=False), ok


def inertial(parts: list[tuple[np.ndarray, np.ndarray]], density: float, mass_kg: float | None):
    """Mass, centre of mass and inertia about it (world axes) of closed parts at `density`; with `mass_kg` the density is scaled so the
    total comes to it. -> (mass, com, I, warnings, merged mesh, the parts' meshes)"""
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
    return mass * scale, com, I * scale, sorted(set(warn)), merged, ms


def weld(mesh):
    """One connected surface from a CAD tessellation: vertices closer than WELD_M merged, degenerate and repeated triangles dropped."""
    import trimesh

    v = np.round(np.asarray(mesh.vertices, float) / WELD_M) * WELD_M
    m = trimesh.Trimesh(v, np.asarray(mesh.faces), process=False)
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces())
    m.update_faces(m.unique_faces())
    m.remove_unreferenced_vertices()
    return m


def visual_mesh(mesh, max_tris: int):
    """The link's visual mesh: welded, then reduced to at most max_tris triangles (0: kept as it is) by clustering its vertices on a
    grid made finer until it fits (model_source.reduce_mesh: flat faces stay flat; a wall thinner than a cell can close)."""
    import trimesh

    m = weld(mesh)
    if max_tris and len(m.faces) > max_tris:
        from worldstudio.model_source import reduce_mesh

        v, f = reduce_mesh(np.asarray(m.vertices), np.asarray(m.faces), max_tris)
        cells = 60   # (reduce_mesh's coarsest grid: a small budget needs coarser ones)
        while len(f) > max_tris and cells > 6:
            cells = int(cells * 0.7)
            v, f = _cluster(np.asarray(m.vertices), np.asarray(m.faces), cells)
        m = trimesh.Trimesh(v, f, process=True)
    m.fix_normals()   # outward, so a viewer shades it from outside
    return m


def _cluster(v: np.ndarray, f: np.ndarray, cells: int) -> tuple[np.ndarray, np.ndarray]:
    """Vertices merged on a grid of `cells` along the longest side (each cell's mean); collapsed triangles dropped."""
    step = float(np.max(v.max(0) - v.min(0))) / cells
    q = np.round((v - v.min(0)) / step).astype(np.int64)
    uk, inv = np.unique(q[:, 0] * 1000003 + q[:, 1] * 1009 + q[:, 2], return_inverse=True)
    cen = np.zeros((len(uk), 3))
    np.add.at(cen, inv, v)
    cen /= np.bincount(inv)[:, None]
    ff = inv[f]
    ok = (ff[:, 0] != ff[:, 1]) & (ff[:, 1] != ff[:, 2]) & (ff[:, 0] != ff[:, 2])
    ff = np.unique(np.sort(ff[ok], 1), axis=0, return_index=True)[1]
    return cen, inv[f][ok][np.sort(ff)]


def collision_pieces(merged, parts: list, mode: str) -> tuple[list, list[str]]:
    """The link's collision meshes (convex each), by mode (COLLISION); -> (meshes, notes)."""
    import trimesh

    notes = []
    if mode == "hull":
        return [merged.convex_hull], notes
    if mode == "parts":
        ext = float(np.linalg.norm(merged.bounds[1] - merged.bounds[0]))
        keep = [p for p in parts if float(np.linalg.norm(p.bounds[1] - p.bounds[0])) >= SMALL_PART * ext]
        if len(keep) < len(parts):
            notes.append(f"{len(parts) - len(keep)} small part(s) left out of the collision shapes (under {SMALL_PART:.0%} of the link's size)")
        if not keep:   # (only small parts: their hull)
            return [merged.convex_hull], notes
        if len(keep) <= MAX_HULLS:
            return [p.convex_hull for p in keep], notes
        notes.append(f"{len(keep)} parts: over {MAX_HULLS} collision pieces, decomposed instead")
        mode = "decompose"
    if mode == "decompose":
        w = weld(merged)
        hull = w.convex_hull
        vol = abs(float(w.volume))
        if vol > 0 and float(hull.volume) < NEARLY_CONVEX * vol:   # (nearly convex already: one piece is the shape)
            return [hull], notes
        best = None
        for n in (4, 8, 16, MAX_HULLS):   # the fewest pieces that cover the link to within NEARLY_CONVEX (V-HACD's own error rarely stops it)
            try:
                pieces = trimesh.decomposition.convex_decomposition(w, maxConvexHulls=n, **VHACD)
            except Exception as e:  # noqa: BLE001  (no vhacdx, or a mesh it cannot read)
                notes.append(f"convex decomposition failed ({type(e).__name__}: {e}): one convex hull instead")
                return [hull], notes
            out = [trimesh.Trimesh(**p) if isinstance(p, dict) else p for p in (pieces if isinstance(pieces, list) else [pieces])]
            hulls = [h for h in (m.convex_hull for m in out if len(m.faces) >= 4) if abs(float(h.volume)) > 1e-12]   # (no flat pieces)
            if not hulls:
                continue
            best = hulls
            if vol > 0 and covered_volume(hulls) < NEARLY_CONVEX * vol:
                break
        return best or [hull], notes
    raise ValueError(f"collision is one of {', '.join(COLLISION)}")


def covered_volume(hulls: list, samples: int = 40_000, seed: int = 0) -> float:
    """The volume inside at least one of the convex meshes (not their sum: pieces overlap), by sampling their joint box."""
    lo = np.min([h.bounds[0] for h in hulls], axis=0)
    hi = np.max([h.bounds[1] for h in hulls], axis=0)
    box = float(np.prod(hi - lo))
    if box <= 0:
        return 0.0
    x = np.random.default_rng(seed).uniform(lo, hi, (samples, 3))
    inside = np.zeros(samples, bool)
    for h in hulls:   # a convex mesh: inside every face's plane
        n = np.asarray(h.face_normals)
        d = np.einsum("ij,ij->i", n, np.asarray(h.triangles[:, 0]))
        inside |= np.all(x @ n.T <= d + 1e-9, axis=1)
    return box * float(inside.mean())


def build(spec: dict, meshes, parts_info: list[dict], out: Path, materials: dict, *, collision: str | None = None,
          visual_max_tris: int | None = None) -> dict:
    """Write `out`/<name>.urdf and the meshes; -> {urdf, links: [...], warnings}. `meshes` gives v{id} (metres) and f{id} (triangles)
    per part (an npz); `parts_info` the scan's part records (for the names); `materials` {name: {rho}}. `collision` and
    `visual_max_tris` (the module's docstring): the arguments, else the spec's keys of those names, else "parts" and VISUAL_MAX_TRIS."""
    import trimesh

    order = check(spec)
    name = _name(spec.get("name") or "robot")
    mode = str(collision or spec.get("collision") or "parts")
    if mode not in COLLISION:
        raise ValueError(f"collision is one of {', '.join(COLLISION)}")
    budget = visual_max_tris if visual_max_tris is not None else spec.get("visual_max_tris", VISUAL_MAX_TRIS)
    budget = int(budget or 0)
    if budget and budget < 100:
        raise ValueError("visual_max_tris: 0 (as the CAD has it) or at least 100 triangles")
    out = Path(out)
    for d in ("visual", "collision"):
        (out / "meshes" / d).mkdir(parents=True, exist_ok=True)
        for old in (out / "meshes" / d).glob("*.stl"):   # (a link renamed or with fewer pieces than before: no stale files)
            old.unlink()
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
        mass, com, I, warn, merged, part_meshes = inertial([(meshes[f"v{i}"].astype(float), meshes[f"f{i}"]) for i in ids], rho,
                                                           L.get("mass_kg") or None)
        to_link = lambda m: trimesh.Trimesh(np.asarray(m.vertices) - o, m.faces, process=False)  # noqa: E731  (the link's frame)
        shift = to_link(merged)
        vis = out / "meshes" / "visual" / f"{ln}.stl"
        vmesh = visual_mesh(shift, budget)
        vmesh.export(vis)
        pieces, notes = collision_pieces(shift, [to_link(p) for p in part_meshes], mode)
        warn = list(warn) + notes
        warnings += [f"{ln}: {w}" for w in warn]
        cols = []
        for k, pc in enumerate(pieces):
            cp = out / "meshes" / "collision" / (f"{ln}.stl" if len(pieces) == 1 else f"{ln}_{k}.stl")
            pc.export(cp)
            cols.append(cp)
        link = ET.SubElement(robot, "link", name=ln)
        inr = ET.SubElement(link, "inertial")
        c = com - o
        ET.SubElement(inr, "origin", xyz=" ".join(f"{x:.6g}" for x in c), rpy="0 0 0")
        ET.SubElement(inr, "mass", value=f"{mass:.6g}")
        ET.SubElement(inr, "inertia", ixx=f"{I[0, 0]:.6g}", ixy=f"{I[0, 1]:.6g}", ixz=f"{I[0, 2]:.6g}", iyy=f"{I[1, 1]:.6g}", iyz=f"{I[1, 2]:.6g}", izz=f"{I[2, 2]:.6g}")
        for tag, p in [("visual", vis)] + [("collision", cp) for cp in cols]:
            e = ET.SubElement(link, tag)
            ET.SubElement(e, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(e, "geometry"), "mesh", filename=f"meshes/{tag}/{p.name}")
        rows.append(dict(link=ln, parts=len(ids), mass_kg=round(mass, 4), com_mm=[round(float(x) * 1e3, 2) for x in c],
                         inertia_diag=[float(f"{I[k, k]:.4g}") for k in range(3)], cad_tris=int(len(shift.faces)),
                         visual_tris=int(len(vmesh.faces)), visual_watertight=bool(vmesh.is_watertight),
                         visual_kb=round(vis.stat().st_size / 1024, 1), collision=mode, collision_pieces=len(cols),
                         collision_tris=int(sum(len(pc.faces) for pc in pieces)),
                         collision_volume_ratio=round(covered_volume(pieces) / abs(float(shift.volume)), 2)
                         if abs(float(shift.volume)) > 1e-12 else None,   # what the pieces cover, over the link's own volume (1: tight)
                         density=rho, joint=(j.get("name") if L.get("parent") else None)))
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


def main(argv=None) -> int:
    """python -m worldstudio.urdf_builder SPEC.json CAD_DIR OUT_DIR [--collision parts|hull|decompose] [--visual-max-tris N]
    (CAD_DIR: step_parts' output, with meshes.npz and parts.json; the materials: design_check's)."""
    import argparse
    import json

    ap = argparse.ArgumentParser(prog="python -m worldstudio.urdf_builder", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spec", help="the links, their parts and joints (JSON, as the module's docstring)")
    ap.add_argument("cad", help="step_parts' folder: meshes.npz (and parts.json)")
    ap.add_argument("out", help="where the URDF and its meshes go")
    ap.add_argument("--collision", choices=COLLISION, help="the collision shapes (default: the spec's, else parts)")
    ap.add_argument("--visual-max-tris", type=int, help=f"a link's visual triangles at most (default {VISUAL_MAX_TRIS}; 0: as the CAD has it)")
    a = ap.parse_args(argv)
    from worldstudio.design_check import MATERIALS

    cad = Path(a.cad)
    if not (cad / "meshes.npz").is_file():
        raise SystemExit(f"{cad}/meshes.npz: none (python -m worldstudio.step_parts mesh FILE {cad} --ids ...)")
    info = json.loads((cad / "parts.json").read_text()) if (cad / "parts.json").is_file() else {}
    res = build(json.loads(Path(a.spec).read_text()), np.load(cad / "meshes.npz"), info.get("parts", []), Path(a.out),
                {k: {"rho": v["rho"]} for k, v in MATERIALS.items()}, collision=a.collision, visual_max_tris=a.visual_max_tris)
    print(f"{res['urdf']}: {len(res['links'])} links, {res['total_mass_kg']} kg")
    for r in res["links"]:
        print(f"  {r['link']:16s} {r['parts']:3d} parts {r['mass_kg']:8.3f} kg  visual {r['cad_tris']} -> {r['visual_tris']} triangles "
              f"({r['visual_kb']} kB{'' if r['visual_watertight'] else ', open'})  collision {r['collision_pieces']} piece(s), "
              f"{r['collision_tris']} triangles, {r['collision_volume_ratio']}x the link's volume")
    for w in res["warnings"]:
        print("  warning:", w)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
