"""Where the parts of a Design-tab model come from, besides a STEP file: a folder of STL files, or a URDF.

Both make the same files a STEP scan does (OUT/parts.json and OUT/meshes.npz: per part v = vertices in m, f = triangles,
s = which face each triangle is on, c / a = the faces' centres in mm and areas in mm2), so the page, the picking and the
strength study need not know the difference. A URDF also gives the kinematics (OUT/model.json: the joints, their axes,
limits and the pose), and its parts move with it: `repose` writes the parts again at another pose.

A mesh has no CAD faces: `segment_faces` makes them, the way CAD systems and gmsh do: neighbouring triangles whose normals differ
by less than a feature angle are one face (a cylinder of 200 triangles is one face, an edge of a box splits two).
"""
from __future__ import annotations

import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

FEATURE_ANGLE = 35.0  # degrees: neighbouring triangles turned more than this are on different faces
MAX_TRIS = 60000  # a part's display and solver mesh: print files of 100 000 to 700 000 triangles are reduced to this


def segment_faces(v: np.ndarray, f: np.ndarray, angle_deg: float = FEATURE_ANGLE) -> np.ndarray:
    """One face number per triangle: connected triangles with no sharp edge between them."""
    import trimesh
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    m = trimesh.Trimesh(v, f, process=False)
    adj = m.face_adjacency
    ang = m.face_adjacency_angles
    keep = ang < np.radians(angle_deg)
    n = len(f)
    g = coo_matrix((np.ones(int(keep.sum())), (adj[keep, 0], adj[keep, 1])), shape=(n, n))
    return connected_components(g, directed=False)[1].astype(np.int32)


def face_stats(v_m: np.ndarray, f: np.ndarray, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The faces' centres (mm, area-weighted) and areas (mm2)."""
    P = v_m[f].astype(float) * 1e3
    ar = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    cen = P.mean(1)
    k = int(s.max()) + 1 if len(s) else 0
    A = np.bincount(s, ar, k)
    C = np.stack([np.bincount(s, ar * cen[:, d], k) for d in range(3)], 1) / np.maximum(A, 1e-12)[:, None]
    return C.astype(np.float32), A.astype(np.float32)


def reduce_mesh(v: np.ndarray, f: np.ndarray, max_tris: int = MAX_TRIS) -> tuple[np.ndarray, np.ndarray]:
    """A mesh of far more triangles than a strength study can use, clustered on a grid that is made finer until it is under
    `max_tris` triangles at its coarsest: a crude reduction that keeps the shape (flat faces stay flat, a thin wall stays
    as long as it is thicker than a cell)."""
    if len(f) <= max_tris:
        return v, f
    import trimesh

    ext = float(np.max(v.max(0) - v.min(0)))
    made = []
    for cells in (60, 90, 130, 190, 280, 400):
        step = ext / cells
        q = np.round((v - v.min(0)) / step).astype(np.int64)
        key = q[:, 0] * 1000003 + q[:, 1] * 1009 + q[:, 2]
        uk, inv = np.unique(key, return_inverse=True)
        cen = np.zeros((len(uk), 3))
        np.add.at(cen, inv, v)
        cen /= np.bincount(inv)[:, None]
        ff = inv[f]
        ok = (ff[:, 0] != ff[:, 1]) & (ff[:, 1] != ff[:, 2]) & (ff[:, 0] != ff[:, 2])
        m = trimesh.Trimesh(cen, ff[ok], process=True)
        m.remove_unreferenced_vertices()
        if len(m.faces) > max_tris and made:
            break
        made.append((np.asarray(m.vertices), np.asarray(m.faces)))
        if len(m.faces) > max_tris:
            break
    ok_ = [x for x in made if len(x[1]) <= max_tris]
    return ok_[-1] if ok_ else made[0]


def _unit_scale(ext_max: float) -> float:
    """An STL has no unit: its numbers are mm unless the part is under 2 of them (a robot part in mm is tens to hundreds)."""
    return 1e-3 if ext_max > 2.0 else 1.0


def _part_dict(i: int, name: str, group: str, v_m: np.ndarray, f: np.ndarray, **extra) -> dict:
    import trimesh

    m = trimesh.Trimesh(v_m * 1e3, f, process=False)
    bb = np.concatenate([m.bounds[0], m.bounds[1]])
    vol = abs(float(m.volume)) * 1e-3 if m.is_watertight else 0.0  # mm3 -> cm3
    return dict(id=i, tag=i, name=name, group=group, vol_cm3=round(vol, 3), kind="part", ext_mm=[round(float(x), 1) for x in m.extents],
                bbox_mm=[round(float(x), 1) for x in bb], tris=int(len(f)), watertight=bool(m.is_watertight), **extra)


def _save(out: Path, parts: list, arrays: dict, local: dict | None, src: str, kind: str, model: dict | None = None) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "meshes.npz", **arrays)
    if local is not None:
        np.savez_compressed(out / "local.npz", **local)
    info = dict(source=src, parts=parts, made=time.time(), kind=kind)
    (out / "parts.json").write_text(json.dumps(info))
    if model is not None:
        (out / "model.json").write_text(json.dumps(model))
    return info


def _load_mesh(path: Path, max_tris: int = MAX_TRIS):
    """(vertices in m, triangles, the unit factor applied, the triangle count of the file) of a mesh file, reduced when it is big."""
    import trimesh

    g = trimesh.load(str(path), force="mesh")
    v = np.asarray(g.vertices, float)
    f = np.asarray(g.faces, np.int64)
    n0 = len(f)
    sc = _unit_scale(float(np.max(v.max(0) - v.min(0))))
    v = v * sc
    v, f = reduce_mesh(v, f, max_tris)
    return v, f, sc, n0


# ---------------------------------------------------------------- a folder of STL files
def scan_stl_dir(folder: Path, out: Path, log=print) -> dict:
    """Every STL (also OBJ, PLY) of a folder and the folders in it: one part each, in the place its file puts it."""
    files = [folder] if folder.is_file() else sorted(p for p in folder.rglob("*") if p.suffix.lower() in (".stl", ".obj", ".ply") and p.is_file())
    if not files:
        raise ValueError("no mesh files (STL, OBJ, PLY) in the folder")
    if len(files) > 400:
        raise ValueError(f"{len(files)} mesh files: choose a folder of fewer than 400")
    arrays, parts = {}, []
    for i, p in enumerate(files):
        try:
            v, f, sc, n0 = _load_mesh(p)
        except Exception as e:  # noqa: BLE001
            log(f"{p.name}: not read ({e})")
            continue
        if len(f) == 0:
            continue
        s = segment_faces(v, f)
        C, A = face_stats(v, f, s)
        arrays.update({f"v{i}": v.astype(np.float32), f"f{i}": f.astype(np.int32), f"s{i}": s, f"c{i}": C, f"a{i}": A})
        grp = "." if folder.is_file() else p.parent.relative_to(folder).as_posix()
        parts.append(_part_dict(i, p.stem, "" if grp == "." else grp, v, f, file=str(p), scale=sc, file_tris=n0))
        log(f"{p.name}: {n0} triangles" + (f" reduced to {len(f)}" if n0 != len(f) else "") + f", {int(s.max()) + 1} faces")
    return _save(out, parts, arrays, None, str(folder), "stl_dir")


# ---------------------------------------------------------------- a URDF
def _rpy(r, p, y) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        xyz = [float(x) for x in (o.get("xyz") or "0 0 0").split()]
        rpy = [float(x) for x in (o.get("rpy") or "0 0 0").split()]
        T[:3, :3] = _rpy(*rpy)
        T[:3, 3] = xyz
    return T


def _axis_rot(axis, q: float) -> np.ndarray:
    a = np.asarray(axis, float)
    a = a / max(np.linalg.norm(a), 1e-12)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * (K @ K)
    T = np.eye(4)
    T[:3, :3] = R
    return T


def parse_urdf(path: Path) -> dict:
    """The links (mass, centre of mass, inertia, visual meshes) and joints (type, axis, limits, parent, child) of a URDF."""
    root = ET.parse(path).getroot()
    links = {}
    for l in root.findall("link"):
        d = dict(name=l.get("name"), mass=0.0, com=[0.0, 0.0, 0.0], inertia=None, visuals=[], collisions=[])
        i = l.find("inertial")
        if i is not None:
            m = i.find("mass")
            d["mass"] = float(m.get("value")) if m is not None else 0.0
            d["com"] = _origin(i)[:3, 3].tolist()
            ie = i.find("inertia")
            if ie is not None:
                d["inertia"] = [float(ie.get(k, 0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")]
        for tag, key in (("visual", "visuals"), ("collision", "collisions")):
            for v in l.findall(tag):
                me = v.find("geometry/mesh")
                if me is None:
                    continue
                sc = [float(x) for x in (me.get("scale") or "1 1 1").split()]
                d[key].append(dict(file=me.get("filename"), scale=sc, T=_origin(v).tolist(), name=v.get("name") or ""))
        links[d["name"]] = d
    joints = []
    for j in root.findall("joint"):
        lim = j.find("limit")
        ax = j.find("axis")
        joints.append(dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                           T=_origin(j).tolist(), axis=[float(x) for x in (ax.get("xyz") if ax is not None else "1 0 0").split()],
                           lower=float(lim.get("lower")) if lim is not None and lim.get("lower") is not None else None,
                           upper=float(lim.get("upper")) if lim is not None and lim.get("upper") is not None else None,
                           effort=float(lim.get("effort")) if lim is not None and lim.get("effort") is not None else None))
    children = {j["child"] for j in joints}
    roots = [n for n in links if n not in children]
    return dict(name=root.get("name") or path.stem, links=links, joints=joints, root=roots[0] if roots else None)


def link_transforms(robot: dict, pose: dict | None) -> dict[str, np.ndarray]:
    """Each link's frame in the world (4x4, m) at the pose {joint name: angle rad or m}."""
    pose = pose or {}
    T = {robot["root"]: np.eye(4)}
    todo = list(robot["joints"])
    for _ in range(len(todo) + 1):
        rest = []
        for j in todo:
            if j["parent"] in T:
                M = np.array(j["T"])
                if j["type"] in ("revolute", "continuous"):
                    M = M @ _axis_rot(j["axis"], float(pose.get(j["name"], 0.0)))
                elif j["type"] == "prismatic":
                    P = np.eye(4)
                    a = np.asarray(j["axis"], float)
                    P[:3, 3] = a / max(np.linalg.norm(a), 1e-12) * float(pose.get(j["name"], 0.0))
                    M = M @ P
                T[j["child"]] = T[j["parent"]] @ M
            else:
                rest.append(j)
        todo = rest
        if not todo:
            break
    return T


def _resolve_mesh(urdf: Path, name: str) -> Path | None:
    """A URDF's mesh path ('package://pkg/meshes/x.stl', 'file://', or relative): looked for beside the URDF and above it."""
    n = name
    for pre in ("file://", "package://"):
        if n.startswith(pre):
            n = n[len(pre):]
    cands = [urdf.parent / n, Path(n)]
    parts = Path(n).parts
    for k in range(1, len(parts)):  # (the package name dropped, then more of the path)
        cands += [urdf.parent / Path(*parts[k:]), urdf.parent.parent / Path(*parts[k:])]
    for c in cands:
        if c.is_file():
            return c
    return None


def scan_urdf(urdf: Path, out: Path, log=print, pose: dict | None = None, use: str = "visual") -> dict:
    """The meshes of a URDF's links, one part each (a link with several visual meshes has several parts), placed by its kinematics at `pose`."""
    robot = parse_urdf(urdf)
    if robot["root"] is None:
        raise ValueError("the URDF has no links")
    pose = {j["name"]: float((pose or {}).get(j["name"], 0.0)) for j in robot["joints"] if j["type"] in ("revolute", "continuous", "prismatic")}
    Tl = link_transforms(robot, pose)
    local, parts, mapping = {}, [], {}
    i = 0
    for ln, L in robot["links"].items():
        items = L["visuals"] if (use == "visual" and L["visuals"]) or not L["collisions"] else L["collisions"]
        for k, it in enumerate(items):
            p = _resolve_mesh(urdf, it["file"])
            if p is None:
                log(f"{ln}: mesh {it['file']} not found")
                continue
            import trimesh

            g = trimesh.load(str(p), force="mesh")
            v = np.asarray(g.vertices, float) * np.asarray(it["scale"], float)
            if np.max(v.max(0) - v.min(0)) > 5.0:  # (a mesh in mm in a URDF in m: taken as mm)
                v = v * 1e-3
            f = np.asarray(g.faces, np.int64)
            n0 = len(f)
            v, f = reduce_mesh(v, f)
            Tpart = np.array(it["T"])
            vl = (Tpart[:3, :3] @ v.T).T + Tpart[:3, 3]  # in the link's frame
            s = segment_faces(vl, f)
            C, A = face_stats(vl, f, s)
            local.update({f"v{i}": vl.astype(np.float32), f"f{i}": f.astype(np.int32), f"s{i}": s})
            nm = Path(it["file"]).stem
            parts.append(_part_dict(i, nm, ln, vl, f, link=ln, file=str(p), file_tris=n0, mass_kg=None))
            mapping[str(i)] = dict(link=ln)
            log(f"{ln}: {nm}, {n0} triangles" + (f" reduced to {len(f)}" if n0 != len(f) else "") + f", {int(s.max()) + 1} faces")
            i += 1
    if not parts:
        raise ValueError("none of the URDF's meshes was found beside it")
    model = dict(kind="urdf", urdf=str(urdf), robot={k: robot[k] for k in ("name", "joints", "root")},
                 links={n: dict(mass=L["mass"], com=L["com"], inertia=L["inertia"]) for n, L in robot["links"].items()}, pose=pose, map=mapping)
    info = _save(out, parts, {}, local, str(urdf), "urdf", model)
    return repose(out, pose)


def repose(out: Path, pose: dict) -> dict:
    """The parts of a URDF model written again at `pose` (joint angles in rad): meshes.npz at the new places, the part list's boxes."""
    model = json.loads((out / "model.json").read_text())
    info = json.loads((out / "parts.json").read_text())
    robot = dict(model["robot"], links={})
    Tl = link_transforms(robot, pose)
    loc = np.load(out / "local.npz")
    arrays = {}
    for p in info["parts"]:
        i = p["id"]
        T = Tl[p["link"]]
        v = (T[:3, :3] @ loc[f"v{i}"].astype(float).T).T + T[:3, 3]
        f, s = loc[f"f{i}"], loc[f"s{i}"]
        C, A = face_stats(v, f, s)
        arrays.update({f"v{i}": v.astype(np.float32), f"f{i}": f, f"s{i}": s, f"c{i}": C, f"a{i}": A})
        bb = np.concatenate([v.min(0), v.max(0)]) * 1e3
        p["bbox_mm"] = [round(float(x), 1) for x in bb]
        p["ext_mm"] = [round(float(x), 1) for x in (v.max(0) - v.min(0)) * 1e3]
    model["pose"] = {k: float(x) for k, x in pose.items()}
    np.savez_compressed(out / "meshes.npz", **arrays)
    info["made"] = time.time()
    (out / "parts.json").write_text(json.dumps(info))
    (out / "model.json").write_text(json.dumps(model))
    return info


# ---------------------------------------------------------------- statics of the arm at a pose: the loads on a link, the torque each joint holds
def load_model(out: Path) -> dict | None:
    f = out / "model.json"
    return json.loads(f.read_text()) if f.is_file() else None


def _children(robot: dict) -> dict[str, list[dict]]:
    ch: dict[str, list[dict]] = {}
    for j in robot["joints"]:
        ch.setdefault(j["parent"], []).append(j)
    return ch


def _subtree(robot: dict, link: str) -> list[str]:
    ch = _children(robot)
    out, todo = [], [link]
    while todo:
        n = todo.pop()
        out.append(n)
        todo += [j["child"] for j in ch.get(n, [])]
    return out


def tip_links(robot: dict) -> list[str]:
    """The links nothing hangs from (the tool end): where a payload is carried."""
    parents = {j["parent"] for j in robot["joints"]}
    return [j["child"] for j in robot["joints"] if j["child"] not in parents]


def statics(model: dict, pose: dict, link: str, payload_kg: float = 0.0, payload_link: str | None = None,
            payload_com_m: tuple = (0.0, 0.0, 0.0), g: float = 9.81) -> dict:
    """What the weight of everything beyond a link (and a payload carried at `payload_link`) does at the joints leaving it, and the
    static torque each joint of the arm holds. Gravity along world -z. Forces N, moments N m, points mm (world)."""
    robot = dict(model["robot"], links={})
    Tl = link_transforms(robot, pose)
    gv = np.array([0.0, 0.0, -g])
    pl = payload_link or (tip_links(robot) or [robot["root"]])[-1]

    def bodies(from_link: str, with_payload: float) -> list[tuple[float, np.ndarray]]:
        sub = _subtree(robot, from_link)
        b = []
        for n in sub:
            L = model["links"].get(n, {})
            if L.get("mass"):
                T = Tl[n]
                b.append((float(L["mass"]), T[:3, :3] @ np.asarray(L["com"], float) + T[:3, 3]))
        if with_payload and pl in sub:
            T = Tl[pl]
            b.append((with_payload, T[:3, :3] @ np.asarray(payload_com_m, float) + T[:3, 3]))
        return b

    def wrench(from_link: str, about: np.ndarray, with_payload: float):
        F = np.zeros(3)
        M = np.zeros(3)
        mass = 0.0
        for m, c in bodies(from_link, with_payload):
            F += m * gv
            M += np.cross(c - about, m * gv)
            mass += m
        return F, M, mass

    out = {"link": link, "payload_link": pl, "outgoing": [], "torques": []}
    for j in _children(robot).get(link, []):
        P = Tl[j["child"]][:3, 3]
        F0, M0, m0 = wrench(j["child"], P, 0.0)
        F1, M1, m1 = wrench(j["child"], P, payload_kg)
        Fk, Mk = (F1 - F0) / max(payload_kg, 1e-12), (M1 - M0) / max(payload_kg, 1e-12)
        if payload_kg <= 0:  # per kilogram: one is carried (a unit payload)
            Fa, Ma, _ = wrench(j["child"], P, 1.0)
            Fk, Mk = Fa - F0, Ma - M0
        out["outgoing"].append(dict(joint=j["name"], child=j["child"], at_mm=(P * 1e3).tolist(), arm_force_n=F0.tolist(), arm_moment_nm=M0.tolist(), arm_mass_kg=m0,
                                    payload_force_n_per_kg=Fk.tolist(), payload_moment_nm_per_kg=Mk.tolist(), carries_payload=pl in _subtree(robot, j["child"])))
    for j in robot["joints"]:
        if j["type"] not in ("revolute", "continuous"):
            continue
        T = Tl[j["parent"]] @ np.array(j["T"])  # the joint's frame (before its own rotation: the axis is the same)
        ax = T[:3, :3] @ (np.asarray(j["axis"], float) / max(np.linalg.norm(j["axis"]), 1e-12))
        P = T[:3, 3]
        F0, M0, _ = wrench(j["child"], P, 0.0)
        Fa, Ma, _ = wrench(j["child"], P, 1.0)
        out["torques"].append(dict(joint=j["name"], arm_nm=float(abs(ax @ M0)), per_kg_nm=float(abs(ax @ (Ma - M0))), effort_nm=j.get("effort")))
    return out
