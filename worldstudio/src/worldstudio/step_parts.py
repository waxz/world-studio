"""CAD parts for the Design tab: the parts of a STEP assembly (or an STL) as triangle meshes, listed by name, shown in the
studio's 3D view (viser) and chosen there by a click or in the page's list. The first step of a finite element check of a
real part (the next steps: faces for supports and loads, the mesh and the solve).

  python -m worldstudio.step_parts scan FILE OUTDIR              the list of the parts (a minute for a 50 MB STEP)
  python -m worldstudio.step_parts mesh FILE OUTDIR --ids 3,17   the meshes of the chosen parts, added to OUTDIR/meshes.npz

(processes of their own: design_web.py starts them). scan writes OUTDIR/parts.json (one record per part: name, assembly,
volume, size, ...); mesh writes, per part i, v{i} vertices in m, f{i} triangles and s{i} the STEP face of every triangle.
The parts to analyse are chosen by hand from the list: only those are meshed. An STL is one part per mesh: both at once.
"""
from __future__ import annotations

import json
import re
import sys
import time
from pathlib import Path

import numpy as np

COLORS = {"part": (160, 175, 195), "motor": (70, 72, 82), "small": (140, 140, 140)}
SELECTED = (245, 140, 30)


# ============================================================ scan (in a process of its own)
def _clean(name: str) -> tuple[str, str]:
    """(the part's own name, its assembly) from OpenCASCADE's label path: Shapes/Robot/NAUO2/arm/NAUO242/J1-J2/NAUO415/J1_A."""
    parts = [p for p in name.split("/") if p and p != "Shapes" and not re.fullmatch(r"NAUO\d+", p)]
    if not parts:
        return "", ""
    leaf = re.sub(r"\.(step|stp)$", "", parts[-1], flags=re.I)
    return leaf, " / ".join(parts[:-1])


def _kind(leaf: str, vol_cm3: float) -> str:
    """part: a structural piece; motor: a purchased drive (a solid block in the CAD: skipped by default); small: screws, nuts."""
    low = leaf.lower()
    if "simplified" in low and (low.startswith("dm") or "motor" in low):
        return "motor"
    if vol_cm3 < 0.6 or re.match(r"(cb[a-z]*|ssfm|sh[a-z]*|nut|washer|screw|bolt)[\d_-]", low):
        return "small"
    return "part"


def keep_solids(gmsh, tags) -> None:
    """Remove every solid of the model but the given ones, level by level (solids, faces, curves, points) and without
    recursion: occ.remove(..., recursive=True) of 600 solids of an assembly did not finish in minutes, this takes ~25 s."""
    keep = {(3, int(t)) for t in tags}
    kept = {3: keep}
    for dim in (2, 1, 0):
        below = gmsh.model.getBoundary(list(kept[dim + 1]), combined=False, oriented=False, recursive=False)
        kept[dim] = {(dim, abs(t)) for _, t in below}
    for dim in (3, 2, 1, 0):
        gmsh.model.occ.remove([e for e in gmsh.model.getEntities(dim) if e not in kept[dim]], recursive=False)
    gmsh.model.occ.synchronize()


def have_ocp() -> bool:
    try:
        import OCP  # noqa: F401
        return True
    except Exception:  # noqa: BLE001
        return False


def scan_ocp(path: Path, out: Path, log=print) -> dict:
    """A STEP read straight by OpenCASCADE (cadquery-ocp): the assembly tree with the parts' names, every part tessellated
    (BRepMesh, threads inside): the list AND the display meshes in one go (gmsh's meshing of a whole assembly stalled)."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRep import BRep_Tool
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    t0 = time.time()
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    rd = STEPCAFControl_Reader()
    rd.SetNameMode(True)
    if rd.ReadFile(str(path)) != IFSelect_RetDone or not rd.Transfer(doc):
        raise RuntimeError(f"cannot read {path.name}")
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    log(f"read {path.name} ({time.time() - t0:.0f} s)")

    def name_of(lab) -> str:
        n = TDataStd_Name()
        return n.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), n) else ""

    leaves = []  # (name, assembly path, shape placed in the assembly)

    def walk(lab, loc, trail):
        if st.IsAssembly_s(lab):
            comps = TDF_LabelSequence()
            st.GetComponents_s(lab, comps)
            nm = name_of(lab)
            for k in range(1, comps.Length() + 1):
                c = comps.Value(k)
                ref = TDF_Label()
                cl = st.GetLocation_s(c)
                if st.GetReferredShape_s(c, ref):
                    walk(ref, loc * cl, trail + ([nm] if nm else []))
        else:
            sh = st.GetShape_s(lab).Moved(loc)
            leaves.append((name_of(lab), " / ".join(trail), sh))

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for k in range(1, free.Length() + 1):
        walk(free.Value(k), TopLoc_Location(), [])
    log(f"{len(leaves)} parts in the assembly ({time.time() - t0:.0f} s)")
    arrays, parts = {}, []
    for i, (nm, group, sh) in enumerate(leaves):
        box = Bnd_Box()
        BRepBndLib.Add_s(sh, box)
        if box.IsVoid():
            continue
        lo, hi = box.CornerMin(), box.CornerMax()
        x0, y0, z0, x1, y1, z1 = lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z()
        diag = max(x1 - x0, y1 - y0, z1 - z0)
        BRepMesh_IncrementalMesh(sh, float(np.clip(diag / 250.0, 0.04, 0.5)), False, 0.5, True)
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(sh, props)
        V, F, S, C, A = [], [], [], [], []
        base = 0
        ex = TopExp_Explorer(sh, TopAbs_FACE)
        fid = 0
        while ex.More():
            face = TopoDS.Face(ex.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is not None and tri.NbTriangles() > 0:
                tr = loc.Transformation()
                pts = np.empty((tri.NbNodes(), 3))
                for j in range(1, tri.NbNodes() + 1):
                    q = tri.Node(j).Transformed(tr)
                    pts[j - 1] = (q.X(), q.Y(), q.Z())
                idx = np.empty((tri.NbTriangles(), 3), np.int64)
                for j in range(1, tri.NbTriangles() + 1):
                    idx[j - 1] = tri.Triangle(j).Get()
                idx -= 1
                if face.Orientation() == TopAbs_REVERSED:
                    idx = idx[:, [0, 2, 1]]
                V.append(pts)
                F.append(idx + base)
                S.append(np.full(len(idx), fid, np.int32))
                base += len(pts)
                P = pts[idx]
                cr = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
                ar = 0.5 * np.linalg.norm(cr, axis=1)
                C.append((P.mean(1) * ar[:, None]).sum(0) / max(float(ar.sum()), 1e-12))
                A.append(float(ar.sum()))
            else:
                C.append(np.zeros(3))
                A.append(0.0)
            fid += 1
            ex.Next()
        if not F:
            continue
        pid = len(parts)
        arrays[f"v{pid}"] = (np.vstack(V) * 1e-3).astype(np.float32)  # mm to m
        arrays[f"f{pid}"] = np.vstack(F).astype(np.int32)
        arrays[f"s{pid}"] = np.concatenate(S)
        arrays[f"c{pid}"] = np.asarray(C, np.float32)  # the faces' centres (mm) and areas (mm2): the strength check finds them again
        arrays[f"a{pid}"] = np.asarray(A, np.float32)
        vol = abs(props.Mass()) * 1e-3
        leaf = re.sub(r"\.(step|stp)$", "", nm, flags=re.I) or f"(unnamed part {i})"
        parts.append(dict(id=pid, tag=pid, name=leaf, group=group, vol_cm3=round(vol, 3), kind=_kind(leaf, vol),
                          ext_mm=[round(x1 - x0, 1), round(y1 - y0, 1), round(z1 - z0, 1)],
                          bbox_mm=[round(x, 1) for x in (x0, y0, z0, x1, y1, z1)], tris=int(len(arrays[f"f{pid}"])), faces=fid))
    log(f"{len(parts)} parts tessellated ({time.time() - t0:.0f} s)")
    return _save(out, parts, arrays, str(path))


def scan_step(path: Path, out: Path, log=print) -> dict:
    """The list of a STEP's parts (names, volumes, sizes): no meshing, so a minute for a big assembly. The meshes of the
    parts that are chosen are made after, by mesh_step (meshing all 600 solids of OpenArm did not finish in half an hour)."""
    import gmsh

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 1)  # the parts' names (a few times slower to read)
    t0 = time.time()
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    vols = gmsh.model.getEntities(3)
    log(f"read {path.name}: {len(vols)} solids, {len(gmsh.model.getEntities(2))} faces ({time.time() - t0:.0f} s)")
    parts = []
    for i, (_, tag) in enumerate(vols):
        bb = gmsh.model.getBoundingBox(3, tag)
        vol = gmsh.model.occ.getMass(3, tag) * 1e-3  # mm^3 to cm^3
        leaf, group = _clean(gmsh.model.getEntityName(3, tag))
        leaf = leaf or f"(unnamed solid {tag})"
        parts.append(dict(id=i, tag=int(tag), name=leaf, group=group, vol_cm3=round(vol, 3), kind=_kind(leaf, vol),
                          ext_mm=[round(bb[3] - bb[0], 1), round(bb[4] - bb[1], 1), round(bb[5] - bb[2], 1)],
                          bbox_mm=[round(x, 1) for x in bb], tris=0))
    gmsh.finalize()
    return _save(out, parts, {}, str(path))


def _mesh_arrays(path: Path, info: dict, todo: list[int], log=print) -> dict:
    """The surface meshes of the parts `todo` (their ids of the scan): the file is read again (no names: faster), only
    those solids left visible (meshing only what is visible: a few seconds; removing the others took minutes), each part
    meshed at a size of its own (a thirtieth of its largest side, 0.5 to 8 mm): a display mesh."""
    import gmsh

    byid = {p["id"]: p for p in info["parts"]}
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 0)
    t0 = time.time()
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    vols = gmsh.model.getEntities(3)
    log(f"read {path.name} again ({time.time() - t0:.0f} s)")
    gmsh.model.setVisibility(gmsh.model.getEntities(), 0, True)
    gmsh.model.setVisibility([vols[i] for i in todo], 1, True)
    gmsh.option.setNumber("Mesh.MeshOnlyVisible", 1)
    for i in todo:  # a size at the part's points
        pts = gmsh.model.getBoundary([vols[i]], combined=False, oriented=False, recursive=True)
        gmsh.model.mesh.setSize(pts, float(np.clip(max(byid[i]["ext_mm"]) / 30.0, 0.5, 8.0)))
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.3)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 10.0)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    t0 = time.time()
    gmsh.model.mesh.generate(2)
    log(f"{len(todo)} parts meshed ({time.time() - t0:.0f} s)")
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    index = np.full(int(tags.max()) + 1, -1, np.int64)
    index[tags.astype(np.int64)] = np.arange(len(tags))
    xyz = xyz.reshape(-1, 3)
    have = {}
    for i in todo:
        tris, sid = [], []
        for _, sf in gmsh.model.getBoundary([vols[i]], combined=False, oriented=False, recursive=False):
            sf = abs(sf)
            types, _, nodes = gmsh.model.mesh.getElements(2, sf)
            for ty, nd in zip(types, nodes):
                if ty == 2:
                    tris.append(index[np.asarray(nd, np.int64)].reshape(-1, 3))
                    sid.append(np.full(len(tris[-1]), sf, np.int32))
        if not tris:
            continue
        T, S = np.vstack(tris), np.concatenate(sid)
        u, inv = np.unique(T, return_inverse=True)
        have[f"v{i}"] = (xyz[u] * 1e-3).astype(np.float32)  # mm to m
        have[f"f{i}"] = inv.reshape(-1, 3).astype(np.int32)
        have[f"s{i}"] = S
    gmsh.finalize()
    return have


def mesh_step(path: Path, out: Path, ids: list[int], workers: int = 1, log=print, batch: int = 40, limit: float = 125.0) -> dict:
    """The display meshes of the chosen parts, added to OUT/meshes.npz. Many parts: batches of neighbouring parts in
    processes side by side (`workers`). A batch that fails or takes over `limit` seconds is cut in two and tried again,
    down to one part: a part that cannot be meshed is left out (the page draws its bounding box)."""
    import subprocess

    info = json.loads((out / "parts.json").read_text())
    have = dict(np.load(out / "meshes.npz")) if (out / "meshes.npz").is_file() else {}
    order = {p["id"]: k for k, p in enumerate(sorted(info["parts"], key=lambda p: (p["group"], p["name"])))}
    known = {p["id"] for p in info["parts"]}
    todo = sorted((i for i in ids if i in known and f"v{i}" not in have), key=lambda i: order[i])
    if not todo:
        return info
    if len(todo) <= batch or workers <= 1:
        have.update(_mesh_arrays(path, info, todo, log))
    else:
        nb = -(-len(todo) // batch)
        queue = [todo[k * len(todo) // nb:(k + 1) * len(todo) // nb] for k in range(nb)]
        running: list = []
        done = failed = 0
        t0 = time.time()
        serial = 0
        while queue or running:
            while queue and len(running) < workers:
                b = queue.pop(0)
                serial += 1
                f = out / f"batch{serial}.npz"
                f.unlink(missing_ok=True)
                cmd = [sys.executable, "-u", "-m", "worldstudio.step_parts", "batch", str(path), str(out), "--ids", ",".join(map(str, b)), "--to", str(f)]
                running.append((subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL), f, time.time(), b))
            time.sleep(0.5)
            for r in list(running):
                pr, f, t1, b = r
                if pr.poll() is None and time.time() - t1 > 25.0 + limit * len(b) / batch:  # (a smaller batch: a shorter wait)
                    pr.kill()
                    pr.wait()
                if pr.poll() is None:
                    continue
                running.remove(r)
                if pr.returncode == 0 and f.is_file():
                    have.update(dict(np.load(f)))
                    done += len(b)
                    f.unlink()
                elif len(b) > 1:
                    queue += [b[:len(b) // 2], b[len(b) // 2:]]  # cut in two: the part that hangs is found
                else:
                    failed += 1
                    log(f"part {byid_name(info, b[0])} could not be meshed: left out")
                log(f"{done} of {len(todo)} parts meshed, {failed} left out ({time.time() - t0:.0f} s)")
    for p in info["parts"]:
        if f"f{p['id']}" in have:
            p["tris"] = int(len(have[f"f{p['id']}"]))
    return _save(out, info["parts"], have, info["source"])


def byid_name(info: dict, i: int) -> str:
    return next((p["name"] for p in info["parts"] if p["id"] == i), str(i))


def scan_mesh(path: Path, out: Path, log=print) -> dict:
    """An STL (or another mesh file): one part per mesh of the file."""
    import trimesh

    sc = trimesh.load(str(path))
    geoms = list(sc.geometry.items()) if hasattr(sc, "geometry") else [(path.stem, sc)]
    arrays, parts = {}, []
    for i, (nm, g) in enumerate(geoms):
        if not hasattr(g, "faces") or len(g.faces) == 0:
            continue
        # units: an STL has none: its numbers are taken as mm when the part is under 2 m in them (a robot part in mm is
        # hundreds; in m it is below 2)
        scale = 1e-3 if float(np.max(g.extents)) > 2.0 else 1.0
        arrays[f"v{i}"] = (np.asarray(g.vertices) * scale).astype(np.float32)
        arrays[f"f{i}"] = np.asarray(g.faces, np.int32)
        arrays[f"s{i}"] = np.zeros(len(g.faces), np.int32)
        e = np.asarray(g.extents) * scale * 1e3
        bb = np.concatenate([g.bounds[0], g.bounds[1]]) * scale * 1e3
        vol = abs(float(g.volume)) * scale ** 3 * 1e6 if g.is_watertight else 0.0
        parts.append(dict(id=i, tag=i, name=str(nm), group="", vol_cm3=round(vol, 3), kind=_kind(str(nm), vol) if vol else "part",
                          ext_mm=[round(float(x), 1) for x in e], bbox_mm=[round(float(x), 1) for x in bb], tris=int(len(g.faces))))
    log(f"read {path.name}: {len(parts)} meshes")
    return _save(out, parts, arrays, str(path))


def _save(out: Path, parts: list, arrays: dict, src: str) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "meshes.npz", **arrays)
    info = dict(source=src, parts=parts, made=time.time())
    (out / "parts.json").write_text(json.dumps(info))
    return info


def main(argv=None) -> int:
    import argparse

    ap = argparse.ArgumentParser(prog="worldstudio.step_parts")
    ap.add_argument("cmd", choices=["scan", "mesh", "batch"])
    ap.add_argument("file")
    ap.add_argument("out")
    ap.add_argument("--size", type=float)
    ap.add_argument("--ids", default="", help="mesh: the parts' ids, comma separated")
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--to", default="")
    a = ap.parse_args(argv)
    p = Path(a.file)
    t = time.time()
    if a.cmd == "batch":  # one batch of a many-part mesh (a process of mesh's)
        info = json.loads((Path(a.out) / "parts.json").read_text())
        np.savez_compressed(a.to, **_mesh_arrays(p, info, [int(x) for x in a.ids.split(",") if x], log=lambda s: None))
        return 0
    if a.cmd == "mesh":
        info = mesh_step(p, Path(a.out), [int(x) for x in a.ids.split(",") if x], workers=a.workers)
    else:
        from worldstudio import model_source as msrc

        if p.suffix.lower() in (".step", ".stp"):
            info = scan_ocp(p, Path(a.out)) if have_ocp() else scan_step(p, Path(a.out))
        elif p.suffix.lower() == ".urdf":
            info = msrc.scan_urdf(p, Path(a.out), log=lambda s: print(s, flush=True))
        elif p.is_dir():
            info = msrc.scan_stl_dir(p, Path(a.out), log=lambda s: print(s, flush=True))
        else:
            info = msrc.scan_stl_dir(p, Path(a.out), log=lambda s: print(s, flush=True))
    print(f"done: {len(info['parts'])} parts in {time.time() - t:.0f} s", flush=True)
    return 0


# ============================================================ the assembly's axes: bores and shafts
def cylinder_faces(info: dict, npz) -> list[dict]:
    """Every STEP face of the meshed parts that is a cylinder's side (a bore, a shaft, a motor's housing): its part, face, axis,
    a point on it (m), radius (mm), area (mm²) and its extent along the axis (m). Faces with few triangles and small arcs (fillets:
    their normals span under about 120 degrees) are left out."""
    out = []
    kinds = {p["id"]: p.get("kind", "part") for p in info["parts"]}
    for key in npz.files:
        if key[0] != "v":
            continue
        pid = int(key[1:])
        if f"s{pid}" not in npz.files:
            continue
        v, f, sid = npz[key].astype(float), npz[f"f{pid}"], npz[f"s{pid}"]
        order = np.argsort(sid, kind="stable")
        sids, starts = np.unique(sid[order], return_index=True)
        for face, idx in zip(sids, np.split(order, starts[1:])):
            if len(idx) < 6:
                continue
            P = v[f[idx]]
            n3 = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
            area = 0.5 * np.linalg.norm(n3, axis=1)
            tot = float(area.sum())
            if tot < 1e-9:
                continue
            c = (P.mean(1) * area[:, None]).sum(0) / tot
            nrm = n3.sum(0) / max(float(np.linalg.norm(n3.sum(0))), 1e-12)
            fit = PartsView._axis_of(P, n3, area, c, nrm)
            if fit.get("kind") != "cylinder" or not (0.5 <= fit["radius_mm"] <= 400):
                continue
            a, cc = np.asarray(fit["axis"], float), np.asarray(fit["axis_centre"], float)
            t = (P.reshape(-1, 3) - cc) @ a
            out.append({"part": pid, "face": int(face), "axis": a.tolist(), "point": cc.tolist(), "r": fit["radius_mm"], "area": round(tot * 1e6, 2),
                        "lo": float(t.min()), "hi": float(t.max()), "small": kinds.get(pid) == "small"})
    return out


AXIS_NAMES = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def group_axes(faces: list[dict], min_d_mm: float = 0.0, small: bool = False, angle_deg: float = 2.0, tol_mm: float = 1.0, limit: int = 400) -> list[dict]:
    """The cylinder faces on one line (within `angle_deg` and `tol_mm`) as one axis: coaxial bores, shafts and housings of several
    parts together (a joint's axis is usually such a line: the motor, its bearing, the next link's bore). Largest area first."""
    fs = [x for x in faces if 2 * x["r"] >= min_d_mm and (small or not x["small"])]
    fs.sort(key=lambda x: -x["area"])
    cos_t, tol = np.cos(np.radians(angle_deg)), tol_mm * 1e-3
    groups = []
    for x in fs:
        a, c = np.asarray(x["axis"], float), np.asarray(x["point"], float)
        a = a if a[np.argmax(np.abs(a))] > 0 else -a
        for g in groups:
            if abs(float(a @ g["a"])) >= cos_t:
                d = c - g["c"]
                if np.linalg.norm(d - (d @ g["a"]) * g["a"]) < tol:
                    w = x["area"]
                    g["sa"] += (a if a @ g["a"] > 0 else -a) * w
                    g["a"] = g["sa"] / np.linalg.norm(g["sa"])
                    t0 = (c - g["c"]) @ g["a"]
                    g["lo"], g["hi"] = min(g["lo"], t0 + x["lo"]), max(g["hi"], t0 + x["hi"])
                    g["area"] += w
                    g["parts"].add(x["part"])
                    g["faces"].append([x["part"], x["face"]])
                    g["r"].add(round(x["r"], 1))
                    break
        else:
            groups.append({"a": a, "sa": a * x["area"], "c": c, "lo": x["lo"], "hi": x["hi"], "area": x["area"], "parts": {x["part"]},
                           "faces": [[x["part"], x["face"]]], "r": {round(x["r"], 1)}})
    out = []
    for g in groups[:limit]:
        a = g["a"]
        mid = g["c"] + a * (g["lo"] + g["hi"]) / 2
        name = next((n for n, d in AXIS_NAMES.items() if float(a @ np.asarray(d, float)) > np.cos(np.radians(1.0))), "")
        out.append({"axis": [round(float(t), 5) for t in a], "origin_mm": [round(float(t) * 1e3, 2) for t in mid], "length_mm": round((g["hi"] - g["lo"]) * 1e3, 1),
                    "diameters_mm": sorted(round(2 * r, 1) for r in g["r"]), "parts": sorted(g["parts"]), "faces": g["faces"], "area_mm2": round(g["area"], 1),
                    "along": name})
    return out


# ============================================================ in the studio: the parts in the 3D view
class PartsView:
    """The scanned parts as meshes of the studio's viser scene (under /cadparts), clicks choosing them."""

    def __init__(self, scene):
        self.scene = scene
        self.server = scene.server
        self.info: dict | None = None
        self.npz = None
        self.handles: dict[int, object] = {}
        self.selected: list[int] = []
        self.shown: list[int] = []
        self.saved_display: dict | None = None
        self.hits = 0  # clicks seen (a test of the wiring)
        self.mode: str | None = None  # None: a click chooses a part; a key ("support", "load0"...): it picks faces for it
        self.picks: dict[str, list[int]] = {}  # key -> STEP face tags of the part analysed
        self.pick_part: int | None = None  # the part the study is of; its assembly (other parts bonded to it) is in `members`
        self.members: set[int] = set()
        self.key_part: dict[str, int] = {}  # a pick key's part, when it is not the study's own part
        self.overlays: dict[str, object] = {}
        self.bore = True  # a click on a bore's wall picks the whole wall (every face of that cylinder)
        self._cyl: dict = {}
        self.jpicks: dict[str, list] = {}  # joint axes: the faces (part, face) picked for each joint key
        self.jinfo: dict[str, dict] = {}
        self.jhandles: dict[str, list] = {}
        self.labels: dict[str, object] = {}
        self.pickinfo: dict[str, dict] = {}
        self.arrows: list = []
        self.loadvec: list = []
        self.axes = None
        self.result = None
        self.ghost = None  # the original shape, faint, beside a deformed result
        self.shift = None  # (KD-tree of the skin's vertices, their displacements x scale): the loads' arrows follow the deformation
        self.loads_off = False  # a mode shape has no loads to show
        self.points: dict = {}
        self.point_face = False
        self.result_mesh = None
        self.result_vals = {}
        self.legend = None
        self.probe = None
        self.probe_handles: list = []
        self.offsets: dict[int, tuple] = {}   # the exploded view: each part's shift (m); empty: as built
        self.explode_state = {"amount": 0.0, "parts": 0.0, "by": "subs"}
        self.tint: dict[int, tuple] = {}   # a part's own colour (the robot builder colours each link's parts)
        self.see_through = False   # the parts not chosen drawn faint (the chosen ones solid)
        self.axis_handles: list = []   # the robot builder's joint axes (arrows)
        self.cand_handles: list = []   # the detected axes (the axis viewer's lines)

    def explode(self, groups: dict, amount: float, parts: float = 0.0, parents: dict | None = None, axes: dict | None = None,
                own: dict | None = None, by: str = "subs") -> dict:
        """The parts pulled apart in the one 3D view, at two levels (as the BOM check's exploded page had them):
        groups {part id: its group}: a sub-assembly (by "subs"), or a robot link (by "links").
          amount  the groups apart: sub-assemblies out from the assembly's middle (amount x their distance); links along the chain,
                  each from its parent: along its joint's axis when axes gives it ({link: (point m, unit axis)}: out of its bearing,
                  amount x 30 % of the assembly's size a joint) else from the parent's middle (amount x their distance)
          parts   each part out from its group's middle (parts x its distance)
          own     {part id: (unit direction, distance m)}: a part with a direction of its own moves along it, distance at amount 1
                  (amount x distance), instead of out from its group's middle
        0, 0: as built. Picking faces needs the parts as built (a pick mode sets it back)."""
        amount, parts = float(max(0.0, min(amount, 3.0))), float(max(0.0, min(parts, 3.0)))
        self.offsets = {}
        self.explode_state = {"amount": amount, "parts": parts, "by": by, "own": len(own or {})}
        if self.info is not None and (amount > 0 or parts > 0):
            rows = {p["id"]: p for p in self.info["parts"]}
            pc, w = {}, {}
            for pid in groups:
                p = rows.get(int(pid))
                if p is not None and p.get("bbox_mm"):
                    b = np.asarray(p["bbox_mm"], float) * 1e-3
                    pc[int(pid)], w[int(pid)] = (b[:3] + b[3:]) / 2, max(float(p.get("vol_cm3") or 0.0), 1e-3)
            mid, ws = {}, {}
            for pid, g in groups.items():
                if int(pid) in pc:
                    mid[g] = mid.get(g, 0.0) + w[int(pid)] * pc[int(pid)]
                    ws[g] = ws.get(g, 0.0) + w[int(pid)]
            mid = {g: mid[g] / ws[g] for g in mid}
            allp = np.array(list(pc.values())) if pc else np.zeros((1, 3))
            size = float(np.linalg.norm(allp.max(0) - allp.min(0))) or 0.1
            shift: dict = {}
            if parents is not None:
                def go(g, depth=0):
                    if g in shift or depth > 50:
                        return shift.get(g, np.zeros(3))
                    par = parents.get(g)
                    if par is None or par not in mid:
                        shift[g] = np.zeros(3)
                        return shift[g]
                    ax = (axes or {}).get(g)
                    if ax is not None:
                        pt, d = np.asarray(ax[0], float), np.asarray(ax[1], float)
                        d = d / (np.linalg.norm(d) or 1.0)
                        sgn = np.sign(np.dot(mid[g] - pt, d)) or 1.0   # away from the parent, out of its bearing
                        step = amount * 0.3 * size * sgn * d
                    else:
                        step = amount * (mid[g] - mid[par])
                    shift[g] = go(par, depth + 1) + step
                    return shift[g]
                for g in mid:
                    go(g)
            elif mid:
                c = sum(ws[g] * mid[g] for g in mid) / sum(ws.values())
                shift = {g: amount * (mid[g] - c) for g in mid}
            for pid, g in groups.items():
                pid = int(pid)
                if pid not in pc or g not in shift:
                    continue
                o = (own or {}).get(pid)
                mine = amount * np.asarray(o[0], float) * float(o[1]) if o is not None else parts * (pc[pid] - mid[g])
                self.offsets[pid] = tuple(float(x) for x in shift[g] + mine)
        for pid, h in self.handles.items():
            h.position = self.offsets.get(pid, (0.0, 0.0, 0.0))
        return dict(self.explode_state)

    def load(self, folder: Path) -> None:
        self.clear()
        self.enable_rect()
        self.info = json.loads((folder / "parts.json").read_text())
        self.npz = np.load(folder / "meshes.npz")
        self.selected = []

    def refresh(self, folder: Path) -> None:
        """The meshes written again (a URDF model at another pose): the shown parts redrawn at their new places, the picks with them."""
        self.hide_result()
        self.info = json.loads((folder / "parts.json").read_text())
        self.npz = np.load(folder / "meshes.npz")
        for pid in list(self.handles):
            vis = self.handles[pid].visible
            if f"v{pid}" in self.npz.files:
                self._add(pid)
                self.handles[pid].visible = vis
        for k in list(self.picks):
            self._overlay(k)
        self.draw_loads()

    def enable_rect(self) -> None:
        """Shift + drag a box in the 3D view chooses the parts whose middle is inside it (Ctrl+Shift adds them to the choice)."""
        if getattr(self, "_rect_on", False):
            return
        self._rect_on = True
        for mod in ("shift", "cmd/ctrl+shift"):   # (viser's names: Ctrl or Cmd with Shift)
            try:
                self.server.scene.on_rect_select(modifier=mod)(lambda e, _m=mod: self._rect(e, _m))
            except Exception:  # noqa: BLE001  (an older viser: no box selection)
                pass

    def _rect(self, event, mod: str) -> None:
        if self.info is None or self.npz is None or self.mode is not None:
            return
        cam = event.client.camera
        w, x, y, z = (float(q) for q in cam.wxyz)
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        pos = np.asarray(cam.position, float)
        t = np.tan(float(cam.fov) / 2.0)
        asp = float(cam.aspect)
        (u0, v0), (u1, v1) = event.screen_min, event.screen_max
        hit = []
        for pid in self.shown:
            if f"v{pid}" not in self.npz.files:
                continue
            V = self.npz[f"v{pid}"].astype(float)
            V = V[:: max(1, len(V) // 400)]
            pc = (V - pos) @ R  # in the camera's frame (x right, y down, z forward)
            ok = pc[:, 2] > 1e-6
            if not ok.any():
                continue
            u = 0.5 + 0.5 * pc[ok, 0] / (pc[ok, 2] * t * asp)
            v = 0.5 + 0.5 * pc[ok, 1] / (pc[ok, 2] * t)
            inside = (u >= u0) & (u <= u1) & (v >= v0) & (v <= v1)
            if inside.mean() >= 0.5:  # (most of the part is in the box)
                hit.append(pid)
        self.select(hit, "add" if "ctrl" in mod else "set")

    def _color(self, pid: int):
        if pid in self.selected:
            return SELECTED
        if pid in self.tint:
            return self.tint[pid]
        return COLORS.get(self.info["parts"][self._row(pid)]["kind"], COLORS["part"])

    def _row(self, pid: int) -> int:
        return next(k for k, p in enumerate(self.info["parts"]) if p["id"] == pid)

    def _add(self, pid: int) -> None:
        old = self.handles.pop(pid, None)
        if old is not None:
            old.remove()
        v, f = self.npz[f"v{pid}"], self.npz[f"f{pid}"]
        if getattr(self, "group", None) is None:
            self.group = self.server.scene.add_frame("/cadparts", show_axes=False, visible=not getattr(self, "sim_view", False))
        h = self.server.scene.add_mesh_simple(f"/cadparts/p{pid}", v, f, color=self._color(pid), side="double", flat_shading=False,
                                              position=self.offsets.get(pid, (0.0, 0.0, 0.0)), opacity=self._opacity(pid))
        h.on_click(lambda e, _p=pid: self._clicked(_p, e))
        self.handles[pid] = h

    def _opacity(self, pid: int) -> float:
        return 0.15 if self.see_through and self.selected and pid not in self.selected else 1.0

    def set_tint(self, tint: dict | None) -> None:
        """Each part's own colour ({id: (r, g, b)}); None or {}: the colours by kind again."""
        before = set(self.tint)
        self.tint = {int(k): tuple(int(c) for c in v[:3]) for k, v in (tint or {}).items()}
        for pid in before | set(self.tint):
            if pid in self.handles:
                self.handles[pid].color = self._color(pid)

    def set_see_through(self, on: bool) -> None:
        self.see_through = bool(on)
        for pid, h in self.handles.items():
            h.opacity = self._opacity(pid)

    def _size(self) -> float:
        bb = np.array([p["bbox_mm"] for p in self.info["parts"]], float) * 1e-3
        return max(float(np.linalg.norm(bb[:, 3:].max(0) - bb[:, :3].min(0))), 0.05)

    def show_candidates(self, items: list[dict]) -> None:
        """The axis viewer's axes as lines along their bores (a little longer): [{axis, origin_mm, length_mm, label, active}]."""
        for h in getattr(self, "cand_handles", []):
            h.remove()
        self.cand_handles = []
        if not items or not self.info:
            return
        size = self._size()
        for k, it in enumerate(items):
            a = np.asarray(it.get("axis") or [0, 0, 1], float)
            if np.linalg.norm(a) < 1e-9:
                continue
            a = a / np.linalg.norm(a)
            c = np.asarray(it.get("origin_mm") or [0, 0, 0], float) * 1e-3
            half = max(float(it.get("length_mm") or 0) * 1e-3 / 2 + size * 0.04, size * 0.06)
            col = (220, 30, 60) if it.get("active") else (20, 170, 200)
            self.cand_handles.append(self.server.scene.add_line_segments(f"/cadparts/cax{k}", np.array([[c - a * half, c + a * half]]), colors=col,
                                                                         line_width=5.0 if it.get("active") else 2.5))
            if it.get("label"):
                self.cand_handles.append(self.server.scene.add_label(f"/cadparts/cax{k}_l", str(it["label"]), position=tuple(c + a * half)))

    def show_axes(self, items: list[dict]) -> None:
        """The robot builder's joint axes as arrows: [{axis, origin_mm, label, active}]; [] removes them."""
        for h in self.axis_handles:
            h.remove()
        self.axis_handles = []
        if not items or not self.info:
            return
        size = self._size()
        for k, it in enumerate(items):
            a = np.asarray(it.get("axis") or [0, 0, 1], float)
            if np.linalg.norm(a) < 1e-9:
                continue
            a = a / np.linalg.norm(a)
            c = np.asarray(it.get("origin_mm") or [0, 0, 0], float) * 1e-3
            col = (235, 90, 30) if it.get("active") else (60, 160, 230)
            ln = size * (0.22 if it.get("active") else 0.14)
            segs = [[c - a * ln * 0.5, c]] + self._arrow(c + a * ln, a, ln, ln * 2.2)   # (the head: 15 % of the arrow)
            self.axis_handles.append(self.server.scene.add_line_segments(f"/cadparts/jaxis{k}", np.array(segs), colors=col,
                                                                         line_width=5.0 if it.get("active") else 3.0))
            self.axis_handles.append(self.server.scene.add_icosphere(f"/cadparts/jaxis{k}_o", radius=size * 0.008, position=tuple(c), color=col))
            if it.get("label"):
                self.axis_handles.append(self.server.scene.add_label(f"/cadparts/jaxis{k}_l", str(it["label"]), position=tuple(c + a * ln * 1.05)))

    def _clicked(self, pid: int, event) -> None:
        self.hits += 1
        if self.mode is not None:
            self._pick_face(pid, event)
            return
        mod = getattr(event, "modifier", None)
        add = bool(mod) and any(m in str(mod).lower() for m in ("ctrl", "shift", "meta"))
        self.select([pid], "toggle" if add else "set")

    PICK_COLORS = {"support": (40, 110, 230), "load": (225, 45, 45)}

    def _pick_face(self, pid: int, event) -> None:
        """The STEP face under the click (the camera ray against the part's mesh) added to (or removed from) the picks of the mode."""
        import trimesh

        if self.mode and self.mode.startswith("jax"):  # a joint's bore or flange: faces of any part
            return self._pick_joint(pid, event)
        if self.pick_part is not None and pid != self.pick_part and pid not in self.members:
            return  # the faces are of the part analysed, or of a part of its assembly
        v, f, sid = self.npz[f"v{pid}"].astype(float), self.npz[f"f{pid}"], self.npz[f"s{pid}"]
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        try:
            loc, _, tri = trimesh.Trimesh(v, f, process=False).ray.intersects_location([o], [d], multiple_hits=False)
        except Exception:  # noqa: BLE001 (no ray backend: the nearest face centre to the ray)
            loc, tri = [], []
        if len(tri) == 0:
            return
        face = int(sid[int(tri[0])])
        if self.mode.startswith(("pt", "aim")):  # a point on the surface: its place and the surface's normal there
            tr = trimesh.Trimesh(v, f, process=False)
            nrm = tr.face_normals[int(tri[0])]
            self.points[self.mode] = {"p": [round(float(x), 6) for x in loc[0]], "n": [round(float(x), 4) for x in nrm], "face": face}
            if self.mode.startswith("pt") and self.point_face:  # a point force acts on the face under it
                self.picks[f"load{self.mode[2:]}"] = [face]
                self._overlay(f"load{self.mode[2:]}")
            if self.pick_part is None:
                self.pick_part = pid
            self._axes()
            self.draw_loads()
            return
        cur = self.picks.setdefault(self.mode, [])
        if cur and self.key_part.get(self.mode, self.pick_part) != pid:
            cur.clear()  # one pick key (a support, a load) is on one part: a face of another starts it again
        if pid == self.pick_part:
            self.key_part.pop(self.mode, None)
        else:
            self.key_part[self.mode] = pid
        group = self._bore_group(pid, face) if self.bore else [face]
        if face in cur:
            for g in group:
                if g in cur:
                    cur.remove(g)
        else:
            cur.extend(g for g in group if g not in cur)
        if self.pick_part is None:
            self.pick_part = pid
        self._overlay(self.mode)
        self._axes()

    def _axes(self) -> None:
        """The STEP's own x, y, z axes at the part (red, green, blue), so the force and moment directions can be read."""
        if self.axes is not None:
            self.axes.remove()
            self.axes = None
        if self.pick_part is None:
            return
        bb = self.info["parts"][self._row(self.pick_part)]["bbox_mm"]
        size = float(max(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])) * 1e-3
        self.axes = self.server.scene.add_frame("/cadparts/axes", axes_length=max(size * 0.45, 0.02), axes_radius=max(size * 0.012, 0.0006),
                                                position=(bb[0] * 1e-3, bb[1] * 1e-3, bb[2] * 1e-3), origin_radius=max(size * 0.02, 0.001))

    def _overlay(self, key: str) -> None:
        old = self.overlays.pop(key, None)
        if old is not None:
            old.remove()
        old = self.labels.pop(key, None)
        if old is not None:
            old.remove()
        faces = self.picks.get(key) or []
        self.pickinfo.pop(key, None)
        if not faces or self.pick_part is None:
            self.draw_loads()
            return
        pid = self.key_part.get(key, self.pick_part)
        v, f, sid = self.npz[f"v{pid}"], self.npz[f"f{pid}"], self.npz[f"s{pid}"]
        sel = f[np.isin(sid, faces)]
        if len(sel) == 0:
            return
        col = self.PICK_COLORS["support" if key.startswith("support") else "load"]
        # the node being picked is solid; the others stay in the view but faint, so one click never looks like two selections
        active = key == self.mode or self.mode is None
        if self.result is None:  # (under a result the highlight would lie on the same surface as its skin: the two fight for the pixels)
            h = self.server.scene.add_mesh_simple(f"/cadparts/pick_{key}", v + 0.0, sel, color=col, side="double", flat_shading=True, opacity=None if active else 0.35)
            self.overlays[key] = h
        # where the faces are: centre, mean outward normal, area (for the arrow, the label and the force along the normal)
        P = v[sel].astype(float)
        n3 = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        area = 0.5 * np.linalg.norm(n3, axis=1)
        c = (P.mean(1) * area[:, None]).sum(0) / max(float(area.sum()), 1e-12)
        nrm = (n3 * 0.5).sum(0)
        nrm = nrm / max(float(np.linalg.norm(nrm)), 1e-12)
        self.pickinfo[key] = {"centre": [round(float(x), 6) for x in c], "normal": [round(float(x), 4) for x in nrm],
                              "area_mm2": round(float(area.sum()) * 1e6, 1), **self._axis_of(P, n3, area, c, nrm)}
        name = "support" if key == "support" else "load " + str(int(key[4:]) + 1)
        self.labels[key] = self.server.scene.add_label(f"/cadparts/lab_{key}", name, position=tuple(c))
        self.draw_loads()

    def _bore_group(self, pid: int, face: int) -> list[int]:
        """The faces that make up the bore (or shaft) this face is a piece of: the faces whose normals are all across the same axis and
        whose points all lie at the same radius from it (a bore the STEP splits in halves, or a pin with a flat). Just the face if it is
        not a cylinder's side."""
        v, f, sid = self.npz[f"v{pid}"].astype(float), self.npz[f"f{pid}"], self.npz[f"s{pid}"]
        key = (pid, "tab")
        if key not in self._cyl:
            tab = {}
            for fc in np.unique(sid):
                P = v[f[sid == fc]]
                n3 = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
                area = 0.5 * np.linalg.norm(n3, axis=1)
                tab[int(fc)] = (P, n3 / np.maximum(np.linalg.norm(n3, axis=1, keepdims=True), 1e-12), area)
            self._cyl[key] = tab
        tab = self._cyl[key]
        P, nn, area = tab[int(face)]
        w_ = area / max(float(area.sum()), 1e-12)
        w, V = np.linalg.eigh((nn.T * w_) @ nn)
        if w[0] > 0.02 or w[2] > 0.98:  # not a cylinder's side (a plane, a sphere, a freeform)
            return [int(face)]
        a = V[:, 0]
        G = P.mean(1)
        u, vv = V[:, 1], V[:, 2]
        x, y = G @ u, G @ vv
        A = np.stack([2 * x, 2 * y, np.ones_like(x)], 1) * np.sqrt(w_)[:, None]
        sol = np.linalg.lstsq(A, (x ** 2 + y ** 2) * np.sqrt(w_), rcond=None)[0]
        c2 = np.array([sol[0], sol[1]])
        rad = float(np.sqrt(max(sol[2] + c2 @ c2, 0)))
        if rad < 1e-6:
            return [int(face)]
        tol = max(0.02 * rad, 5e-5)
        out = []
        for fc, (Q, qn, qa) in tab.items():
            if float(np.abs(qn @ a).max()) > 0.05:  # a normal along the axis: not the side
                continue
            d = np.hypot(Q.reshape(-1, 3) @ u - c2[0], Q.reshape(-1, 3) @ vv - c2[1])
            if np.abs(d - rad).max() < tol:
                out.append(int(fc))
        return out or [int(face)]

    @staticmethod
    def _axis_of(P, n3, area, centre, normal) -> dict:  # noqa: D401
        """What the picked faces are: a flat flange (axis = its normal, through its centre), a bore or a shaft (the cylinder's
        axis through the fitted circle's centre), or something else; the joint's rotation axis when it is one of the first two."""
        nn = n3 / np.maximum(np.linalg.norm(n3, axis=1, keepdims=True), 1e-12)
        w_ = area / max(float(area.sum()), 1e-12)
        w, V = np.linalg.eigh((nn.T * w_) @ nn)
        if w[2] > 0.9:  # all normals one way: a plane
            return {"kind": "plane", "axis": [round(float(x), 4) for x in normal], "axis_centre": [round(float(x), 6) for x in centre]}
        if w[0] < 0.08 and w[1] > 0.25:  # no normal along one direction: a cylinder's side
            a = V[:, 0]
            a = a if a[np.argmax(np.abs(a))] > 0 else -a
            G = P.mean(1)
            u, v = V[:, 1], V[:, 2]
            x, y = G @ u, G @ v
            A = np.stack([2 * x, 2 * y, np.ones_like(x)], 1) * np.sqrt(w_)[:, None]
            sol = np.linalg.lstsq(A, (x ** 2 + y ** 2) * np.sqrt(w_), rcond=None)[0]
            cx, cy = float(sol[0]), float(sol[1])
            rad = float(np.sqrt(max(sol[2] + cx ** 2 + cy ** 2, 0)))
            cc = cx * u + cy * v + float(w_ @ (G @ a)) * a
            return {"kind": "cylinder", "axis": [round(float(t), 4) for t in a], "axis_centre": [round(float(t), 6) for t in cc], "radius_mm": round(rad * 1e3, 2)}
        return {"kind": "other"}

    @staticmethod
    def _arrow(tip, d, length, size, tail=True):
        """Line segments of an arrow whose tip is at `tip`, pointing along d, with a head."""
        d = np.asarray(d, float) / max(float(np.linalg.norm(d)), 1e-12)
        side = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
        side = side / max(float(np.linalg.norm(side)), 1e-12) * size * 0.035
        head = tip - d * size * 0.07
        return [[tip - d * length, tip], [tip, head + side], [tip, head - side], [tip, head + np.cross(d, side) / max(float(np.linalg.norm(side)), 1e-12) * size * 0.035],
                [tip, head - np.cross(d, side) / max(float(np.linalg.norm(side)), 1e-12) * size * 0.035]]

    def _pick_joint(self, pid: int, event) -> None:
        """A click for a joint's axis: the face under it (of any part) toggled in the joint's picks, the axis fitted again."""
        import trimesh

        v, f, sid = self.npz[f"v{pid}"].astype(float), self.npz[f"f{pid}"], self.npz[f"s{pid}"]
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        try:
            _, _, tri = trimesh.Trimesh(v, f, process=False).ray.intersects_location([o], [d], multiple_hits=False)
        except Exception:  # noqa: BLE001
            return
        if len(tri) == 0:
            return
        key, item = self.mode, [int(pid), int(sid[int(tri[0])])]
        cur = self.jpicks.setdefault(key, [])
        if item in cur:
            cur.remove(item)
        else:
            cur.append(item)
        self._joint_overlay(key)

    def _joint_overlay(self, key: str) -> None:
        for h in self.jhandles.pop(key, []):
            h.remove()
        self.jinfo.pop(key, None)
        items = self.jpicks.get(key) or []
        if not items:
            return
        Ps, Vs, Fs = [], [], []
        for pid, face in items:
            v, f, sid = self.npz[f"v{pid}"], self.npz[f"f{pid}"], self.npz[f"s{pid}"]
            sel = f[sid == face]
            Ps.append(v[sel].astype(float))
            Vs.append(v)
            Fs.append(sel)
        P = np.concatenate(Ps)
        n3 = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        area = 0.5 * np.linalg.norm(n3, axis=1)
        c = (P.mean(1) * area[:, None]).sum(0) / max(float(area.sum()), 1e-12)
        nrm = n3.sum(0) / max(float(np.linalg.norm(n3.sum(0))), 1e-12)
        info = self._axis_of(P, n3, area, c, nrm)
        info["faces"] = len(items)
        self.jinfo[key] = info
        hs = []
        for (pid, face), sel in zip(items, Fs):
            hs.append(self.server.scene.add_mesh_simple(f"/cadparts/{key}_f{pid}_{face}", Vs[items.index([pid, face])] + 0.0, sel, color=(60, 200, 110), side="double", flat_shading=True))
        if info.get("axis"):
            a, cc = np.asarray(info["axis"], float), np.asarray(info["axis_centre"], float)
            ext = max(float(np.ptp(P, axis=0).max()), 0.02) * 1.2
            hs.append(self.server.scene.add_line_segments(f"/cadparts/{key}_axis", np.array([[cc - a * ext, cc + a * ext]]), colors=(60, 200, 110), line_width=4.0))
            hs.append(self.server.scene.add_icosphere(f"/cadparts/{key}_c", radius=ext * 0.04, position=tuple(cc), color=(60, 200, 110)))
            hs.append(self.server.scene.add_label(f"/cadparts/{key}_lab", f"joint {int(key[3:])}", position=tuple(cc)))
        self.jhandles[key] = hs

    def clear_joint(self, key: str | None = None) -> None:
        for k in ([key] if key else list(self.jhandles) + list(self.jpicks)):
            for h in self.jhandles.pop(k, []):
                h.remove()
            self.jpicks.pop(k, None)
            self.jinfo.pop(k, None)

    def _clear_ghost(self) -> None:
        if self.ghost is not None:
            self.ghost.remove()
            self.ghost = None

    def _set_ghost(self, v, f, on: bool) -> None:
        self._clear_ghost()
        if on:
            self.ghost = self.server.scene.add_mesh_simple("/cadparts/ghost", np.asarray(v, float), np.asarray(f), color=(170, 180, 195), side="double",
                                                           flat_shading=True, opacity=0.22)

    def _at(self, p):
        """A place on the part where the deformed shape is drawn: the point moved with the skin's displacement there."""
        p = np.asarray(p, float)
        if self.shift is None:
            return p
        tree, du = self.shift
        return p + du[int(tree.query(p)[1])]

    def draw_loads(self, loads: list | None = None) -> None:
        """The loads in the 3D view: an arrow at the place the force acts along it, a ring round the axis of a torque, small
        arrows over the faces of a pressure; a marker at a picked point and a line from it to the faces that carry it."""
        if loads is not None:
            self.loadvec = loads
        for h in self.arrows:
            h.remove()
        self.arrows = []
        if self.pick_part is None or self.loads_off:
            return
        bb = self.info["parts"][self._row(self.pick_part)]["bbox_mm"]
        size = float(max(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])) * 1e-3
        red, grey, orange = (225, 45, 45), (150, 160, 175), (255, 160, 20)

        def add(name, seg, col, w=4.0):
            self.arrows.append(self.server.scene.add_line_segments(f"/cadparts/{name}", np.asarray(seg, float), colors=col, line_width=w))

        pid = self.pick_part
        for k, L in enumerate(self.loadvec):
            kind = L.get("type", "force")
            info = self.pickinfo.get(f"load{k}")
            pt = self.points.get(f"pt{k}")
            F = np.asarray(L.get("force") or [0, 0, 0], float)
            M = np.asarray(L.get("moment") or [0, 0, 0], float)
            if pt is not None:
                self.arrows.append(self.server.scene.add_icosphere(f"/cadparts/pt{k}", radius=size * 0.012, position=tuple(self._at(pt["p"])), color=red))
            if kind == "pressure":
                if info is None or not L.get("pressure"):
                    continue
                faces = self.picks.get(f"load{k}") or []
                kp = self.key_part.get(f"load{k}", pid)
                v, f, sid = self.npz[f"v{kp}"].astype(float), self.npz[f"f{kp}"], self.npz[f"s{kp}"]
                tri = np.flatnonzero(np.isin(sid, faces))
                if len(tri) == 0:
                    continue
                tri = tri[np.linspace(0, len(tri) - 1, min(len(tri), 14)).astype(int)]
                P = v[f[tri]]
                nrm = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
                nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
                sgn = -1.0 if float(L["pressure"]) > 0 else 1.0  # a pressure pushes in: the arrows point into the part
                seg = []
                for c, n_ in zip(P.mean(1), nrm):
                    seg += self._arrow(self._at(c), sgn * n_, size * 0.12, size * 0.6)
                add(f"press{k}", seg, red, 2.5)
                continue
            if kind == "torque":
                if np.linalg.norm(M) < 1e-12:
                    continue
                ap = L.get("axis_point")
                c = np.asarray(ap, float) if ap else (np.asarray(info["centre"], float) if info is not None else None)
                if c is None:
                    continue
                c = self._at(c)
                ax = M / np.linalg.norm(M)
                u = np.cross(ax, [0, 0, 1.0] if abs(ax[2]) < 0.9 else [1.0, 0, 0])
                u /= np.linalg.norm(u)
                w = np.cross(ax, u)
                R = float(info["radius_mm"]) * 1e-3 * 1.35 if info is not None and info.get("radius_mm") else size * 0.13
                ang = np.linspace(0.3, 2 * np.pi - 0.3, 28)
                ring = np.array([c + R * (np.cos(a) * u + np.sin(a) * w) for a in ang])
                seg = [[ring[i], ring[i + 1]] for i in range(len(ring) - 1)]
                tipd = ring[-1] - ring[-2]
                seg += self._arrow(ring[-1], tipd, 0.0, size * 0.7)[1:]
                add(f"torque{k}", seg, orange)
                add(f"axis{k}", [[c - ax * max(R, size * 0.1) * 1.6, c + ax * max(R, size * 0.1) * 1.6]], grey, 2.0)
                self.arrows.append(self.server.scene.add_icosphere(f"/cadparts/axc{k}", radius=size * 0.01, position=tuple(c), color=orange))
                continue
            if np.linalg.norm(F) < 1e-12:
                continue
            d = F / np.linalg.norm(F)
            if kind == "remote" and pt is not None and info is not None:  # a force away from its faces: a line to the faces that carry it
                add(f"link{k}", [[self._at(pt["p"]), self._at(info["centre"])]], grey, 2.0)
            anchor = np.asarray(pt["p"], float) if pt is not None else (np.asarray(info["centre"], float) if info is not None else None)
            if anchor is None:
                continue
            anchor = self._at(anchor)
            add(f"arrow{k}", self._arrow(anchor, d, size * 0.33, size), red)

    def set_pick(self, mode: str | None, part: int | None = None, point_face: bool = False, bore: bool | None = None) -> None:
        if bore is not None:
            self.bore = bool(bore)
        self.mode = mode or None
        self.point_face = bool(point_face)
        if self.mode and self.offsets:   # faces are picked on the parts as built
            self.explode({}, 0.0, by=self.explode_state.get("by", "subs"))
        if self.mode and self.mode != "probe" and self.result is not None:
            self.hide_result()  # the stress skin would take the clicks: picking is on the plain part
        if part is not None:
            self.pick_part = int(part)
        for k in list(self.picks):  # redraw: the active node solid, the rest faint
            if self.pick_part is not None:
                self._overlay(k)

    def picks_as_centres(self) -> dict:
        """The picked faces as (centre x, y, z in mm, area mm2): a study saved with them finds its faces again."""
        if self.pick_part is None or f"c{self.pick_part}" not in self.npz.files:
            return {}
        out = {}
        for k, v in self.picks.items():
            pid = self.key_part.get(k, self.pick_part)
            if not v or k == "probe" or f"c{pid}" not in self.npz.files:
                continue
            cs, ar = self.npz[f"c{pid}"], self.npz[f"a{pid}"]
            out[k] = [[*map(float, cs[f]), float(ar[f])] for f in v]
        return out

    def restore_picks(self, pid: int, centres: dict, parts: dict | None = None) -> int:
        """Faces back from a saved study: each centre to the nearest face centre of the part (within 0.5 mm); how many found."""
        if f"c{pid}" not in self.npz.files:
            return 0
        self.clear_picks()
        self.pick_part = int(pid)
        n = 0
        for key, rows in centres.items():
            kp = int((parts or {}).get(key, pid))
            if f"c{kp}" not in self.npz.files:
                continue
            cs = self.npz[f"c{kp}"].astype(float)
            if kp != int(pid):
                self.key_part[key] = kp
            faces = []
            for x, y, z, _a in rows:
                d = np.linalg.norm(cs - [x, y, z], axis=1)
                k = int(np.argmin(d))
                if d[k] < 0.5 and k not in faces:
                    faces.append(k)
            if faces:
                self.picks[key] = faces
                self._overlay(key)
                n += len(faces)
        self._axes()
        return n

    def unpick(self, key: str) -> None:
        """The last face picked for `key` taken back."""
        if self.picks.get(key):
            self.picks[key].pop()
            self._overlay(key)

    def clear_picks(self, key: str | None = None) -> None:
        for k in ([key] if key else list(self.picks)):
            self.picks.pop(k, None)
            self.key_part.pop(k, None)
            self.pickinfo.pop(k, None)
            for d in (self.overlays, self.labels):
                old = d.pop(k, None)
                if old is not None:
                    old.remove()
        if key is None:
            self.points.clear()
            self.pick_part = None
            self.key_part.clear()
            self._axes()
        elif key.startswith("load"):
            for pk in ("pt", "aim"):
                self.points.pop(pk + key[4:], None)
        self.draw_loads()

    def restore_points(self, pts: dict) -> None:
        self.points = {k: v for k, v in (pts or {}).items() if isinstance(v, dict) and len(v.get("p", [])) == 3}
        self.draw_loads()

    RAMP = np.array([[0.0, 0.10, 0.20, 0.75], [0.25, 0.0, 0.70, 0.85], [0.5, 0.15, 0.80, 0.25], [0.75, 0.95, 0.85, 0.10], [1.0, 0.90, 0.10, 0.10]])

    def show_result(self, npz_path: Path, pid: int, field: str = "vm", scale: float = 0.0, yield_mpa: float = 215.0,
                    top: float | None = None, crit_label: str = "von Mises stress", ghost: bool = False, combo: int | None = None, section: dict | None = None, hide_ids: list | None = None) -> dict:
        """The part with a result on its skin, smooth between vertices: field vm (von Mises, MPa), disp (displacement
        magnitude, um) or sf (safety factor: yield over stress, red where low); drawn deformed by `scale` times when asked.
        The legend (min, max, unit) comes back."""
        import trimesh

        r = np.load(npz_path)
        sx = f"_{int(combo)}" if combo is not None and f"vmv_{int(combo)}" in r.files else ""  # (a load combination's own fields)
        v, f, uv = r["v"].astype(float), r["f"], r[f"u{sx}"].astype(float)
        vm = r[f"vmv{sx}"].astype(float)
        yv = r["yld"].astype(float) if "yld" in r.files else yield_mpa  # (an assembly: each material's own yield)
        if field == "vm":
            val, unit, lab = vm, "MPa", crit_label
        elif field == "s1" and "s1v" in r.files:
            val, unit, lab = r[f"s1v{sx}"].astype(float), "MPa", "max principal stress (tension)"
        elif field == "disp":
            val, unit, lab = np.linalg.norm(uv, axis=1) * 1e6, "µm", "displacement"
        elif field == "sf":
            val, unit, lab = np.minimum(yv / np.maximum(vm, 1e-9), 100.0), "", "safety factor"
        else:
            raise ValueError("field: vm, s1, disp or sf")
        lo, hi = float(val.min()), float(val.max())
        cap = float(top) if top else (float(np.percentile(val, 99.5)) if field != "sf" else 5.0)
        cap = max(cap, lo + 1e-9)
        x = np.clip((val - lo) / (cap - lo), 0, 1)
        if field == "sf":
            x = 1.0 - np.clip(val / cap, 0, 1)  # low safety factor: red
        rgb = np.stack([np.interp(x, self.RAMP[:, 0], self.RAMP[:, c + 1]) for c in range(3)], 1)
        pos = v + float(scale) * uv
        mesh = trimesh.Trimesh(pos, f, process=False)
        # the skin's triangles come from the volume mesh with any winding: the viewer draws one side only, so those turned inward
        # would be holes. Turn them all outward (the skin is a closed surface).
        if "oriented" not in r.files:  # (older results: turn the triangles outward here; newer ones are turned where the stress is made)
            trimesh.repair.fix_winding(mesh)
            trimesh.repair.fix_inversion(mesh)
        vals = dict(vm=vm, disp=np.linalg.norm(uv, axis=1) * 1e6, sf=np.minimum(yv / np.maximum(vm, 1e-9), 100.0))
        if section and "tet" in r.files:
            mesh, rgb, vals = self._cut(mesh, r["tet"], pos, val, rgb, vals, lo, cap, field, section)
        elif section:
            raise ValueError("solve again: this result was kept without its volume mesh, so it cannot be cut")
        mesh.visual.vertex_colors = np.hstack([(rgb * 255).astype(np.uint8), np.full((len(rgb), 1), 255, np.uint8)])
        old = self.handles.pop(pid, None)
        if old is not None:
            old.remove()
        if self.result is not None:
            self.result.remove()
        self.result = self.server.scene.add_mesh_trimesh(f"/cadparts/result{pid}", mesh)
        self.result_hid = [int(i) for i in (hide_ids or []) if int(i) in self.handles]  # an assembly's other parts are in the skin already
        for i in self.result_hid:
            self.handles[i].visible = False
        for k in list(self.overlays):  # the picked faces' highlights lie on the skin: off while the result is shown (the arrows stay)
            self.overlays.pop(k).remove()
        self.result.on_click(lambda e: self._probe(e))
        self.result_pid, self.result_mesh, self.result_vals = pid, mesh, vals
        self.result_top = cap
        self.loads_off = False
        self.shift = None
        if float(scale) > 0:  # the arrows go with the part: each at the displacement of the skin beside it
            from scipy.spatial import cKDTree

            self.shift = (cKDTree(v), float(scale) * uv)
        self._set_ghost(v, f, ghost and float(scale) > 0)
        self.draw_loads()
        self.legend = {"field": field, "label": lab, "unit": unit, "min": lo, "max": hi, "cap": cap, "scale": float(scale)}
        return self.legend

    def _cut(self, mesh, tets, pos, val, rgb, vals, lo, cap, field, section):
        """The part cut by a plane (an axis, a position 0..1 along the part, a side): the skin clipped on the kept side, closed by the cut
        itself coloured with the field inside (marching tetrahedra over the volume mesh)."""
        import trimesh

        ax = "xyz".index(str(section.get("axis", "x")))
        sgn = -1.0 if section.get("flip") else 1.0
        a0, a1 = float(pos[:, ax].min()), float(pos[:, ax].max())
        p0 = a0 + (a1 - a0) * float(np.clip(section.get("frac", 0.5), 0.0, 1.0))
        d = (pos[:, ax] - p0) * sgn  # the kept side is d <= 0
        N = len(pos)
        ea, eb, et = [], [], []  # the new vertices: a point at t along the edge a-b where the plane crosses it
        cnt_new = [0]

        def new_vertices(a, b):
            t = d[a] / (d[a] - d[b])
            ea.append(a); eb.append(b); et.append(t)
            k = cnt_new[0]
            cnt_new[0] += len(a)
            return N + k + np.arange(len(a))

        def sorted_below_first(ids):  # each row's corners, those on the kept side first
            ab = d[ids] > 0
            o = np.argsort(ab, axis=1, kind="stable")
            return np.take_along_axis(ids, o, 1), ab.sum(1)

        # the skin: triangles wholly kept stay; the ones the plane crosses are cut (a quad or a triangle left)
        F = mesh.faces
        Fs, n_above = sorted_below_first(F)
        keep = [F[n_above == 0]]
        r1 = np.flatnonzero(n_above == 1)  # two below, one above: a quad
        if len(r1):
            b0, b1, a_ = Fs[r1, 0], Fs[r1, 1], Fs[r1, 2]
            e1, e0 = new_vertices(b1, a_), new_vertices(b0, a_)
            keep += [np.stack([b0, b1, e1], 1), np.stack([b0, e1, e0], 1)]
        r2 = np.flatnonzero(n_above == 2)  # one below, two above: a triangle
        if len(r2):
            b0, a0_, a1_ = Fs[r2, 0], Fs[r2, 1], Fs[r2, 2]
            keep += [np.stack([b0, new_vertices(b0, a0_), new_vertices(b0, a1_)], 1)]
        # (cut triangles keep the sense of the triangle they came from)
        cut_orig = np.concatenate([F[r1], F[r1], F[r2]]) if len(r1) or len(r2) else np.zeros((0, 3), np.int64)
        whole = keep[0]
        cut = np.concatenate(keep[1:]) if len(keep) > 1 else np.zeros((0, 3), np.int64)

        # the cap: marching tetrahedra
        T = np.asarray(tets, np.int64)
        above = d[T] > 0
        cnt = above.sum(1)
        sel = np.flatnonzero((cnt > 0) & (cnt < 4))
        ps = above[sel]
        o = np.argsort(~ps, axis=1, kind="stable")
        Tq = np.take_along_axis(T[sel], o, 1)
        cq = ps.sum(1)
        capf = []
        for c, pairs in ((1, [(0, 1), (0, 2), (0, 3)]), (3, [(0, 3), (1, 3), (2, 3)]), (2, [(0, 2), (0, 3), (1, 3), (1, 2)])):
            rows = np.flatnonzero(cq == c)
            if len(rows) == 0:
                continue
            ids = [new_vertices(Tq[rows, i], Tq[rows, j]) for i, j in pairs]
            capf.append(np.stack([ids[0], ids[1], ids[2]], 1))
            if len(pairs) == 4:
                capf.append(np.stack([ids[0], ids[2], ids[3]], 1))
        if not capf:
            raise ValueError("the section plane does not cut the part: move it")
        capf = np.concatenate(capf)
        ea, eb, tr = np.concatenate(ea), np.concatenate(eb), np.concatenate(et)
        P = np.vstack([pos, pos[ea] + tr[:, None] * (pos[eb] - pos[ea])])
        V = {k: np.concatenate([a, a[ea] + tr * (a[eb] - a[ea])]) for k, a in vals.items()}
        vv = np.concatenate([val, val[ea] + tr * (val[eb] - val[ea])])
        x = np.clip((vv - lo) / (cap - lo), 0, 1)
        if field == "sf":
            x = 1.0 - np.clip(vv / cap, 0, 1)
        C = np.vstack([rgb, np.stack([np.interp(x[N:], self.RAMP[:, 0], self.RAMP[:, c + 1]) for c in range(3)], 1)])
        outward = np.zeros(3)
        outward[ax] = sgn  # the kept side's outward direction, across the cut
        nrm = np.cross(P[capf[:, 1]] - P[capf[:, 0]], P[capf[:, 2]] - P[capf[:, 0]])
        capf = np.where((nrm @ outward < 0)[:, None], capf[:, ::-1], capf)
        if len(cut):  # a cut skin triangle faces as the one it came from did
            n_old = np.cross(pos[cut_orig[:, 1]] - pos[cut_orig[:, 0]], pos[cut_orig[:, 2]] - pos[cut_orig[:, 0]])
            n_new = np.cross(P[cut[:, 1]] - P[cut[:, 0]], P[cut[:, 2]] - P[cut[:, 0]])
            cut = np.where(((n_old * n_new).sum(1) < 0)[:, None], cut[:, ::-1], cut)
        faces = np.vstack([whole, cut, capf])
        used = np.unique(faces)
        remap = np.full(len(P), -1, np.int64)
        remap[used] = np.arange(len(used))
        out = trimesh.Trimesh(P[used], remap[faces], process=False)
        return out, C[used], {k: a[used] for k, a in V.items()}

    def show_mode(self, npz_path: Path, pid: int, mode: int, amp_pct: float = 10.0, freq_hz: float = 0.0, ghost: bool = False) -> dict:
        """One natural mode of the part drawn deformed: the shape (largest movement 1) times amp_pct % of the part's largest size,
        coloured by how far each point moves in it (blue still, red the most)."""
        import trimesh

        r = np.load(npz_path)
        v, f = r["v"].astype(float), r["f"]
        modes = r["modes"].astype(float)
        mode = int(np.clip(mode, 0, len(modes) - 1))
        sh = modes[mode]
        mag = np.linalg.norm(sh, axis=1)
        size = float((v.max(axis=0) - v.min(axis=0)).max())
        rgb = np.stack([np.interp(mag, self.RAMP[:, 0], self.RAMP[:, c + 1]) for c in range(3)], 1)
        mesh = trimesh.Trimesh(v + sh * size * float(amp_pct) / 100.0, f, process=False)
        if "oriented" not in r.files:
            trimesh.repair.fix_winding(mesh)
            trimesh.repair.fix_inversion(mesh)
        mesh.visual.vertex_colors = np.hstack([(rgb * 255).astype(np.uint8), np.full((len(v), 1), 255, np.uint8)])
        old = self.handles.pop(pid, None)
        if old is not None:
            old.remove()
        if self.result is not None:
            self.result.remove()
        self.result = self.server.scene.add_mesh_trimesh(f"/cadparts/result{pid}", mesh)
        for k in list(self.overlays):
            self.overlays.pop(k).remove()
        self.result.on_click(lambda e: self._probe(e))
        self.result_pid, self.result_mesh = pid, mesh
        self.result_vals = dict(vm=np.zeros(len(v)), disp=mag * 100.0, sf=np.zeros(len(v)))
        self.legend = {"field": "mode", "label": f"mode {mode + 1}" + (f", {freq_hz:.1f} Hz" if freq_hz else ""), "unit": "% of the largest movement",
                       "min": float(mag.min() * 100), "max": 100.0, "cap": 100.0, "scale": float(amp_pct), "mode": mode}
        self.result_top = 1.0
        self.loads_off, self.shift = True, None  # a mode has no loads: their arrows would only mislead
        self._set_ghost(v, f, ghost and float(amp_pct) > 0)
        self.draw_loads()
        return self.legend

    def _probe(self, event) -> None:
        """A click on the result (when probing): the values under it, a marker and a label there."""
        if self.mode != "probe" or self.result_mesh is None:
            return
        o, d = np.asarray(event.ray_origin, float), np.asarray(event.ray_direction, float)
        try:
            loc, _, tri = self.result_mesh.ray.intersects_location([o], [d], multiple_hits=False)
        except Exception:  # noqa: BLE001
            return
        if len(tri) == 0:
            return
        f = self.result_mesh.faces[int(tri[0])]
        P = self.result_mesh.vertices[f]
        w = np.linalg.lstsq(np.vstack([P.T, np.ones(3)]), np.append(loc[0], 1.0), rcond=None)[0]  # barycentric
        w = np.clip(w, 0, 1)
        w /= max(float(w.sum()), 1e-12)
        vals = {k: float(w @ a[f]) for k, a in self.result_vals.items()}
        self.probe = {"point": [round(float(x), 5) for x in loc[0]], **{k: round(x, 3) for k, x in vals.items()}}
        for h in self.probe_handles:
            h.remove()
        if self.legend and self.legend.get("field") == "mode":
            text = f"moves {vals['disp']:.0f} % of the largest in this mode"
        else:
            text = f"{vals['vm']:.1f} MPa · {vals['disp']:.1f} µm · SF {vals['sf']:.2f}"
        self.probe_handles = [self.server.scene.add_icosphere("/cadparts/probe", radius=0.002, position=tuple(loc[0]), color=(255, 255, 255)),
                              self.server.scene.add_label("/cadparts/probe_label", text, position=tuple(loc[0]))]

    def hide_result(self) -> None:
        for h in self.probe_handles:
            h.remove()
        self.probe_handles, self.probe, self.legend, self.result_mesh = [], None, None, None
        self._clear_ghost()
        self.shift, self.loads_off = None, False
        self.draw_loads()
        if self.result is not None:
            self.result.remove()
            self.result = None
            for i in getattr(self, "result_hid", []):
                if i in self.handles:
                    self.handles[i].visible = i in self.shown
            self.result_hid = []
            pid = getattr(self, "result_pid", None)
            if pid is not None and self.npz is not None and f"v{pid}" in self.npz.files:
                self._add(pid)  # the plain part again
            for k in list(self.picks):  # and the highlights of the picked faces
                self._overlay(k)

    def show(self, ids: list[int], isolate: bool = True, frame: bool = True) -> None:
        """The parts `ids` visible (the others hidden, not dropped: showing them again is instant); meshes are added as needed."""
        keep = set(ids)
        for pid in ids:
            if pid not in self.handles:
                self._add(pid)
        for pid, h in self.handles.items():
            h.visible = pid in keep
        self.shown = list(ids)
        self.sim_view = False
        if getattr(self, "group", None) is not None:
            self.group.visible = True
        self.isolate(isolate)
        if frame and ids:
            self.frame(ids)

    def set_source(self, mode: str) -> None:
        """What the 3D view shows: "fea" (the CAD parts the strength study uses, the robots out of the view) or "sim" (the robot
        as the simulator runner has it, with its world; the parts hidden, kept for the way back)."""
        if mode not in ("fea", "sim"):
            raise ValueError("view: fea or sim")
        sim = mode == "sim"
        self.sim_view = sim
        if getattr(self, "group", None) is not None:
            self.group.visible = not sim  # the parts: one switch
        self.isolate(not sim and bool(self.shown))

    def isolate(self, on: bool) -> None:
        """The robots and the floor out of the view while the parts are looked at; back after."""
        # one switch per robot and world object (their frames), not a mesh by mesh change: the way back is as quick
        if on and self.saved_display is None:
            self.saved_display = {"hidden": True}
            self.scene.set_hidden(True)
        elif not on and self.saved_display is not None:
            self.scene.set_hidden(False)
            self.saved_display = None

    def frame(self, ids: list[int]) -> None:
        P = [self.info["parts"][self._row(i)]["bbox_mm"] for i in ids]
        lo = np.min([p[:3] for p in P], axis=0) * 1e-3
        hi = np.max([p[3:] for p in P], axis=0) * 1e-3
        c, r = (lo + hi) / 2, max(float(np.linalg.norm(hi - lo)) / 2, 0.03)
        d = np.array([1.0, -1.1, 0.8])
        d /= np.linalg.norm(d)
        pos = c + d * r / np.tan(np.radians(25)) * 1.1
        for cl in self.server.get_clients().values():
            cl.camera.position = tuple(pos)
            cl.camera.look_at = tuple(c)
        cam = self.server.initial_camera
        cam.position, cam.look_at = tuple(pos), tuple(c)

    def select(self, ids: list[int], mode: str = "set") -> None:
        valid = {p["id"] for p in (self.info or {}).get("parts", [])}
        ids = [i for i in ids if i in valid]
        before = list(self.selected)
        if mode == "set":
            self.selected = ids
        elif mode == "add":
            self.selected = before + [i for i in ids if i not in before]
        elif mode == "toggle":
            self.selected = [i for i in before if i not in ids] + [i for i in ids if i not in before]
        else:
            raise ValueError(f"select: set, add or toggle, not {mode}")
        for pid in set(before) | set(self.selected):
            if pid in self.handles:
                self.handles[pid].color = self._color(pid)
        if self.see_through:
            for pid, h in self.handles.items():
                h.opacity = self._opacity(pid)

    def clear(self) -> None:
        for h in self.handles.values():
            h.remove()
        self.handles, self.shown, self.selected = {}, [], []
        self.offsets, self.explode_state = {}, {"amount": 0.0, "parts": 0.0, "by": "subs"}
        self.tint, self.see_through = {}, False
        self.show_axes([])
        self.show_candidates([])
        self.hide_result()
        self.clear_picks()
        self.clear_joint()
        if self.axes is not None:
            self.axes.remove()
            self.axes = None
        self.mode = None
        self.isolate(False)

    def state(self) -> dict:
        return {"selected": list(self.selected), "shown": list(self.shown), "isolated": self.saved_display is not None,
                "as": "sim" if getattr(self, "sim_view", False) else "fea",
                "source": (self.info or {}).get("source"), "clicks": self.hits, "mode": self.mode,
                "picks": {k: list(v) for k, v in self.picks.items()}, "pickinfo": self.pickinfo, "pick_part": self.pick_part, "key_part": dict(self.key_part),
                "bore": self.bore, "points": self.points, "jpicks": self.jpicks, "jinfo": self.jinfo, "explode": dict(self.explode_state), "see_through": self.see_through, "tinted": len(self.tint), "axes_drawn": len(self.axis_handles), "candidates_drawn": len(getattr(self, "cand_handles", [])), "result": self.result is not None, "legend": self.legend, "probe": self.probe}


if __name__ == "__main__":
    raise SystemExit(main())
