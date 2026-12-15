"""A strength check of one CAD part (a part of a STEP assembly, chosen in the Design tab): tetrahedra by gmsh, quadratic
elasticity by scikit-fem, a direct sparse solver (cuDSS on the GPU, else Pardiso), von Mises stress against the material's
yield.

  python -m worldstudio.fea_part SPEC.json OUT.json

SPEC.json: {file, tag (the part's solid in the STEP), name, material {E, nu, rho, yield} (Pa, kg/m3), h_mm,
            supports [{faces: [STEP face tags]}], loads [{faces: [...], force [N x3], moment [N m x3]}], max_tets}
The loads and supports are on the STEP's faces (picked in the 3D view): a support holds every node of its faces; a load
is spread over the nodes of its faces as a force plus a moment about the faces' centre (global axes, metres in the
result's arrays). OUT.json: the numbers; OUT.npz: the part's skin (vertices, triangles) with its stress.
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import numpy as np


def _solver(Kff, log):
    """(solve(b), name): a direct factorisation of the SPD matrix (cuDSS, else Pardiso); WORLDSTUDIO_FEM_SOLVER picks one."""
    import scipy.sparse as sps

    Ku = sps.triu(Kff).tocsr()
    want = os.environ.get("WORLDSTUDIO_FEM_SOLVER", "")
    errs = []
    for name in ([want] if want else ["cudss", "pardiso"]):
        try:
            if name == "cudss":
                import torch
                from nvmath.sparse.advanced import DirectSolver, DirectSolverMatrixType, DirectSolverMatrixViewType

                Kg = torch.sparse_csr_tensor(torch.tensor(Ku.indptr, dtype=torch.int32), torch.tensor(Ku.indices, dtype=torch.int32),
                                             torch.tensor(Ku.data), size=Ku.shape, device="cuda")
                ds = DirectSolver(Kg, torch.zeros(Ku.shape[0], dtype=torch.float64, device="cuda"),
                                  options=dict(sparse_system_type=DirectSolverMatrixType.SPD,
                                               sparse_system_view=DirectSolverMatrixViewType.UPPER))
                ds.plan()
                ds.factorize()

                def solve(b, _ds=ds, _t=torch):
                    _ds.reset_operands(b=_t.tensor(b, dtype=_t.float64, device="cuda"))
                    return _ds.solve().cpu().numpy().copy()

                return solve, "cudss"
            if name == "pardiso":
                from pypardiso import PyPardisoSolver

                ps = PyPardisoSolver(mtype=2)
                ps.factorize(Ku)
                return (lambda b, _p=ps, _K=Ku: np.asarray(_p.solve(_K, b))), "pardiso"
            raise ValueError(f"solver {name}")
        except Exception as e:  # noqa: BLE001 (a missing backend: the next one)
            errs.append(f"{name}: {type(e).__name__} {str(e)[:80]}")
            log("solver " + errs[-1])
    raise RuntimeError("no direct solver works (" + "; ".join(errs) + "): install pypardiso, or nvmath-python[cu13] for the GPU")


def _discrete_member(gmsh, mem: dict, mi: int, hm: float, mine: list, log):
    """A member made from a closed surface mesh (an STL, a URDF's link mesh): the surface made a solid and meshed with tetrahedra
    of `hm` mm. Returns (node tags, coordinates in mm, tetrahedra, a function giving the node tags of a pick, box, volume cm3).
    A pick on a mesh is not a CAD face: it is the patch of the display mesh the user clicked, `g["patch"]` = points of it (mm), and its
    nodes are those of the solid's surface that lie on it."""
    import tempfile

    import trimesh
    from scipy.spatial import cKDTree

    sf = mem["surface"]
    arr = np.load(sf["npz"])
    v = arr[f"v{sf['pid']}"].astype(float) * 1e3
    f = arr[f"f{sf['pid']}"].astype(np.int64)
    tm = trimesh.Trimesh(v, f, process=True)
    tm.remove_unreferenced_vertices()
    trimesh.repair.fix_normals(tm)
    if not tm.is_watertight:
        trimesh.repair.fill_holes(tm)
    closed = bool(tm.is_watertight)  # (a print's STL often is not: small gaps and doubled edges; it is then read through a grid of cubes, which does not mind them)
    vol = abs(float(tm.volume)) * 1e-3 if closed else 0.0
    if closed and len(tm.split(only_watertight=False)) > 1:  # several bodies (a link made of overlapping pieces): their union is the solid
        try:
            tm = trimesh.boolean.union(tm.split(only_watertight=False), engine="manifold")
            vol = abs(float(tm.volume)) * 1e-3
        except Exception:  # noqa: BLE001
            pass
    gmsh.clear()
    gmsh.model.add(f"member{mi}")
    if not closed:
        log(f"{mem.get('name') or 'part'}: its mesh is not closed (small gaps): rebuilt on a grid of {hm:g} mm cubes")
        return _voxel_member(mem, hm, tm, vol, log, mine)
    try:
        return _smooth_discrete(gmsh, mem, mi, hm, tm, vol, f, log, mine)
    except Exception as e:  # noqa: BLE001  (a surface of holes and many pieces that gmsh cannot parametrize)
        log(f"{mem.get('name') or 'part'}: gmsh could not mesh the surface as it is ({str(e)[:80]}): rebuilt on a grid of {hm:g} mm cubes")
    return _voxel_member(mem, hm, tm, vol, log, mine)


def _voxel_member(mem: dict, hm: float, tm, vol: float, log, mine=()):
    """The solid as the grid cubes inside the surface, each cut into six tetrahedra: always works, whatever the surface's pieces and holes,
    but the surface is stepped (about a cube of error): a coarser answer than a meshed one."""
    from scipy.spatial import cKDTree

    t0 = time.time()
    vg = tm.voxelized(hm).fill()
    ijk = np.asarray(vg.sparse_indices, np.int64)
    try:  # (the filled grid also holds every cube the surface touches: about half again too much; keep the cubes whose middle is inside)
        ins = np.asarray(tm.contains(np.asarray(vg.points, float)), bool)
        if ins.sum() >= 0.25 * len(ijk):
            ijk = ijk[ins]
        elif not tm.is_watertight:
            raise ValueError(f"{mem.get('name') or 'a part'}: its mesh is not closed (it has holes) and so has no inside to fill: use a closed (watertight) mesh, a STEP solid, or repair it first")
    except ValueError:
        raise
    except Exception:  # noqa: BLE001
        pass
    if not len(ijk):
        raise ValueError(f"{mem.get('name') or 'a part'}: its mesh is not closed and holds no volume at {hm:g} mm: use a closed (watertight) mesh, a STEP solid, or a smaller element size")
    if len(ijk) > 250000:
        raise ValueError(f"{mem.get('name') or 'a part'}: {len(ijk)} cubes at {hm:g} mm is too many: use a larger element size")
    shape = np.asarray(vg.shape, np.int64) + 1
    corner = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)], np.int64)  # (000, 001, 010, 011, 100, ...)
    cid = ((ijk[:, None, :] + corner[None]) * np.array([shape[1] * shape[2], shape[2], 1])).sum(-1)  # (cubes, 8) corner ids
    uniq, inv = np.unique(cid.ravel(), return_inverse=True)
    node = inv.reshape(-1, 8) + 1  # node tags from 1
    gi = np.stack([uniq // (shape[1] * shape[2]), (uniq // shape[2]) % shape[1], uniq % shape[2]], 1)
    xyz = np.asarray(vg.indices_to_points(gi), float) - 0.5 * hm  # (voxel centres sit at the indices: a grid point is half a cube off)
    c = lambda a, b, d: 4 * a + 2 * b + d  # corner index of (a, b, d) in 0/1
    paths = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (1, 1, 1)], [(0, 0, 0), (1, 0, 0), (1, 0, 1), (1, 1, 1)], [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 1, 1)], \
        [(0, 0, 0), (0, 1, 0), (0, 1, 1), (1, 1, 1)], [(0, 0, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1)], [(0, 0, 0), (0, 0, 1), (0, 1, 1), (1, 1, 1)]  # Kuhn: the six paths along the main diagonal
    tets = np.concatenate([node[:, [c(*q) for q in path]] for path in paths])
    P = xyz[tets - 1]
    sv = np.einsum("ij,ij->i", np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), P[:, 3] - P[:, 0])
    tets[sv < 0] = tets[sv < 0][:, [1, 0, 2, 3]]
    # pieces that touch the rest only at a corner or not at all would float free (a singular system): the largest piece is the part
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    # (face-connected: cubes joined through a shared face, not an edge or a corner)
    cube_face = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 4, 5), (2, 3, 6, 7), (0, 2, 4, 6), (1, 3, 5, 7)]
    key = {}
    for k, cf in enumerate(cube_face):
        fk = np.sort(node[:, list(cf)], axis=1)
        for r_, row in enumerate(map(tuple, fk)):
            key.setdefault(row, []).append(r_)
    pairs = np.array([v_ for v_ in key.values() if len(v_) == 2], np.int64)
    G = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(node), len(node))) if len(pairs) else coo_matrix((len(node), len(node)))
    nc, lab = connected_components(G, directed=False)
    if nc > 1:
        # the pieces that hold a support or a load stay (a piece with neither would float free: a singular system); with none, the largest
        anchors = [np.asarray(g["patch"], float).reshape(-1, 3) for g in mine if g.get("patch")]
        stay = set()
        if anchors:
            ctr = xyz[node - 1].mean(1)  # (cube centres)
            d, near = cKDTree(ctr).query(np.concatenate(anchors))
            stay = {int(lab[k]) for k, dd in zip(near, d) if dd <= 1.6 * hm}
        if not stay:
            stay = {int(np.bincount(lab).argmax())}
        if len(stay) > 1:
            raise ValueError(f"{mem.get('name') or 'a part'}: the supports and the loads are on {len(stay)} separate pieces of its mesh that do not touch each other (a shaft and the body round it, say): "
                             "pick them on one piece, or make the pieces members of an assembly")
        keep = np.isin(lab, list(stay))
        dropped = float((~keep).sum()) * hm ** 3 * 1e-3
        log(f"{mem.get('name') or 'part'}: {nc} separate pieces; {int(len(stay))} kept (they hold the supports and loads), {dropped:.1f} cm3 left out as loose")
        tets = tets[np.tile(keep, 6)]
        used = np.unique(tets)
        remap = np.zeros(len(uniq) + 1, np.int64)
        remap[used] = np.arange(1, len(used) + 1)
        tets = remap[tets]
        xyz = xyz[used - 1]
        node = remap[node[keep]]
        uniq = uniq[used - 1]
        vol = float(keep.sum()) * hm ** 3 * 1e-3
    # boundary nodes: those of a cube that has a missing neighbour, on the side of the missing one
    cnt = np.zeros(len(uniq), np.int32)
    np.add.at(cnt, (node - 1).ravel(), 1)
    bnd = cnt < 8  # (an inner grid point belongs to eight cubes)
    sn = np.flatnonzero(bnd) + 1
    sx = xyz[sn - 1]

    def gnodes(g):
        pts = np.asarray(g.get("patch") or [], float).reshape(-1, 3)
        if not len(pts):
            return np.zeros(0, np.int64)
        d, _ = cKDTree(pts).query(sx)
        return sn[d <= max(float(g.get("patch_tol_mm") or 0.9), 0.9 * hm)]

    if not vol:
        vol = len(node) * hm ** 3 * 1e-3
    bb = [*(tm.bounds[0]), *(tm.bounds[1])]
    log(f"{mem.get('name') or 'part'}: {len(tets)} tetrahedra from {len(ijk)} cubes of {hm:g} mm ({time.time() - t0:.0f} s)")
    return np.arange(1, len(uniq) + 1, dtype=np.int64), xyz, tets.ravel(), gnodes, bb, vol


def _smooth_discrete(gmsh, mem: dict, mi: int, hm: float, tm, vol: float, f, log, mine=()):
    import tempfile

    from scipy.spatial import cKDTree

    with tempfile.TemporaryDirectory() as td:
        fn = str(Path(td) / "m.stl")
        tm.export(fn)
        try:
            gmsh.merge(fn)
        except Exception as e:  # noqa: BLE001
            raise ValueError(f"{mem.get('name') or 'a part'}: its mesh is not a closed solid that gmsh can read ({e}): use a closed (watertight) mesh or a STEP solid") from e
    gmsh.model.mesh.classifySurfaces(np.radians(40.0), True, True, np.pi)
    gmsh.model.mesh.createGeometry()
    surfs = [t for _, t in gmsh.model.getEntities(2)]
    sl = gmsh.model.geo.addSurfaceLoop(surfs)
    gmsh.model.geo.addVolume([sl])
    gmsh.model.geo.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", hm)
    gmsh.option.setNumber("Mesh.MeshSizeMin", hm * 0.4)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    t0 = time.time()
    try:
        gmsh.model.mesh.generate(3)
    except Exception as e:  # noqa: BLE001
        raise ValueError(f"{mem.get('name') or 'a part'}: gmsh could not fill its mesh with tetrahedra ({e}): repair the mesh or use a STEP solid") from e
    nt, xyz, _ = gmsh.model.mesh.getNodes()
    et, _, en = gmsh.model.mesh.getElements(3)
    if 4 not in list(et):
        raise ValueError(f"{mem.get('name') or 'a part'}: no tetrahedra were made: its mesh is not a closed solid")
    conn = np.asarray(en[list(et).index(4)])
    xyz = xyz.reshape(-1, 3)
    sn = np.unique(np.concatenate([gmsh.model.mesh.getNodes(2, t, includeBoundary=True)[0] for t in surfs]).astype(np.int64))  # the surface's nodes
    pos = {int(t): xyz[k] for k, t in enumerate(nt.astype(np.int64))}
    sx = np.array([pos[int(t)] for t in sn])
    tree = cKDTree(sx)

    def gnodes(g):
        pts = np.asarray(g.get("patch") or [], float).reshape(-1, 3)
        if not len(pts):
            return np.zeros(0, np.int64)
        d, _ = cKDTree(pts).query(sx)
        return sn[d <= float(g.get("patch_tol_mm") or 0.9)]

    bb = [*tm.bounds[0], *tm.bounds[1]]
    log(f"{mem.get('name') or 'part'}: {len(conn) // 4} tetrahedra at {hm:g} mm from a surface mesh of {len(f)} triangles ({time.time() - t0:.0f} s)")
    return nt, xyz, conn, gnodes, bb, vol


def run(spec: dict, out: Path, log=print) -> dict:
    import gmsh
    from skfem import Basis, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet, asm
    from skfem.models.elasticity import linear_elasticity

    # the parts of the study: one (the part itself), or an assembly: each its own solid and material, meshed alone and tied where they touch
    members = spec.get("members") or [dict(match=spec.get("match"), tag=spec.get("tag"), material=spec["material"], name=spec.get("name", ""))]
    m = members[0]["material"]
    h = float(spec["h_mm"])
    t0 = time.time()
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 0)
    if spec.get("file"):
        gmsh.model.occ.importShapes(str(spec["file"]))
        gmsh.model.occ.synchronize()
        vols = gmsh.model.getEntities(3)
        log(f"read the file ({time.time() - t0:.0f} s)")
    else:  # a mesh model: each member brings its own surface
        vols = []
    refine = float(spec.get("refine_mm") or 0)
    items = [(g, "supports") for g in spec.get("supports", [])] + [(g, "loads") for g in spec.get("loads", [])]
    Xs, Ts, mem_of, node_sets, offset = [], [], [], {}, 0
    bb = vol_cm3 = None
    for mi, mem in enumerate(members):
        discrete = mem.get("surface") is not None  # a member of a mesh model (STL folder, URDF): its volume is made from its surface mesh
        if discrete:
            mine = [g for g, _ in items if int(g.get("member", 0)) == mi]
            hm = float(mem.get("h_mm") or h)
            nt, xyz, conn, gnodes, bb_i, vol_i = _discrete_member(gmsh, mem, mi, hm, mine, log)
            if mi == 0:
                bb, vol_cm3 = bb_i, vol_i
            conn = np.asarray(conn).reshape(-1, 4)
        else:
            tag = int(mem["tag"]) if mem.get("tag") is not None else -1
            if mem.get("match"):  # the part was listed by OpenCASCADE: its solid in gmsh is found by its box and volume
                mb, mv = np.asarray(mem["match"]["bbox_mm"], float), float(mem["match"]["vol_cm3"])
                best = None
                for _, t in vols:
                    err = float(np.abs(np.asarray(gmsh.model.getBoundingBox(3, t)) - mb).max())
                    vv_ = gmsh.model.occ.getMass(3, t) * 1e-3
                    dv = abs(vv_ - mv) / max(mv, 1e-9)
                    # (a box of curved surfaces can differ by a few mm between two readers of the file: then the volume must agree closely)
                    if err < 1.0 or (dv < 0.01 and err < 0.05 * float(np.abs(mb[3:] - mb[:3]).max())):
                        e2 = err + dv * 10
                        if best is None or e2 < best[0]:
                            best = (e2, t)
                if best is None:
                    raise ValueError(f"the part {mem.get('name') or mi + 1} was not found in the file again: scan it again")
                tag = best[1]
            if tag not in {t for _, t in vols}:
                raise ValueError(f"the file has no solid {tag}")
            gmsh.model.mesh.clear()
            gmsh.model.setVisibility(gmsh.model.getEntities(), 0, True)  # only this part is meshed (removing the others took ~25 s)
            gmsh.model.setVisibility([(3, tag)], 1, True)
            gmsh.option.setNumber("Mesh.MeshOnlyVisible", 1)
            bb_i = gmsh.model.getBoundingBox(3, tag)
            vol_i = gmsh.model.occ.getMass(3, tag) * 1e-3
            if mi == 0:
                bb, vol_cm3 = bb_i, vol_i
            faces = {abs(s) for _, s in gmsh.model.getBoundary([(3, tag)], combined=False, oriented=False)}
            fc = {f: (np.asarray(gmsh.model.occ.getCenterOfMass(2, f)), gmsh.model.occ.getMass(2, f)) for f in faces}
            diag = float(np.linalg.norm(np.array(bb_i[3:]) - np.array(bb_i[:3])))
            mine = [g for g, _ in items if int(g.get("member", 0)) == mi]
            for g in mine:
                if "centres" in g:  # faces picked on the OpenCASCADE tessellation: matched by centre and area
                    tags = []
                    for cx, cy, cz, ar in g["centres"]:
                        d = {f: float(np.linalg.norm(c - [cx, cy, cz])) + 0.02 * abs(a - ar) / max(ar, 1e-9) * diag for f, (c, a) in fc.items()}
                        f = min(d, key=d.get)
                        if d[f] > max(1.0, 0.03 * diag):
                            raise ValueError("a picked face was not found in the part again: pick the faces again")
                        tags.append(f)
                    g["faces"] = sorted(set(tags))
                bad = [f for f in g["faces"] if f not in faces]
                if bad:
                    raise ValueError(f"face {bad[0]} is not a face of this part: pick the faces again")
            hm = float(mem.get("h_mm") or h)
            held_tags = sorted({int(f) for g in mine for f in g.get("faces", [])})
            gmsh.option.setNumber("Mesh.MeshSizeMax", hm)
            gmsh.option.setNumber("Mesh.MeshSizeMin", min(hm * 0.4, refine * 0.9) if 0 < refine < hm else hm * 0.4)
            if 0 < refine < hm and held_tags:  # smaller elements at the supports and loads, growing to the base size over a few of them
                fl = gmsh.model.mesh.field
                d_ = fl.add("Distance")
                fl.setNumbers(d_, "SurfacesList", held_tags)
                fl.setNumber(d_, "Sampling", 60)
                t_ = fl.add("Threshold")
                fl.setNumber(t_, "InField", d_)
                fl.setNumber(t_, "SizeMin", refine)
                fl.setNumber(t_, "SizeMax", hm)
                fl.setNumber(t_, "DistMin", 0.5 * refine)
                fl.setNumber(t_, "DistMax", float(spec.get("refine_zone_mm") or max(4 * refine, 0.75 * hm)))
                fl.setAsBackgroundMesh(t_)
                gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
                gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0)
            gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
            gmsh.option.setNumber("Mesh.Algorithm3D", 1)
            t0 = time.time()
            gmsh.model.mesh.generate(3)
            nt, xyz, _ = gmsh.model.mesh.getNodes()
            et, _, en = gmsh.model.mesh.getElements(3)
            conn = np.asarray(en[list(et).index(4)]).reshape(-1, 4)
        if sum(len(t) for t in Ts) + len(conn) > int(spec.get("max_tets", 400000)):
            raise RuntimeError(f"{sum(len(t) for t in Ts) + len(conn)} tetrahedra at {hm:g} mm: over the limit {spec.get('max_tets', 400000)} (the memory of the machine): use a larger mesh size")
        log(f"{mem.get('name') or 'part'}: {len(conn)} tetrahedra at {hm:g} mm{f', {refine:g} mm at the supports and loads' if 0 < refine < hm else ''} ({time.time() - t0:.0f} s)")
        index = np.full(int(nt.max()) + 1, -1, np.int64)
        index[nt.astype(np.int64)] = np.arange(len(nt))
        Tm = index[conn]
        used = np.unique(Tm)
        remap = -np.ones(len(nt), np.int64)
        remap[used] = np.arange(len(used))
        Xm = (xyz.reshape(-1, 3) * 1e-3)[used]
        Tm = remap[Tm]
        for g in mine:  # the nodes of the faces picked on this part (numbers in the whole mesh)
            ids = []
            if discrete:
                ids.append(remap[index[gnodes(g).astype(np.int64)]])
            for f in ([] if discrete else g["faces"]):
                n, _, _ = gmsh.model.mesh.getNodes(2, int(f), includeBoundary=True)
                ids.append(remap[index[n.astype(np.int64)]])
            v_ = np.unique(np.concatenate(ids)) if ids else np.zeros(0, np.int64)
            node_sets[id(g)] = v_[v_ >= 0] + offset
        Xs.append(Xm)
        Ts.append(Tm + offset)
        mem_of.append(np.full(len(Tm), mi, np.int64))
        offset += len(Xm)
    gmsh.finalize()
    X, T, mem_of = np.vstack(Xs), np.vstack(Ts), np.concatenate(mem_of)
    P = X[T]
    vv = np.einsum("ij,ij->i", np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), P[:, 3] - P[:, 0])
    T[vv < 0] = T[vv < 0][:, [1, 0, 2, 3]]
    ve = np.abs(vv) / 6  # each element's volume
    volume = float(ve.sum())
    mat = [mm["material"] for mm in members]
    Em, num_, rhom, sym = (np.array([float(x[k]) for x in mat]) for k in ("E", "nu", "rho", "yield"))
    E_el, nu_el = Em[mem_of], num_[mem_of]
    lam = (E_el * nu_el / ((1 + nu_el) * (1 - 2 * nu_el)))[:, None]  # per element, (elements, 1): it broadcasts over the quadrature points
    mu = (E_el / (2 * (1 + nu_el)))[:, None]
    rho_el, sy_el = rhom[mem_of], sym[mem_of]
    mass_kg = float((rho_el * ve).sum())
    sy = float(sym[0])
    rho = float(rhom[0])
    # the mesh's quality: 1 = a regular tetrahedron, near 0 = a flat sliver; and its element sizes (edge lengths)
    ed = np.stack([np.linalg.norm(P[:, i] - P[:, j], axis=1) for i, j in ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))], 1)
    qual = 12 * (3 * np.abs(vv) / 6) ** (2 / 3) / np.maximum((ed ** 2).sum(1), 1e-30)
    mesh_stats = dict(tets=int(len(T)), nodes=int(len(X)), h_mm=h, refine_mm=refine if 0 < refine < h else 0.0, q_min=float(qual.min()), q_p5=float(np.percentile(qual, 5)),
                      q_mean=float(qual.mean()), q_bad=int((qual < 0.1).sum()), edge_min_mm=float(ed.min() * 1e3), edge_max_mm=float(ed.max() * 1e3),
                      edge_mean_mm=float(ed.mean() * 1e3))
    log(f"mesh quality: worst {mesh_stats['q_min']:.2f}, mean {mesh_stats['q_mean']:.2f}, {mesh_stats['q_bad']} below 0.1; edges {mesh_stats['edge_min_mm']:.2f} to {mesh_stats['edge_max_mm']:.2f} mm")
    sup_nodes = [node_sets[id(g)] for g in spec.get("supports", [])]
    load_nodes = [node_sets[id(g)] for g in spec.get("loads", [])]
    modal = int(spec.get("modal") or 0)  # natural frequencies: no loads, and no support needed (free in space)
    if not modal and (not sup_nodes or not any(len(n) for n in sup_nodes)):
        raise ValueError("pick the faces that hold the part (a support)")
    if not modal and not spec.get("loads") and not spec.get("gravity"):
        raise ValueError("add a load, or switch on the part's own weight")

    mesh = MeshTet(X.T.copy(), T.T.copy())
    basis = Basis(mesh, ElementVector(ElementTetP2()))
    t0 = time.time()
    K = asm(linear_elasticity(lam, mu), basis)
    kmean = float(K.diagonal().mean())  # (the penalties below are scaled by the stiffness of the part itself, not by each other)
    log(f"assembled: {basis.N} unknowns ({time.time() - t0:.0f} s)")
    nd = basis.nodal_dofs
    bf = mesh.boundary_facets()
    fv = mesh.facets[:, bf]
    fixed, group_dofs, taken = [], [], set()
    pen = []  # the supports held along directions: (type, dofs of its points, the directions held)
    for gs, nodes in zip(spec.get("supports", []), sup_nodes):
        mk = np.zeros(len(X), bool)
        mk[nodes] = True
        sel = bf[mk[fv].all(0)]
        d = np.unique(np.concatenate([basis.get_dofs(facets=sel).all(), nd[:, nodes].ravel()]))
        typ = gs.get("type", "fixed")
        if typ == "fixed":
            group_dofs.append((np.array([x for x in d if x not in taken], np.int64), None))  # (a dof shared by two supports: the first's)
            taken.update(d.tolist())
            fixed.append(d)
            continue
        # a support along directions: cylindrical (a bore on a bearing: no radial movement; the axial and tangential ones free or held)
        # or frictionless (no movement along the face's normal: it slides). Each held direction at each point is a stiff spring
        # (a penalty): the points shared by two supports just get both, the reaction is the spring's force.
        E = basis.edge_dofs
        em = np.isin(E[0], d)
        trip = np.concatenate([nd[:, nodes], E[:, em]], axis=1)  # (3, points): the three dofs of each point
        pos = np.concatenate([X[nodes], basis.doflocs[:, E[0, em]].T * 1.0], axis=0)
        dirs_ = []  # per held direction: (unit vector at each point, stiffness N/m per point or None for rigid, prescribed value m)
        D = lambda arr, k=None, val=0.0: dirs_.append((np.asarray(arr), k, val))  # noqa: E731
        if typ == "cylindrical":
            a = np.asarray(gs["axis"], float)
            a /= np.linalg.norm(a)
            q = pos - np.asarray(gs["centre_m"], float)
            rv = q - np.outer(q @ a, a)
            rn = np.linalg.norm(rv, axis=1)
            r1 = rv / np.maximum(rn, 1e-12)[:, None]
            D(r1)
            if gs.get("axial") == "fixed":
                D(np.tile(a, (len(pos), 1)))
            if gs.get("tangential") == "fixed":
                D(np.cross(a, r1))
            if (rn <= 1e-9).any():  # a point on the axis itself: held every way
                for k3 in range(3):
                    D(np.where((rn <= 1e-9)[:, None], np.eye(3)[k3], 0.0))
        elif typ == "displacement":  # chosen global directions held at a given movement (0 = held still)
            for k3, key in enumerate("xyz"):
                val = (gs.get("disp_mm") or {}).get(key)
                if val is not None:
                    D(np.tile(np.eye(3)[k3], (len(pos), 1)), None, float(val) * 1e-3)
            if not dirs_:
                raise ValueError(f"{gs.get('label', 'a support')}: choose at least one direction to hold")
        else:  # frictionless, elastic: the normal of the picked faces at each point (the nearest vertex's, from the support's triangles)
            from scipy.spatial import cKDTree

            tri = mesh.facets[:, sel].T
            nv = np.cross(X[tri[:, 1]] - X[tri[:, 0]], X[tri[:, 2]] - X[tri[:, 0]])
            out_ = X[tri].mean(1) - X[T[mesh.f2t[0, sel]]].mean(1)  # outward: away from the element behind the facet
            nv = nv * np.where((nv * out_).sum(1) < 0, -1.0, 1.0)[:, None]
            area_m2 = 0.5 * float(np.linalg.norm(nv, axis=1).sum())
            acc = np.zeros((len(X), 3))
            for k3 in range(3):
                np.add.at(acc, tri[:, k3], nv)
            vv = np.unique(tri)
            nrm = acc[vv] / np.maximum(np.linalg.norm(acc[vv], axis=1), 1e-30)[:, None]
            e1 = nrm[cKDTree(X[vv]).query(pos)[1]]
            if typ == "frictionless":
                D(e1)
            else:  # elastic: springs in the normal and the two tangential directions, the stiffness per area (N/mm3) shared over the points
                h0 = np.where(np.abs(e1[:, 0:1]) < 0.9, np.array([[1.0, 0, 0]]), np.array([[0, 1.0, 0]]))
                e2 = np.cross(e1, h0)
                e2 /= np.linalg.norm(e2, axis=1)[:, None]
                kn, kt = float(gs.get("k_normal", 0)) * 1e9, float(gs.get("k_tangent", 0)) * 1e9  # N/mm3 -> N/m3
                share = area_m2 / trip.shape[1]
                for dvec, kk in ((e1, kn), (e2, kt), (np.cross(e1, e2), kt)):
                    if kk > 0:
                        D(dvec, kk * share)
                if not dirs_:
                    raise ValueError(f"{gs.get('label', 'a support')}: give the spring a stiffness")
        pen.append((typ, trip, dirs_))
        group_dofs.append((None, ("pen", len(pen) - 1)))
        log(f"{typ} support: {trip.shape[1]} points, {len(dirs_)} direction(s) at each")
    fixed = np.unique(np.concatenate(fixed)) if fixed else np.zeros(0, np.int64)
    free = np.setdiff1d(np.arange(basis.N), fixed)
    def _case_load(ci):
        """The load vector, the nodes that carry loads and the total force of load case ci."""
        f = np.zeros(basis.N)
        loaded = np.zeros(len(X), bool)
        total = np.zeros(3)
        for g, n in zip(spec.get("loads", []), load_nodes):
            if int(g.get("case", 0)) != ci:
                continue
            if len(n) == 0:
                raise ValueError("a load's faces have no nodes")
            kind = g.get("type", "force")
            F = np.asarray(g.get("force") or [0, 0, 0], float)
            M = np.asarray(g.get("moment") or [0, 0, 0], float)
            if kind == "pressure":  # a pressure on the faces: each boundary facet takes p x area along its inward normal, a third to each corner
                p_pa = float(g.get("pressure_mpa", 0.0)) * 1e6
                mk = np.zeros(len(X), bool)
                mk[n] = True
                sel = np.flatnonzero(mk[fv].all(0))
                if len(sel) == 0:
                    raise ValueError("a pressure's faces have no boundary facets in the mesh")
                fa = fv[:, sel]
                fb = FacetBasis(mesh, basis.elem, facets=bf[sel])  # the consistent load of a uniform pressure on quadratic elements: weights at the mid-edge nodes
                f += asm(LinearForm(lambda v, w, _p=p_pa: -_p * (w.n[0] * v[0] + w.n[1] * v[1] + w.n[2] * v[2])), fb)  # (n is outward: p > 0 pushes in)
                nv = np.cross(X[fa[1]] - X[fa[0]], X[fa[2]] - X[fa[0]]) * 0.5  # area vectors, made outward below (for the total and the log)
                tet = T[mesh.f2t[0, bf[sel]]]
                opp = np.array([next(v for v in t if v not in fc3) for t, fc3 in zip(tet, fa.T)])
                cen = (X[fa[0]] + X[fa[1]] + X[fa[2]]) / 3
                nv[np.einsum("ij,ij->i", nv, cen - X[opp]) < 0] *= -1
                Fk = -p_pa * nv
                loaded[np.unique(fa)] = True
                total += Fk.sum(0)
                log(f"pressure {g.get('pressure_mpa')} MPa on {np.linalg.norm(nv, axis=1).sum() * 1e6:.0f} mm2: {np.round(Fk.sum(0), 2).tolist()} N")
                continue
            if kind == "point" and g.get("point_mm"):  # a force at a point: the nodes of its face within the radius (at least three)
                P0 = np.asarray(g["point_mm"], float) * 1e-3
                dist = np.linalg.norm(X[n] - P0, axis=1)
                rad = float(g.get("radius_mm", 3 * h)) * 1e-3
                n = n[dist <= rad] if (dist <= rad).sum() >= 3 else n[np.argsort(dist)[:3]]
            if kind == "torque" and g.get("axis_point_mm") and np.linalg.norm(M) > 0:
                # a torque about an axis through a chosen centre: tangential forces on the picked faces' nodes, in proportion to their
                # distance from the axis, with no net force, and an axial moment of exactly the torque asked
                a_ = M / np.linalg.norm(M)
                C0 = np.asarray(g["axis_point_mm"], float) * 1e-3
                r_ = X[n] - C0
                rad_ = r_ - np.outer(r_ @ a_, a_)
                if (rad_ ** 2).sum() > 1e-12:
                    fk = np.cross(a_, rad_)
                    fk -= fk.mean(0)
                    mom = float(np.einsum("ij,j->", np.cross(rad_, fk), a_))
                    fk *= np.linalg.norm(M) / mom
                    for c3 in range(3):
                        f[nd[c3, n]] += fk[:, c3]
                    loaded[n] = True
                    log(f"torque {np.linalg.norm(M):.3g} N m about the axis through {np.round(C0 * 1e3, 1).tolist()} mm, {len(n)} nodes")
                    continue
            c = X[n].mean(0)
            if g.get("at_mm"):  # a force applied away from its faces (a payload): the faces carry it as a force plus the moment of its offset
                M = M + np.cross(np.asarray(g["at_mm"], float) * 1e-3 - c, F)
            r = X[n] - c
            A = (r ** 2).sum() * np.eye(3) - r.T @ r  # the patch's inertia: its rotation takes the moment
            w = np.linalg.lstsq(A, M, rcond=None)[0]
            fk = np.tile(F / len(n), (len(n), 1)) + np.cross(w, r)
            for c3 in range(3):
                f[nd[c3, n]] += fk[:, c3]
            loaded[n] = True
            total += F
        if spec.get("gravity") and int(spec["gravity"].get("case", 0)) == ci:  # the part's own weight (or an acceleration of it, in g): a body force rho x a over the volume
            from skfem import LinearForm as _LF

            acc = [float(x) for x in spec["gravity"]["accel"]]
            f += asm(_LF(lambda v, w, _a=acc, _r=rho_el[:, None]: _r * (_a[0] * v[0] + _a[1] * v[1] + _a[2] * v[2])), basis)
            total += mass_kg * np.asarray(acc)
            log(f"own weight: {mass_kg * 1e3:.1f} g at {np.linalg.norm(acc):.2f} m/s2")
        return f, loaded, total
    alpha = 0.0
    fpen = np.zeros(basis.N)  # the prescribed displacements' forces (these belong to the first load case)
    if pen:  # the springs: K += alpha n n' at each point's three dofs, for each direction held
        import scipy.sparse as sps

        alpha = 1e7 * float(K.diagonal().mean())
        rr, cc, vv_ = [], [], []
        for _, trip, dl in pen:
            for dr, kk, val in dl:
                kk_ = alpha if kk is None else kk
                for i3 in range(3):
                    for j3 in range(3):
                        rr.append(trip[i3]); cc.append(trip[j3]); vv_.append(kk_ * dr[:, i3] * dr[:, j3])
                    if val:
                        fpen[trip[i3]] += kk_ * val * dr[:, i3]
        K = (K + sps.csr_matrix((np.concatenate(vv_), (np.concatenate(rr), np.concatenate(cc))), shape=(basis.N, basis.N))).tocsr()
    ties_info = []
    if len(members) > 1:
        Kt, ties_info = _ties(spec, members, mem_of, mesh, basis, X, T, h, log, kmean)
        K = (K + Kt).tocsr()
    if modal:
        return _modal(spec, out, log, mesh, basis, K, free, fixed, rho_el[:, None], mass_kg, X, T, bf, nd, mem_of if len(members) > 1 else None, mesh_stats, m, h, bb, vol_cm3, name_hint=spec.get("name", ""))
    Kff = K[free][:, free].tocsr()
    Kfix = K[fixed].tocsr()  # the rows of the held dofs: their reactions come from these; the full matrix goes (memory for the factorisation)
    del K
    ncase = max([len(spec.get("cases") or [])] + [int(g.get("case", 0)) + 1 for g in spec.get("loads", [])] + [int((spec.get("gravity") or {}).get("case", 0)) + 1])
    parts = [_case_load(c) for c in range(ncase)]
    parts[0][0][:] += fpen
    loaded = np.zeros(len(X), bool)
    for _, ld, _ in parts:
        loaded |= ld
    t0 = time.time()
    solve, name = _solver(Kff, log)  # one factorisation: each load case is one more right-hand side
    ucase, rcase = [], []
    for c, (fc, _, _) in enumerate(parts):
        uc = np.zeros(basis.N)
        uc[free] = solve(fc[free])
        ucase.append(uc)
        rcase.append(float(np.linalg.norm(Kff @ uc[free] - fc[free]) / max(np.linalg.norm(fc[free]), 1e-30)))
    log(f"solved {ncase} load case{'s' if ncase > 1 else ''} with {name} ({time.time() - t0:.1f} s), residual {max(rcase):.0e}")

    skin_all = _skin(mesh, bf, X, T)

    def _post(u, f, total, fac0, resid):
        """Everything from one displacement field (a case, or a factored sum of cases: the problem is linear, so sums are exact)."""
        # the reactions at the supports (K u - f on their dofs): the balance of the loads, the check a solver result must pass
        Rfix = Kfix @ u - f[fixed]
        pos = {int(d): k for k, d in enumerate(fixed)}
        reactions = []
        for d, dirs in group_dofs:
            rows = np.array([pos[int(x)] for x in d], np.int64) if d is not None else None
            if dirs is not None:  # held along directions: the spring's force alpha (n.u) along each direction
                _, trip, dl = pen[dirs[1]]
                up = u[trip].T  # (points, 3)
                r3 = (-np.sum([((alpha if kk is None else kk) * ((up * dr).sum(1) - fac0 * val)[:, None] * dr).sum(0) for dr, kk, val in dl], axis=0)).tolist()  # (what the spring pushes the part with)
            else:
                r3 = [float(Rfix[rows][np.isin(d, np.concatenate([nd[c], basis.edge_dofs[c]]))].sum()) for c in range(3)]  # (vertex and mid-edge dofs)
            reactions.append(r3)
        rsum = np.sum(reactions, axis=0)
        balance = float(np.linalg.norm(rsum + total) / max(np.linalg.norm(total), 1.0))  # (a pure torque: the reactions must vanish, in N)
        log(f"reactions {np.round(rsum, 3).tolist()} N against the load {np.round(total, 3).tolist()} N (balance error {balance:.1e})")
        g = basis.interpolate(u).grad
        eps = 0.5 * (g + g.transpose(1, 0, 2, 3))
        tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
        sig = np.moveaxis(2 * mu * eps + lam * tr * np.eye(3)[:, :, None, None], (2, 3), (0, 1))
        vm = np.sqrt(0.5 * ((sig[..., 0, 0] - sig[..., 1, 1]) ** 2 + (sig[..., 1, 1] - sig[..., 2, 2]) ** 2
                            + (sig[..., 2, 2] - sig[..., 0, 0]) ** 2) + 3 * (sig[..., 0, 1] ** 2 + sig[..., 1, 2] ** 2 + sig[..., 0, 2] ** 2))
        # principal stresses at each point: the largest (tension, what a brittle material breaks by) and the smallest
        pr = np.linalg.eigvalsh(sig.reshape(-1, 3, 3)).reshape(sig.shape[0], sig.shape[1], 3)
        s1_el, s3_el = pr[..., 2].max(axis=1), pr[..., 0].min(axis=1)  # per tetrahedron
        crit = str(spec.get("criterion") or "vm")
        vm_el = vm.max(axis=1)
        if crit == "principal":  # max principal (Rankine): brittle materials, printed parts across the layers
            vmax, crit_label = np.maximum(s1_el, 0.0), "max principal stress"
        elif crit == "tresca":  # max shear (Tresca): the cautious ductile one
            vmax, crit_label = (pr[..., 2] - pr[..., 0]).max(axis=1), "Tresca stress (max shear x 2)"
        else:
            crit, vmax, crit_label = "vm", vm_el, "von Mises stress"  # (ductile metals)
        heldv = np.zeros(len(X), bool)
        for n in sup_nodes:
            heldv[n] = True
        near = (heldv | loaded)[T].any(1)  # the elements at the supports and loads: where a patch load's stress concentrates
        far = vmax[~near] if (~near).any() else vmax
        umax = float(np.linalg.norm(u.reshape(-1, 3) if False else np.stack([u[nd[c]] for c in range(3)], 1), axis=1).max())
        # the skin: the boundary triangles, each with its tetrahedron's stress
        t_of = mesh.f2t[0, bf]
        skin = skin_all
        uv = np.stack([u[nd[c]] for c in range(3)], 1)  # the displacement at the vertices (m)
        cnt = np.zeros(len(X))
        vsum = np.zeros(len(X))
        for k in range(4):  # a vertex's stress: the mean of the elements around it (a smooth field to colour)
            np.add.at(vsum, T[:, k], vmax)
            np.add.at(cnt, T[:, k], 1)
        vmv = vsum / np.maximum(cnt, 1)
        s1sum = np.zeros(len(X))
        for k in range(4):
            np.add.at(s1sum, T[:, k], np.maximum(s1_el, 0.0))
        s1v = s1sum / np.maximum(cnt, 1)
        yv = np.zeros(len(X))
        for k in range(4):  # the yield strength at each vertex (a vertex between two materials: the mean): the safety factor field
            np.add.at(yv, T[:, k], sy_el)
        yv = yv / np.maximum(cnt, 1)
        arrs = dict(oriented=np.ones(1, np.int8), yld=(yv * 1e-6).astype(np.float32), v=X.astype(np.float32), f=skin.astype(np.int32), vm=(vmax[t_of] * 1e-6).astype(np.float32),
                    vmv=(vmv * 1e-6).astype(np.float32), s1v=(s1v * 1e-6).astype(np.float32), u=uv.astype(np.float32), tet=T.astype(np.int32),
                    supports=np.concatenate(sup_nodes).astype(np.int32), loads=np.flatnonzero(loaded).astype(np.int32))
        res = dict(criterion=crit, criterion_label=crit_label, peak_vm_mpa=float(vm_el.max()) * 1e-6, peak_s1_mpa=float(s1_el.max()) * 1e-6, mesh=mesh_stats, name=spec.get("name", ""), material=m.get("name", ""), yield_mpa=sy * 1e-6, h_mm=h, tets=int(len(T)), dofs=int(basis.N),
                   solver=name, volume_cm3=volume * 1e6, mass_g=mass_kg * 1e3, bbox_mm=[round(x, 1) for x in bb],
                   umax_um=umax * 1e6, peak_mpa=float(vmax.max()) * 1e-6, p995_mpa=float(np.percentile(vmax, 99.5)) * 1e-6,
                   far_max_mpa=float(far.max()) * 1e-6, far_p99_mpa=float(np.percentile(far, 99)) * 1e-6, residual=resid,
                   load_force_n=total.tolist(), reactions_n=reactions, reaction_sum_n=rsum.tolist(), balance_error=balance,
                   part_volume_cm3=vol_cm3, supports=[dict(label=g.get("label", ""), type=g.get("type", "fixed")) for g in spec.get("supports", [])], loads=[dict(type=g.get("type", "force"), force=g.get("force"), moment=g.get("moment"), pressure_mpa=g.get("pressure_mpa"), label=g.get("label", "")) for g in spec.get("loads", [])] + ([dict(type="weight", force=(mass_kg * np.asarray(spec["gravity"]["accel"], float)).tolist(), label="Own weight")] if spec.get("gravity") else []),
                   sf_far=float((sy_el / np.maximum(vmax, 1e-9))[~near].min() if (~near).any() else (sy_el / np.maximum(vmax, 1e-9)).min()), sf_peak=float((sy_el / np.maximum(vmax, 1e-9)).min()),
                   members=[dict(id=mm.get("id"), name=mm.get("name", ""), material=mm["material"].get("name", ""), yield_mpa=float(mm["material"]["yield"]) * 1e-6, mass_g=float((rho_el * ve)[mem_of == i].sum()) * 1e3, tets=int((mem_of == i).sum())) for i, mm in enumerate(members)], ties=ties_info,
                   note="The safety factor 'away from' is on the stress outside the elements touching a support or a load (a patch "
                        "load makes a local peak that mesh refinement keeps raising); 'peak' is the highest anywhere. Linear elastic, "
                        "no contact, no bolt preload, no fatigue.")
        return res, arrs

    names = [str(c.get("name") or f"Case {k + 1}") if isinstance(c, dict) else str(c) for k, c in enumerate(spec.get("cases") or [])] or [f"Case {k + 1}" for k in range(ncase)]
    names += [f"Case {k + 1}" for k in range(len(names), ncase)]
    combos = [dict(name=str(c.get("name") or f"Combination {k + 1}"), factors=[float(x) for x in (list(c.get("factors") or []) + [0.0] * ncase)[:ncase]])
              for k, c in enumerate(spec.get("combos") or [])] or [dict(name="all cases", factors=[1.0] * ncase)]
    results = []
    for cb in combos:
        fac = cb["factors"]
        u = sum(a * uc for a, uc in zip(fac, ucase))
        f = sum(a * pc[0] for a, pc in zip(fac, parts))
        total = sum(a * pc[2] for a, pc in zip(fac, parts))
        res_k, arr_k = _post(u, f, total, fac[0], max(rcase))
        results.append((res_k, arr_k))
        log(f"{cb['name']}: peak {res_k['peak_mpa']:.0f} MPa, away from loads {res_k['far_max_mpa']:.0f} MPa, SF {res_k['sf_far']:.2f}")
    limit = None
    lim = spec.get("limit")
    if lim:  # how much of one case the part takes: the factor on it at which the safety factor reaches the target (linear: found by bisection on exact sums)
        ci = int(lim["case"])
        base = [float(x) for x in (list(lim.get("base") or []) + [0.0] * ncase)[:ncase]]
        target = float(lim.get("target_sf", 1.5))
        quiet, log_keep = (lambda *a, **k: None), log
        log = quiet

        def sf_at(x):
            fac = list(base)
            fac[ci] = x
            r_, _ = _post(sum(a * uc for a, uc in zip(fac, ucase)), sum(a * pc[0] for a, pc in zip(fac, parts)), sum(a * pc[2] for a, pc in zip(fac, parts)), fac[0], max(rcase))
            return r_["sf_far"]

        try:
            if sf_at(0.0) < target:
                limit = dict(factor=0.0, note="the other cases alone are already below the target safety factor")
            else:
                hi = 1.0
                while sf_at(hi) >= target and hi < 1e5:
                    hi *= 2.0
                lo = hi / 2.0 if hi > 1.0 else 0.0
                for _ in range(16):
                    mid = 0.5 * (lo + hi)
                    lo, hi = (mid, hi) if sf_at(mid) >= target else (lo, mid)
                limit = dict(factor=0.5 * (lo + hi), note="")
            limit.update(case=ci, target_sf=target, base=base)
        finally:
            log = log_keep
        log(f"limit: {names[ci] if ci < len(names) else 'case ' + str(ci)} up to {limit['factor']:.3g} times for a safety factor of {target:g}")
    gov = int(np.argmin([r[0]["sf_far"] for r in results]))  # the combination with the lowest safety factor: the one that decides
    res, arrs = results[gov]
    res = dict(res, cases=names, combos=[dict(name=cb["name"], factors=cb["factors"], peak_mpa=r[0]["peak_mpa"], far_max_mpa=r[0]["far_max_mpa"], sf_far=r[0]["sf_far"],
                                              sf_peak=r[0]["sf_peak"], umax_um=r[0]["umax_um"], reaction_sum_n=r[0]["reaction_sum_n"], balance_error=r[0]["balance_error"])
                                         for cb, r in zip(combos, results)], governing=gov, limit=limit)
    save = dict(arrs)
    if len(results) > 1:  # each combination's fields, for looking at the others
        for k, (_, ar) in enumerate(results):
            for key in ("vm", "vmv", "s1v", "u"):
                save[f"{key}_{k}"] = ar[key]
    np.savez_compressed(out.with_suffix(".npz"), **save)
    out.write_text(json.dumps(res))
    return res


def _skin(mesh, bf, X, T):
    """The boundary triangles to draw, each turned to face outward (away from the tetrahedron behind it): the viewer draws one side.
    (The faces where two parts of an assembly touch stay: they lie inside it, hidden, and taking them out left slivers of the outer
    surface missing where a face only partly touches.)"""
    tri = mesh.facets[:, bf].T.copy()
    P = X[tri]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    flip = (n * (P.mean(1) - X[T[mesh.f2t[0, bf]]].mean(1))).sum(1) < 0
    tri[flip] = tri[flip][:, ::-1]
    return tri


def _closest_on_triangles(P, A, B, C):
    """For each point P (n, 3) and its triangle (A, B, C: n, 3): the closest point's barycentric weights (n, 3) and its distance (the
    point projected onto the plane, the weights clamped to the triangle)."""
    e0, e1, w = B - A, C - A, P - A
    d00, d01, d11 = (e0 * e0).sum(1), (e0 * e1).sum(1), (e1 * e1).sum(1)
    d20, d21 = (w * e0).sum(1), (w * e1).sum(1)
    den = np.maximum(d00 * d11 - d01 * d01, 1e-30)
    v = (d11 * d20 - d01 * d21) / den
    u = (d00 * d21 - d01 * d20) / den
    bary = np.stack([1 - u - v, v, u], 1)
    bary = np.clip(bary, 0.0, None)
    bary /= np.maximum(bary.sum(1, keepdims=True), 1e-30)
    q = bary[:, 0:1] * A + bary[:, 1:2] * B + bary[:, 2:3] * C
    return bary, np.linalg.norm(P - q, axis=1)


def _ties(spec, members, mem_of, mesh, basis, X, T, h, log, kmean):
    """Bonded contact between the parts of an assembly: where one part's surface lies within a small distance of another's, the first's
    points (the corners and mid-edge points of its boundary facets) are tied to the other's surface triangle under them: the same
    movement there (a stiff penalty, each point's three dofs against the triangle's three corners, by its barycentric weights). The
    finer-meshed surface of a pair is the one tied (the slave). Returns the stiffness to add and a line per pair."""
    import scipy.sparse as sps
    from scipy.spatial import cKDTree

    tol = float(spec.get("tie_tol_mm") or 0.25 * min(float(mm.get("h_mm") or h) for mm in members)) * 1e-3
    bf = mesh.boundary_facets()
    fv = mesh.facets[:, bf]
    mof = mem_of[mesh.f2t[0, bf]]
    nd, E = basis.nodal_dofs, basis.edge_dofs
    nrm = np.cross(X[fv[1]] - X[fv[0]], X[fv[2]] - X[fv[0]])
    area = 0.5 * np.linalg.norm(nrm, axis=1)
    out_dir = X[fv].mean(0) - X[T[mesh.f2t[0, bf]]].mean(1)  # outward: away from the element behind the facet
    nrm = nrm * np.where((nrm * out_dir).sum(1) < 0, -1.0, 1.0)[:, None] / np.maximum(2 * area, 1e-30)[:, None]  # unit, outward
    alpha = 1e7 * kmean
    first = np.concatenate([nd[0], E[0]])
    partner = [np.full(basis.N, -1, np.int64) for _ in range(3)]
    for c in range(3):
        partner[c][nd[0]] = nd[c]
        partner[c][E[0]] = E[c]
    rows, cols, vals, info = [], [], [], []
    for i in range(len(members)):
        for j in range(i + 1, len(members)):
            fi, fj = np.flatnonzero(mof == i), np.flatnonzero(mof == j)
            if len(fi) == 0 or len(fj) == 0:
                continue
            slave, master = (i, j) if area[fi].mean() <= area[fj].mean() else (j, i)
            fs, fm = np.flatnonzero(mof == slave), np.flatnonzero(mof == master)
            tri = fv[:, fm].T  # the master's triangles (corner vertex numbers)
            A, B, C = X[tri[:, 0]], X[tri[:, 1]], X[tri[:, 2]]
            tree = cKDTree((A + B + C) / 3)
            # the slave facets that face the master's surface (close, and their outward normals opposite): the side faces of a block
            # that meets another only at its rim are not in contact, though their rim points are within the tolerance
            cen = X[fv[:, fs]].mean(0)
            kk = min(12, len(tri))
            cand_f = tree.query(cen, k=kk)[1].reshape(len(cen), kk)
            bd, bt = np.full(len(cen), np.inf), np.zeros(len(cen), np.int64)
            for c in range(kk):
                t_ = cand_f[:, c]
                _, dist = _closest_on_triangles(cen, A[t_], B[t_], C[t_])
                better = dist < bd
                bd[better], bt[better] = dist[better], t_[better]
            nm_ = np.cross(B[bt] - A[bt], C[bt] - A[bt])
            nm_ = nm_ * np.where((nm_ * (((A[bt] + B[bt] + C[bt]) / 3) - X[T[mesh.f2t[0, bf[fm]][bt]]].mean(1))).sum(1) < 0, -1.0, 1.0)[:, None]
            nm_ /= np.maximum(np.linalg.norm(nm_, axis=1, keepdims=True), 1e-30)
            facing = (bd <= tol + 0.5 * float(np.sqrt(area[fs].mean()))) & ((nrm[fs] * nm_).sum(1) < -0.5)
            if not facing.any():
                continue
            d_all = basis.get_dofs(facets=bf[fs][facing]).all()
            d0 = np.unique(d_all[np.isin(d_all, first)])
            pts = basis.doflocs[:, d0].T
            lo, hi = X[np.unique(tri)].min(0) - tol, X[np.unique(tri)].max(0) + tol
            near = np.flatnonzero(((pts >= lo) & (pts <= hi)).all(1))
            if len(near) == 0:
                continue
            P = pts[near]
            k = min(12, len(tri))
            cand = tree.query(P, k=k)[1].reshape(len(P), k)
            best_d, best_w, best_t = np.full(len(P), np.inf), np.zeros((len(P), 3)), np.zeros(len(P), np.int64)
            for c in range(k):
                t = cand[:, c]
                w, dist = _closest_on_triangles(P, A[t], B[t], C[t])
                better = dist < best_d
                best_d[better], best_w[better], best_t[better] = dist[better], w[better], t[better]
            ok = best_d <= tol
            if not ok.any():
                continue
            sd0, w, tv = d0[near][ok], best_w[ok], tri[best_t[ok]]
            # the master's displacement under a point: its quadratic triangle (three corners and three mid-edge dofs), so that the load
            # handed over goes to the dofs that a consistent load would take (a mid-edge dof takes most of a uniform one)
            ed = np.sort(mesh.edges, axis=0)
            ekey = ed[0] * len(X) + ed[1]
            order_e = np.argsort(ekey)

            def edge_id(a_, b_):
                k_ = np.minimum(a_, b_) * len(X) + np.maximum(a_, b_)
                return order_e[np.searchsorted(ekey[order_e], k_)]

            e01, e12, e02 = edge_id(tv[:, 0], tv[:, 1]), edge_id(tv[:, 1], tv[:, 2]), edge_id(tv[:, 0], tv[:, 2])
            l0, l1, l2 = w[:, 0], w[:, 1], w[:, 2]
            w6 = np.stack([l0 * (2 * l0 - 1), l1 * (2 * l1 - 1), l2 * (2 * l2 - 1), 4 * l0 * l1, 4 * l1 * l2, 4 * l0 * l2], 1)
            for c in range(3):
                idx = np.stack([partner[c][sd0], nd[c, tv[:, 0]], nd[c, tv[:, 1]], nd[c, tv[:, 2]], E[c, e01], E[c, e12], E[c, e02]], 1)
                coef = np.concatenate([np.ones((len(sd0), 1)), -w6], 1)
                for a in range(7):
                    for b in range(7):
                        rows.append(idx[:, a]); cols.append(idx[:, b]); vals.append(alpha * coef[:, a] * coef[:, b])
            na, nb = members[slave].get("name") or f"part {slave + 1}", members[master].get("name") or f"part {master + 1}"
            info.append(dict(slave=na, master=nb, points=int(ok.sum()), max_gap_um=float(best_d[ok].max() * 1e6)))
            log(f"bonded contact {na} to {nb}: {int(ok.sum())} points tied (gaps up to {best_d[ok].max() * 1e6:.0f} um, tolerance {tol * 1e3:.2f} mm)")
    if not rows:
        raise ValueError("the parts do not touch: no surface of one lies within " + f"{tol * 1e3:.2f} mm of another's (move them together, or raise the contact tolerance)")
    Kt = sps.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(basis.N, basis.N))
    return Kt, info


def _modal(spec, out, log, mesh, basis, K, free, fixed, rho, mass_kg, X, T, bf, nd, mem_of, mesh_stats, m, h, bb, vol_cm3, name_hint=""):
    """The natural frequencies of the part on its supports (free in space when none): K phi = w^2 M phi by shift-invert Lanczos on the
    free dofs, the mass matrix consistent (density x the quadratic shape functions). Besides the frequencies: each mode's effective
    mass in x, y, z as a fraction of the part's (the share of the part that moves with it: a mode with little of it is hard to excite
    from that direction), and the mode shapes at the vertices (largest movement 1)."""
    import scipy.sparse.linalg as sla
    from skfem import BilinearForm, asm

    @BilinearForm
    def mass(u, v, w):
        return rho * (u[0] * v[0] + u[1] * v[1] + u[2] * v[2])

    if not (np.asarray(rho) > 0).any():
        raise ValueError("the material has no density: natural frequencies need it")
    t0 = time.time()
    M = asm(mass, basis)
    n = int(spec["modal"])
    Kff, Mff = K[free][:, free].tocsr(), M[free][:, free].tocsr()
    sigma = -4.0e3  # (w^2: all eigenvalues are >= 0, so the ones nearest this are the lowest)
    A = (Kff - sigma * Mff).tocsr()
    del K
    solve, name = _solver(A, log)
    op = sla.LinearOperator(A.shape, matvec=lambda b: solve(np.ascontiguousarray(b, dtype=np.float64)), dtype=np.float64)
    k_ = min(n + 6, Kff.shape[0] - 2)  # (a few more than asked: rigid-body modes of a free part come first, at ~0 Hz)
    w2, V = sla.eigsh(Kff, k=k_, M=Mff, sigma=sigma, which="LM", OPinv=op, tol=1e-8)
    order = np.argsort(w2)
    w2, V = w2[order], V[:, order]
    log(f"eigenproblem solved with {name} ({time.time() - t0:.0f} s)")
    freq = np.sqrt(np.maximum(w2, 0.0)) / (2 * np.pi)
    rigid = int((freq < 1e-2 * max(freq[-1], 1.0)).sum()) if not len(fixed) and not spec.get("supports") else 0
    keep = np.arange(rigid, min(rigid + n, len(freq)))  # (free in space: the six rigid-body modes are not vibrations)
    Vfull = np.zeros((basis.N, len(keep)))
    Vfull[free] = V[:, keep]
    total_mass = mass_kg
    E_ = basis.edge_dofs
    part = []
    for j in range(len(keep)):
        phi = Vfull[:, j]
        phi = phi / np.sqrt(max(float(phi @ (M @ phi)), 1e-300))  # mass-normalised
        frac = []
        for c in range(3):
            r = np.zeros(basis.N)
            r[nd[c]] = 1.0
            r[E_[c]] = 1.0
            frac.append(float((phi @ (M @ r)) ** 2 / total_mass))
        part.append(frac)
    skin = _skin(mesh, bf, X, T)
    modes = np.stack([np.stack([Vfull[nd[c], j] for c in range(3)], 1) for j in range(len(keep))])  # (modes, vertices, 3)
    modes = modes / np.maximum(np.linalg.norm(modes, axis=2).max(axis=1), 1e-300)[:, None, None]
    np.savez_compressed(out.with_suffix(".npz"), v=X.astype(np.float32), f=skin.astype(np.int32), modes=modes.astype(np.float32), oriented=np.ones(1, np.int8))
    res = dict(kind="modal", name=name_hint, material=m.get("name", ""), h_mm=h, tets=int(len(T)), dofs=int(basis.N), solver=name, mesh=mesh_stats,
               freq_hz=[float(freq[i]) for i in keep], rigid_modes_skipped=rigid, mass_fraction=part, mass_g=total_mass * 1e3, volume_cm3=float(vol_cm3),
               bbox_mm=[round(x, 1) for x in bb], supported=bool(len(fixed) or spec.get("supports")),
               supports=[dict(label=g.get("label", ""), type=g.get("type", "fixed")) for g in spec.get("supports", [])],
               note="Linear, undamped, small movements: the frequencies of the part alone on rigid or springy supports. The real joint is "
                    "softer than a fixed support, so the part's frequency in the machine is lower; use an elastic support for a bearing or a "
                    "bolted flange. Effective mass: the share of the part's mass that moves with the mode in that direction.")
    out.write_text(json.dumps(res))
    log("done: " + ", ".join(f"{res['freq_hz'][i]:.1f}" for i in range(min(6, len(keep)))) + " Hz")
    return res


def converge(spec: dict, out: Path, log=print) -> dict:
    """The same study at several mesh sizes, coarse to fine: how the answers move as the elements shrink. The stress away from the loads and
    the displacement should settle (that is a mesh the answer does not depend on); the peak at a patch load or a point support keeps
    growing (a singularity: it never converges, and no mesh makes it a result). The finest run is kept as the study's result."""
    import shutil

    sizes = [float(x) for x in spec["converge"]]
    runs, last = [], None
    out.parent.mkdir(parents=True, exist_ok=True)
    for i, hs in enumerate(sizes):
        sp = {**{k: v for k, v in spec.items() if k != "converge"}, "h_mm": hs, "max_tets": int(spec.get("converge_max_tets", 80000))}
        if spec.get("refine_mm"):
            sp["refine_mm"] = round(float(spec["refine_mm"]) * hs / float(spec["h_mm"]), 3)  # the refinement follows the base size
        oi = out.parent / f"{out.stem}_c{i}.json"
        log(f"--- run {i + 1} of {len(sizes)}: {hs:g} mm")
        t0 = time.time()
        # each size in a process of its own: the memory of a run (the mesher's, the factorisation's) goes back before the next one
        import subprocess

        si = oi.with_suffix(".spec.json")
        si.write_text(json.dumps(sp))
        proc = subprocess.Popen([sys.executable, "-u", "-m", "worldstudio.fea_part", str(si), str(oi)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, encoding="utf-8", errors="replace")
        tail = []
        for line in proc.stdout:
            line = line.rstrip()
            tail.append(line)
            if not line.startswith("done:"):
                log(line)
        proc.wait()
        si.unlink(missing_ok=True)
        if proc.returncode != 0:
            msg = " ".join(tail[-3:])
            if "over the limit" in msg:  # too many elements for the machine: the study stops here
                runs.append(dict(h_mm=hs, skipped=tail[-1]))
                break
            raise RuntimeError("; ".join(tail[-4:]))
        r = json.loads(oi.read_text())
        runs.append(dict(h_mm=hs, tets=r["tets"], dofs=r["dofs"], peak_mpa=r["peak_mpa"], far_max_mpa=r["far_max_mpa"], far_p99_mpa=r["far_p99_mpa"],
                         umax_um=r["umax_um"], balance_error=r["balance_error"], seconds=round(time.time() - t0, 1), q_min=r["mesh"]["q_min"]))
        last = oi
        out.with_suffix(".progress").write_text(json.dumps(dict(runs=runs, done=False)))  # (progress, kept apart from the result)
    if last is None:
        raise RuntimeError("not even the coarsest mesh fitted: use a larger size")
    res = json.loads(last.read_text())
    ok = [r for r in runs if "tets" in r]
    verdict = {"runs": len(ok), "settled": None}
    if len(ok) >= 3:
        a_, b_, c_ = ok[-3:]
        ch = lambda x, y: abs(y - x) / max(abs(y), 1e-12)  # noqa: E731
        verdict.update(far_change_pct=100 * ch(b_["far_max_mpa"], c_["far_max_mpa"]), far_change_prev_pct=100 * ch(a_["far_max_mpa"], b_["far_max_mpa"]),
                       u_change_pct=100 * ch(b_["umax_um"], c_["umax_um"]), peak_change_pct=100 * ch(b_["peak_mpa"], c_["peak_mpa"]))
        verdict["settled"] = verdict["far_change_pct"] < 5 and verdict["u_change_pct"] < 2
        verdict["peak_singular"] = verdict["peak_change_pct"] > 10 and verdict["peak_change_pct"] > 2 * verdict["far_change_pct"]
    elif len(ok) == 2:
        verdict.update(far_change_pct=100 * abs(ok[1]["far_max_mpa"] - ok[0]["far_max_mpa"]) / max(ok[1]["far_max_mpa"], 1e-12),
                       u_change_pct=100 * abs(ok[1]["umax_um"] - ok[0]["umax_um"]) / max(ok[1]["umax_um"], 1e-12))
    res["converge"] = dict(runs=runs, done=True, verdict=verdict)
    shutil.copyfile(last.with_suffix(".npz"), out.with_suffix(".npz"))
    for i in range(len(sizes)):
        for ext in (".json", ".npz"):
            f_ = out.parent / f"{out.stem}_c{i}{ext}"
            if f_.is_file():
                f_.unlink()
    out.write_text(json.dumps(res))
    out.with_suffix(".progress").unlink(missing_ok=True)
    return res


def main(argv=None) -> int:
    a = sys.argv[1:] if argv is None else argv
    spec = json.loads(Path(a[0]).read_text())
    if spec.get("converge"):
        res = converge(spec, Path(a[1]), log=lambda s: print(s, flush=True))
    else:
        res = run(spec, Path(a[1]), log=lambda s: print(s, flush=True))
    if res.get("kind") == "modal":
        return 0
    print(f"done: peak {res['peak_mpa']:.0f} MPa, away from loads {res['far_max_mpa']:.0f} MPa, SF {res['sf_far']:.2f}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
