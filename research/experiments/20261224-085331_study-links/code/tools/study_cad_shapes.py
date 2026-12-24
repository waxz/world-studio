"""Geometry helpers for tools/study_cad.py: load CAD meshes, enclosed volume, wall thickness, cross-sections."""
import json
import os
from pathlib import Path

import numpy as np
import shapely
import trimesh

HOME = Path(__file__).resolve().parents[1]
CAD = HOME / "research/papers/cad_files"


def parts(name):
    return json.loads((CAD / f"_parsed/{name}.json").read_text())


def part_mesh(name, row, place=0):
    d = np.load(CAD / f"_parsed/{name}/{row['mesh']}")
    M = np.array(row["places"][place]["pose"])
    m = trimesh.Trimesh(d["v"] @ M[:, :3].T + M[:, 3], d["f"], process=False)
    m.merge_vertices(digits_vertex=3)
    return m


def load(path):
    """a mesh file in mm, all its pieces in one"""
    m = trimesh.load(path, force="mesh")
    if np.ptp(m.vertices, 0).max() < 5:                     # metres
        m.apply_scale(1000)
    m.merge_vertices(digits_vertex=3)
    return m


def enclosed(m, step=4., need=5):
    """cm3 inside the outer skin, hollow or not: a point counts when at least `need` of its six axis directions meet the surface
    (a hollow shell that is open at one end keeps five)"""
    lo, hi = m.bounds
    axes = [np.arange(a + step / 2, b, step) for a, b in zip(lo, hi)]
    P = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    n = np.zeros(len(P), np.int8)
    for d in np.vstack([np.eye(3), -np.eye(3)]):
        n += m.ray.intersects_any(P, np.broadcast_to(d + 1e-5, P.shape))
    return (n >= need).sum() * step ** 3 / 1e3


def walls(m, n=4000, seed=0):
    """wall thickness (mm) at n points spread evenly over the surface: the way through the material along the inward normal"""
    p, f = trimesh.sample.sample_surface(m, n, seed=seed)
    d = -m.face_normals[f]
    h, i, _ = m.ray.intersects_location(p + d * 1e-3, d, multiple_hits=False)
    return np.linalg.norm(h - p[i], axis=1)


def section(m, origin, normal):
    """the cut face as shapely polygons (mm) in a plane whose axes are the two others, in x, y, z order (normal along x, y or z)"""
    s = m.section(plane_origin=origin, plane_normal=normal)
    if s is None:
        return shapely.Polygon()
    keep = [i for i in range(3) if abs(normal[i]) < .5]
    L = [shapely.Polygon(d[:, keep]).buffer(0) for d in s.discrete if len(d) > 3]
    out = shapely.Polygon()
    for g in sorted(L, key=lambda g: -g.area):
        out = out.symmetric_difference(g)
    return out


def outline(m, at=.5):
    """the outer outline of the cut across the longest direction: polygon without its holes, and the length"""
    e = np.ptp(m.vertices, 0)
    k = int(e.argmax())
    o = m.bounds[0] + e * at
    s = m.section(plane_origin=o, plane_normal=np.eye(3)[k])
    keep = [i for i in range(3) if i != k]
    g = shapely.union_all([shapely.Polygon(d[:, keep]).buffer(0) for d in s.discrete if len(d) > 3])
    g = g.buffer(2).buffer(-2)
    return max(getattr(g, "geoms", [g]), key=lambda g: g.area), float(e[k])


def second_moments(g):
    """area and second moments about the centroid (mm2, mm4) of a shapely polygon with holes: A, Ixx = int y^2, Iyy = int x^2"""
    A = Sx = Sy = Ix = Iy = 0.
    for p in getattr(g, "geoms", [g]):
        for r, s in [(p.exterior, 1)] + [(h, -1) for h in p.interiors]:
            x, y = np.array(r.coords).T[:2]
            c = x[:-1] * y[1:] - x[1:] * y[:-1]
            t = s * np.sign(c.sum())
            A += t * c.sum() / 2
            Sx += t * ((y[:-1] + y[1:]) * c).sum() / 6
            Sy += t * ((x[:-1] + x[1:]) * c).sum() / 6
            Ix += t * ((y[:-1] ** 2 + y[:-1] * y[1:] + y[1:] ** 2) * c).sum() / 12
            Iy += t * ((x[:-1] ** 2 + x[:-1] * x[1:] + x[1:] ** 2) * c).sum() / 12
    return A, Ix - Sx ** 2 / A, Iy - Sy ** 2 / A


def arm_files():
    """the moving links and base of the closed makers' arms, as published"""
    R, p = HOME / "examples/robots", os.path.join
    lr = CAD / "fanuc"
    return {
        "FANUC LR Mate 200iD": [lr / f"lrmate200id/{j}.dae" for j in ("base", "j1", "j2", "j3", "j4", "j5", "j6")],
        "FANUC CRX-5iA": [lr / f"crx5ia/{j}.dae" for j in ("base", "j1", "j2", "j3", "j4", "j5", "j6")],
        "FANUC CRX-10iA/L": [lr / f"crx10ia_l/{j}.dae" for j in ("base", "j1", "j2", "j3", "j4", "j5", "j6")],
        "ABB IRB 1200-5/0.9": [R / "abb_irb1200/meshes/abb_irb1200_support/meshes/irb1200_5_90/visual" / f"{j}.dae" for j in ("base_link", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6")],
        "KUKA KR 6 R900 sixx": [R / "kuka_kr6r900/meshes/kuka_kr6_support/meshes" / j for j in ("kr6_agilus/visual/base_link.dae", "kr6_agilus/visual/link_1.dae", "kr6r900sixx/visual/link_2.dae", "kr6_agilus/visual/link_3.dae", "kr6r900sixx/visual/link_4.dae", "kr6_agilus/visual/link_5.dae", "kr6_agilus/visual/link_6.dae")],
        "UR5e": [R / "ur5e/meshes/ur_description/meshes/ur5e/visual" / f"{j}.dae" for j in ("base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3")],
    }
