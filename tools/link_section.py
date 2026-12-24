"""The reBot's link parts as beams: cross-sections of the machined parts along the link, their area and second moments, and the bending stress and bend they mean.
A beam estimate, not a finite element analysis: no holes' stress peaks, no bearings, no screws. PYTHONPATH=robotnode/src:linkmsg/src python tools/link_section.py"""
import json
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
M = ROOT / "examples/rebot_b601_rs/model/meshes/visual"
E, RHO, YIELD = 69e9, 2700, 276e6                                          # aluminium 6061-T6
CASE = {"upper arm": ("cnc2", .236, 36 + 0.0), "forearm": ("cnc3", .228, 14 / .29 * (.29 + .228))}     # the most bending moment: the shoulder's peak; joint 4's peak carried back to the elbow
out = {}
for n, (f, L, Mb) in CASE.items():
    m = trimesh.load(next(M.glob(f"{f}.*")), force="mesh")
    ax = int(np.argmax(np.ptp(m.vertices, axis=0)))
    lo, hi = m.bounds[:, ax]
    S = []
    for t in np.linspace(.15, .85, 29):
        o, nrm = np.zeros(3), np.eye(3)[ax]
        o[ax] = lo + t * (hi - lo)
        s = m.section(plane_origin=o, plane_normal=nrm)
        if s is None:
            continue
        P, _ = s.to_2D()
        A = Ix = Iy = 0.0
        pts = []
        polys = P.polygons_full
        cx = sum(p.area * p.centroid.x for p in polys) / max(sum(p.area for p in polys), 1e-12)
        cy = sum(p.area * p.centroid.y for p in polys) / max(sum(p.area for p in polys), 1e-12)
        g = 120
        b = P.bounds
        X, Y = np.meshgrid(np.linspace(b[0][0], b[1][0], g), np.linspace(b[0][1], b[1][1], g))
        import shapely
        ins = np.zeros(X.shape, bool)
        for p in polys:
            ins |= shapely.contains_xy(p, X, Y)
        da = (X[0, 1] - X[0, 0]) * (Y[1, 0] - Y[0, 0])
        A, Ix, Iy = ins.sum() * da, (((Y - cy) ** 2) * ins).sum() * da, (((X - cx) ** 2) * ins).sum() * da
        S.append((t, A, min(Ix, Iy), max(Ix, Iy), (b[1] - b[0]).max() / 2, (b[1] - b[0]).min() / 2))
    S = np.array(S)
    vol = float(m.volume) if m.is_watertight else None
    I = S[:, 2]
    w = 1 / np.mean(1 / I)
    out[n] = dict(part=f, watertight=bool(m.is_watertight), mass_kg=None if vol is None else vol * RHO, size_mm=(1e3 * np.ptp(m.vertices, axis=0)).round(1).tolist(), area_mm2=[float(1e6 * S[:, 1].min()), float(1e6 * np.median(S[:, 1]))],
                  I_weak_mm4=[float(1e12 * I.min()), float(1e12 * np.median(I))], I_strong_mm4=[float(1e12 * S[:, 3].min()), float(1e12 * np.median(S[:, 3]))], moment_nm=Mb,
                  stress_weak_mpa=float((Mb * S[:, 5] / I).max() / 1e6), stress_strong_mpa=float((Mb * S[:, 4] / S[:, 3]).max() / 1e6))
    print(n, json.dumps(out[n]))
(ROOT / "docs/design-validation/link_section.json").write_text(json.dumps(out, indent=1), newline="\n")
