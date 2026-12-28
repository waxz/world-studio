"""Level 1 rack-and-pinion check on an assembly STEP (any orientation): the pinion and racks measured on the exact B-rep (tooth count,
module, circular pitch; rack pitch and pressure angle), then the pinion turned step by step, the racks moved by the ideal ratio, and at
each opening each rack's free play (Coal on 0.002 mm meshes) and the fingers' clearance to the fixed parts.

    python tools/rack_pinion_check.py ASSEMBLY.step --gear GEAR-1M16C --rack 02_Rack --moving 01_Finger,02_Slider_Extension,SLIDER \
        --rotating 02_Gear_Connector --group "Gripper|Link6" --out result.json [--travel -60,60 --step-mm 1 --fix-pitch]

The racks' fingers: the moving parts each rack touches as built (and those they touch); "open" is the turning that moves them apart.
"""
import argparse, json, re, sys, time
from pathlib import Path
import numpy as np
import coal
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
import time
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location

FINE, COARSE = 0.002, 0.03   # mm: tessellation of the teeth, of the other parts


def load(path, keep=lambda name, group: True):
    from pathlib import Path
    path = Path(path)
    t0 = time.time()
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    rd = STEPCAFControl_Reader(); rd.SetNameMode(True)
    assert rd.ReadFile(str(path)) == IFSelect_RetDone and rd.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name_of(lab):
        n = TDataStd_Name()
        return n.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), n) else ""
    out = []

    def walk(lab, loc, trail):
        if st.IsAssembly_s(lab):
            comps = TDF_LabelSequence(); st.GetComponents_s(lab, comps)
            nm = name_of(lab)
            for k in range(1, comps.Length() + 1):
                c = comps.Value(k); ref = TDF_Label()
                if st.GetReferredShape_s(c, ref):
                    walk(ref, loc * st.GetLocation_s(c), trail + ([nm] if nm else []))
        else:
            g = " / ".join(trail)
            if keep(name_of(lab), g):
                out.append((name_of(lab), g, st.GetShape_s(lab).Moved(loc)))
    free = TDF_LabelSequence(); st.GetFreeShapes(free)
    for k in range(1, free.Length() + 1):
        walk(free.Value(k), TopLoc_Location(), [])
    print(f"read {path.name}: {len(out)} parts kept ({time.time() - t0:.0f} s)", flush=True)
    return out


def tess(sh, defl):
    BRepMesh_IncrementalMesh(sh, defl, False, 0.05 if defl < 0.01 else 0.3, True)
    V, F, base = [], [], 0
    ex = TopExp_Explorer(sh, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current()); loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None and tri.NbTriangles():
            tr = loc.Transformation()
            pts = np.array([[(p := tri.Node(j).Transformed(tr)).X(), p.Y(), p.Z()] for j in range(1, tri.NbNodes() + 1)])
            t = np.array([tri.Triangle(j).Get() for j in range(1, tri.NbTriangles() + 1)]) - 1
            if face.Orientation() == TopAbs_REVERSED:
                t = t[:, ::-1]
            V.append(pts); F.append(t + base); base += len(pts)
        ex.Next()
    return np.vstack(V), np.vstack(F)


def bvh(V, F):
    m = coal.BVHModelOBBRSS(); m.beginModel(len(F), len(V))
    v = coal.StdVec_Vec3s(); t = coal.StdVec_Triangle()
    for x in V.astype(np.float64):
        v.append(x)
    for a, b, c in F.astype(int):
        t.append(coal.Triangle(int(a), int(b), int(c)))
    m.addSubModel(v, t); m.endModel()
    return m


def bbox(sh):
    b = Bnd_Box(); BRepBndLib.Add_s(sh, b); lo, hi = b.CornerMin(), b.CornerMax()
    return np.array([lo.X(), lo.Y(), lo.Z()]), np.array([hi.X(), hi.Y(), hi.Z()])


def faces(sh):
    ex = TopExp_Explorer(sh, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); yield f, BRepAdaptor_Surface(f); ex.Next()


def centroid(f):
    pr = GProp_GProps(); BRepGProp.SurfaceProperties_s(f, pr); c = pr.CentreOfMass(); return np.array([c.X(), c.Y(), c.Z()])


def pinion_geometry(sh):
    """Axis (point, direction), tooth count, tip radius, module, circular pitch: from the tip lands (the largest cylinder, one a tooth)."""
    cyl = []
    for f, s in faces(sh):
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder(); a = c.Axis(); p, d = a.Location(), a.Direction()
            cyl.append((round(c.Radius(), 5), np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()]), f))
    r_tip = max(r for r, *_ in cyl)
    tips = [x for x in cyl if abs(x[0] - r_tip) < 1e-6]
    A, a = tips[0][1], tips[0][2] / np.linalg.norm(tips[0][2])
    e1 = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(a, e1)
    ang = np.sort([np.degrees(np.arctan2((centroid(f) - A) @ e2, (centroid(f) - A) @ e1)) % 360 for *_, f in tips])
    z = len(tips)
    m = 2 * r_tip / (z + 2)
    bores = sorted({r for r, p, d, f in cyl if abs(abs(d @ a) - 1) < 1e-6 and np.linalg.norm(np.cross(p - A, a)) < 1e-4 and r < r_tip * 0.6})
    return {"axis_point": A, "axis": a, "teeth": z, "tip_radius": r_tip, "module": m, "pitch_radius": m * z / 2,
            "circular_pitch": np.pi * m, "tooth_spacing_deg": float(np.diff(np.concatenate([ang, [ang[0] + 360]])).mean()),
            "spacing_std_deg": float(np.diff(np.concatenate([ang, [ang[0] + 360]])).std()), "coaxial_radii": bores}


def rack_geometry(sh, a):
    """Direction (along its length, across the pinion's axis), pitch and pressure angle from its slanted flank planes."""
    lo, hi = bbox(sh); ext = hi - lo
    u = np.eye(3)[int(np.argmax(ext))]
    groups = {}
    for f, s in faces(sh):
        if s.GetType() != GeomAbs_Plane:
            continue
        ax = s.Plane().Axis(); d, p = ax.Direction(), ax.Location()
        n = np.array([d.X(), d.Y(), d.Z()]); P = np.array([p.X(), p.Y(), p.Z()])
        if abs(n @ a) > 1e-3 or not 0.1 < abs(n @ u) < 0.99:
            continue   # not a flank
        n = n if n @ u > 0 else -n
        key = tuple(np.round(n, 3))
        groups.setdefault(key, []).append((float(n @ P) / float(n @ u), n))   # where the flank crosses the rack's axis line, along u
    out = []
    for key, v in groups.items():
        zs = np.sort([x[0] for x in v]); nm = np.mean([x[1] for x in v], axis=0); nm /= np.linalg.norm(nm)
        if len(zs) > 2:
            d = np.diff(zs)
            out.append({"flanks": len(zs), "pitch": float(np.median(d)), "pitch_std": float(d.std()),
                        "pressure_angle_deg": float(np.degrees(np.arccos(min(1.0, abs(nm @ u)))))})
    return u, out


def rot(a, th):
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("step"); ap.add_argument("--gear", required=True); ap.add_argument("--rack", required=True)
    ap.add_argument("--moving", default=""); ap.add_argument("--rotating", default=""); ap.add_argument("--group", default=".")
    ap.add_argument("--travel", default="-60,60"); ap.add_argument("--step-mm", type=float, default=1.0)
    ap.add_argument("--fix-pitch", action="store_true"); ap.add_argument("--geometry-only", action="store_true")
    ap.add_argument("--out", required=True)
    o = ap.parse_args()
    t0 = time.time()
    moving_names = [x for x in o.moving.split(",") if x]; rotating = [x for x in o.rotating.split(",") if x]
    parts = load(o.step, lambda n, g: n in (o.gear, o.rack) or re.search(o.group, g) is not None)
    gear = [p for p in parts if p[0] == o.gear][0]
    racks = [p for p in parts if p[0] == o.rack]
    G = pinion_geometry(gear[2])
    A, a, R = G["axis_point"], G["axis"], G["pitch_radius"]
    print(f"pinion {o.gear}: {G['teeth']} teeth {G['tooth_spacing_deg']:.4f}° apart (std {G['spacing_std_deg']:.5f}), tip Ø{2 * G['tip_radius']:.3f}, "
          f"module {G['module']:.4f}, circular pitch {G['circular_pitch']:.5f} mm; coaxial bores/bosses Ø{[round(2 * r, 3) for r in G['coaxial_radii']]}", flush=True)
    rk = []
    for r in racks:
        u, fl = rack_geometry(r[2], a)
        lo, hi = bbox(r[2]); c = (lo + hi) / 2
        off = (c - A) - ((c - A) @ a) * a
        sgn = float(np.sign(np.cross(a, off / np.linalg.norm(off)) @ u))   # +theta about a: this rack moves sgn * u
        rk.append({"part": r, "u": u, "sign": sgn, "flanks": fl, "offset": off})
        for x in fl:
            print(f"rack {o.rack} at offset {np.round(off, 2)}: {x['flanks']} flanks, pitch {x['pitch']:.5f} mm (std {x['pitch_std']:.6f}), "
                  f"pressure angle {x['pressure_angle_deg']:.3f}°; along {u}", flush=True)
    rack_pitch = float(np.mean([x["pitch"] for k in rk for x in k["flanks"]]))
    print(f"rack pitch {rack_pitch:.5f} against the pinion's {G['circular_pitch']:.5f} mm: {100 * (rack_pitch / G['circular_pitch'] - 1):+.2f} %", flush=True)
    result = {"pinion": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in G.items()},
              "racks": [{"offset": k["offset"].tolist(), "direction": k["u"].tolist(), "sign": k["sign"], "flanks": k["flanks"]} for k in rk],
              "rack_pitch": rack_pitch, "pitch_error_percent": 100 * (rack_pitch / G["circular_pitch"] - 1)}
    if o.geometry_only:
        json.dump(result, open(o.out, "w"), indent=1); return

    def tf(Rm=np.eye(3), t=np.zeros(3)):
        return coal.Transform3s(Rm, t)
    def pin_tf(th):
        Rm = rot(a, th); return tf(Rm, A - Rm @ A)
    def hit(m1, T1, m2, T2):
        return coal.collide(m1, T1, m2, T2, coal.CollisionRequest(), coal.CollisionResult()) > 0
    def dist(m1, T1, m2, T2):
        return coal.distance(m1, T1, m2, T2, coal.DistanceRequest(), coal.DistanceResult())

    gm = bvh(*tess(gear[2], FINE))
    for k in rk:
        V, F = tess(k["part"][2], FINE)
        if o.fix_pitch:   # scaled along the rack about the pinion's plane to pi m
            s0 = A @ k["u"]; along = V @ k["u"]
            V = V + np.outer((along - s0) * (G["circular_pitch"] / rack_pitch - 1), k["u"])
        k["mesh"] = bvh(V, F)
    # the fingers: moving parts joined to a rack by contact as built (a chain), never across to the other rack's
    mov = [p for p in parts if p[0] in moving_names]
    mm = {id(p): bvh(*tess(p[2], COARSE)) for p in mov}
    I = tf()
    owner = {}
    frontier = [(i, k["part"], k["mesh"]) for i, k in enumerate(rk)]
    while frontier:
        nxt = []
        for i, p, m in frontier:
            for q in mov:
                if id(q) not in owner and dist(m, I, mm[id(q)], I) < 0.05:
                    owner[id(q)] = i; nxt.append((i, q, mm[id(q)]))
        frontier = nxt
    loose = [q[0] for q in mov if id(q) not in owner]
    static = [p for p in parts if p is not gear and p[0] not in rotating and p[0] not in moving_names and p[0] != o.rack]
    sm = [(p[0], bvh(*tess(p[2], COARSE))) for p in static]
    designed = set()
    for q in mov:
        for n, m in sm:
            if dist(mm[id(q)], I, m, I) < 0.05:
                designed.add((q[0], n))
    for k in rk:
        for n, m in sm:
            if dist(k["mesh"], I, m, I) < 0.05:
                designed.add((o.rack, n))
    # which turning opens: the fingers move apart (each group's parts on its side of the pinion, moving outward)
    opens = []
    for i, k in enumerate(rk):
        cs = [((bbox(q[2])[0] + bbox(q[2])[1]) / 2 - A) @ k["u"] for q in mov if owner.get(id(q)) == i]
        if cs:
            opens.append(np.sign(np.mean(cs)) * k["sign"])
    open_sign = float(np.sign(np.sum(opens))) or 1.0
    print(f"fingers: {[[q[0] for q in mov if owner.get(id(q)) == i] for i in range(len(rk))]}; loose {loose}; designed contacts {sorted(designed)}; "
          f"opening = theta {'+' if open_sign > 0 else '-'} ({time.time() - t0:.0f} s)", flush=True)

    half = rack_pitch / 2 + 0.1
    def free_play(k, th):
        Tg = pin_tf(th); base = k["sign"] * R * th
        clear = lambda d: not hit(gm, Tg, k["mesh"], tf(t=(base + d) * k["u"]))
        grid = np.arange(-half, half + 1e-9, 0.02); ok = np.array([clear(d) for d in grid])
        if not ok.any():
            return None
        idx = np.flatnonzero(ok); b0 = idx[np.argmin(np.abs(grid[idx]))]; i0 = i1 = b0
        while i0 > 0 and ok[i0 - 1]: i0 -= 1
        while i1 < len(ok) - 1 and ok[i1 + 1]: i1 += 1
        def edge(inside, outside):
            for _ in range(12):
                mid = (inside + outside) / 2; inside, outside = (mid, outside) if clear(mid) else (inside, mid)
            return inside
        lo = edge(grid[i0], grid[i0] - 0.02) if i0 > 0 else grid[0]; hi = edge(grid[i1], grid[i1] + 0.02) if i1 < len(ok) - 1 else grid[-1]
        return {"lo": float(lo), "hi": float(hi), "play": float(hi - lo), "centre": float((lo + hi) / 2)}
    rows = []
    t_lo, t_hi = (float(x) for x in o.travel.split(","))
    for s in np.round(np.arange(t_lo, t_hi + 1e-9, o.step_mm), 3):
        th = open_sign * s / R
        row = {"open_mm": float(s), "theta_deg": float(np.degrees(th)), "racks": [free_play(k, th) for k in rk]}
        worst = (np.inf, "")
        for i, k in enumerate(rk):
            T = tf(t=k["sign"] * R * th * k["u"])
            for nm, m in [(o.rack, k["mesh"])] + [(q[0], mm[id(q)]) for q in mov if owner.get(id(q)) == i]:
                for n, smesh in sm:
                    if (nm, n) in designed:
                        continue
                    d = dist(m, T, smesh, I)
                    if d < worst[0]:
                        worst = (d, f"{nm} ({i}) / {n}")
        if len(rk) == 2:
            T0, T1 = tf(t=rk[0]["sign"] * R * th * rk[0]["u"]), tf(t=rk[1]["sign"] * R * th * rk[1]["u"])
            g0 = [mm[id(q)] for q in mov if owner.get(id(q)) == 0]; g1 = [mm[id(q)] for q in mov if owner.get(id(q)) == 1]
            row["fingers_mm"] = float(min((dist(x, T0, y, T1) for x in g0 for y in g1), default=np.inf))
        row["parts_min"] = {"mm": float(worst[0]), "pair": worst[1]}
        rows.append(row)
        if abs(s % 5) < 1e-9:
            f = lambda r: "no free place" if r is None else f"play {r['play']:.3f}"
            print(f"open {s:6.1f}: {' | '.join(f(r) for r in row['racks'])} | parts {worst[0]:.3f} ({worst[1]}) | fingers {row.get('fingers_mm', np.nan):.2f} ({time.time() - t0:.0f} s)", flush=True)
    result.update(rows=rows, designed=sorted(designed), loose=loose, fix_pitch=o.fix_pitch, open_sign=open_sign)
    json.dump(result, open(o.out, "w"), indent=1)


if __name__ == "__main__":
    main()
