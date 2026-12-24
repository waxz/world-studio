"""Read a STEP file part by part: name, count, volume, surface, size, holes, and a mesh for pictures and wall thickness.
    python tools/cad_parts.py OUT.json FILE.step [...]      (one JSON and one folder of meshes next to it, named after OUT)
Volumes are exact (from the solids). Several files are read one after another; a file with an assembly gives every different part once, with its count."""
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

face_of = getattr(TopoDS, "Face_s", None) or TopoDS.Face


def name(label):
    a = TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"


def entry(label):
    k = []
    while not label.IsRoot():
        k.append(str(label.Tag()))
        label = label.Father()
    return ":".join(k)


def each(shape, kind):
    e = TopExp_Explorer(shape, kind)
    while e.More():
        yield e.Current()
        e.Next()


def mesh(shape, fine):
    BRepMesh_IncrementalMesh(shape, fine, False, .5, True)
    V, F, k = [], [], 0
    for f in each(shape, TopAbs_FACE):
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(face_of(f), loc)
        if t is None:
            continue
        T = loc.Transformation()
        V += [(p.X(), p.Y(), p.Z()) for p in (t.Node(i).Transformed(T) for i in range(1, t.NbNodes() + 1))]
        for i in range(1, t.NbTriangles() + 1):
            a, b, c = t.Triangle(i).Get()
            F.append((k + a - 1, k + c - 1, k + b - 1) if f.Orientation() == TopAbs_REVERSED else (k + a - 1, k + b - 1, k + c - 1))
        k += t.NbNodes()
    return np.array(V, np.float32).reshape(-1, 3), np.array(F, np.int32).reshape(-1, 3)


def measure(shape):
    g, s, b = GProp_GProps(), GProp_GProps(), Bnd_Box()
    BRepGProp.VolumeProperties_s(shape, g)
    BRepGProp.SurfaceProperties_s(shape, s)
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = (b.CornerMin(), b.CornerMax()) if not b.IsVoid() else (None, None)
    x = [f() for c in (lo, hi) for f in (c.X, c.Y, c.Z)] if lo else [0] * 6
    holes = Counter()
    for f in each(shape, TopAbs_FACE):                  # inner cylinders: the material lies outside
        f = face_of(f)
        a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Cylinder and (f.Orientation() == TopAbs_REVERSED) == a.Cylinder().Position().Direct():
            ax, r = a.Cylinder().Axis(), a.Cylinder().Radius()
            d, p = ax.Direction(), ax.Location()
            d, p = np.array([d.X(), d.Y(), d.Z()]), np.array([p.X(), p.Y(), p.Z()])
            d = d * np.sign(d[np.argmax(np.abs(d))])
            holes[(round(2 * r, 2), *np.round(p - d * (p @ d), 1), *np.round(d, 2))] += 1
    dia = Counter(k[0] for k in holes)
    return dict(solids=sum(1 for _ in each(shape, TopAbs_SOLID)), volume_cm3=abs(g.Mass()) / 1e3, area_cm2=s.Mass() / 100, size_mm=[round(x[i + 3] - x[i], 1) for i in range(3)], holes={str(k): v for k, v in sorted(dia.items())})


def read(path, out, fine):
    doc, r = TDocStd_Document(TCollection_ExtendedString("x")), STEPCAFControl_Reader()
    r.SetNameMode(True)
    if r.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError(f"cannot read {path}")
    r.Transfer(doc)
    st, top, seen, place = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), TDF_LabelSequence(), {}, []
    st.GetFreeShapes(top)

    def walk(label, loc, trail):
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            c = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, c)
            for i in range(1, c.Length() + 1):
                ref = TDF_Label()
                XCAFDoc_ShapeTool.GetReferredShape_s(c.Value(i), ref)
                walk(ref, loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(c.Value(i))), trail + [name(ref)])
            return
        k = entry(label)
        seen.setdefault(k, label)
        t = loc.Transformation()
        place.append((k, trail, [[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]))

    for i in range(1, top.Length() + 1):
        walk(top.Value(i), TopLoc_Location(), [name(top.Value(i))])
    count, rows = Counter(p[0] for p in place), []
    for n, (k, label) in enumerate(seen.items()):
        shape = XCAFDoc_ShapeTool.GetShape_s(label)
        m = measure(shape)
        V, F = mesh(shape, fine)
        np.savez_compressed(out / f"{path.stem}_{n:03d}.npz", v=V, f=F)
        rows.append(dict(file=path.name, id=n, name=name(label), count=count[k], mesh=f"{path.stem}_{n:03d}.npz", **m, places=[dict(trail=t, pose=p) for q, t, p in place if q == k]))
    return rows


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.with_suffix("").mkdir(parents=True, exist_ok=True)
    R = []
    for p in map(Path, sys.argv[2:]):
        R += read(p, out.with_suffix(""), .15)
        print(p.name, len(R), flush=True)
    out.write_text(json.dumps(R))
