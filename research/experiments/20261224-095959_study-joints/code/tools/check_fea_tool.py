"""The studio's strength check (worldstudio/fea_part.py) against known answers that matter for screws and bearings.
  hole     a plate with a hole, pulled: the highest stress at the hole (Peterson's fit for a plate of finite width)
  ring     a thick ring under pressure in its bore (a pressed-in bearing): hoop stress and growth of the bore (Lame)
  seat     a shaft force on a bearing seat: the tool's "cylindrical" support holds all round, a real bearing only pushes
  glue     two discs, the upper one tilted by a moment: parts that are glued (the tool) stay closed, screwed parts open"""
import os
import sys
import tempfile
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("MKL_NUM_THREADS", "4")
os.environ.setdefault("WORLDSTUDIO_FEM_SOLVER", "pardiso")
import gmsh
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "worldstudio/src"))
AL = dict(E=70e9, nu=.33, rho=2700., name="aluminium", **{"yield": 276e6})


def cad(path, make):
    """write a STEP file and list its solids and faces: (tag, centre, area, type)"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    make(gmsh.model.occ)
    gmsh.model.occ.synchronize()
    gmsh.write(str(path))
    gmsh.clear()
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    out = {t: [(abs(f), np.array(gmsh.model.occ.getCenterOfMass(2, abs(f))), gmsh.model.occ.getMass(2, abs(f)), gmsh.model.getType(2, abs(f)))
               for _, f in gmsh.model.getBoundary([(3, t)], combined=False, oriented=False)] for _, t in gmsh.model.getEntities(3)}
    gmsh.finalize()
    return out


def run(spec, d):
    from worldstudio import fea_part
    r = fea_part.run(spec, Path(d) / "out.json", log=lambda *a: None)
    return r, np.load(Path(d) / "out.npz")


def hole(d):
    W, L, t, D, S = 40., 120., 3., 8., 100.
    f = Path(d) / "a.step"
    def make(o):
        b = o.addBox(-L / 2, -W / 2, 0, L, W, t)
        o.cut([(3, b)], [(3, o.addCylinder(0, 0, 0, 0, 0, t, D / 2))])
    (tag, F), = cad(f, make).items()
    end = lambda s: [q[0] for q in F if abs(q[1][0] - s * L / 2) < .01]
    out = []
    for h, fine in ((3., 0), (1.5, 0), (3., .6)):
        bore = [q[0] for q in F if q[3] == "Cylinder"]
        r, z = run(dict(file=str(f), tag=tag, material=AL, h_mm=h, refine_mm=fine, refine_zone_mm=4, supports=[dict(faces=end(-1))] + ([dict(faces=bore, type="elastic", k_normal=1e-9)] if fine else []),
                        loads=[dict(faces=end(1), type="pressure", pressure_mpa=-S)]), d)
        at = np.hypot(z["v"][:, 0], z["v"][:, 1]) < D / 2 * 1.001e-3
        tri = z["f"]
        hoop = z["vm"][at[tri].sum(1) >= 2].max()
        out.append((h, fine, float(hoop)))
    a = D / W
    known = S / (1 - a) * (3 - 3.14 * a + 3.667 * a ** 2 - 1.527 * a ** 3)
    return dict(known_MPa=known, results=[dict(mesh_mm=h, at_hole_mm=q, highest_MPa=s, ratio=s / known) for h, q, s in out])


def ring(d):
    ri, ro, w, p = 13., 20., 8., 10.
    f = Path(d) / "a.step"
    def make(o):
        o.cut([(3, o.addCylinder(0, 0, 0, 0, 0, w, ro))], [(3, o.addCylinder(0, 0, 0, 0, 0, w, ri))])
    (tag, F), = cad(f, make).items()
    bore = [q[0] for q in F if q[3] == "Cylinder" and q[2] < 2 * np.pi * (ri + ro) / 2 * w]
    flat = [q[0] for q in F if q[3] == "Plane" and q[1][2] < 1]
    r, z = run(dict(file=str(f), tag=tag, material=AL, h_mm=2., supports=[dict(faces=flat, type="frictionless"), dict(faces=[q[0] for q in F if q[3] == "Cylinder" and q[0] not in bore], type="elastic", k_normal=1e-6, k_tangent=1e-6)],
                    loads=[dict(faces=bore, type="pressure", pressure_mpa=p)]), d)
    rr = np.hypot(z["v"][:, 0], z["v"][:, 1]) * 1e3
    at = np.abs(rr - ri) < .01
    grow = (np.einsum("ij,ij->i", z["u"][at][:, :2], z["v"][at][:, :2]) / rr[at] * 1e3).mean() * 1e3
    k = ro ** 2 / ri ** 2
    hoop, rad = p * (k + 1) / (k - 1), -p
    vm = np.sqrt(hoop ** 2 - hoop * rad + rad ** 2)
    known = p * ri / AL["E"] * 1e6 * ((k + 1) / (k - 1) + AL["nu"])
    s = z["vm"][at[z["f"]].sum(1) >= 2]
    return dict(growth_known_um=known * 1e3, growth_um=float(grow * 1e3), ratio_growth=float(grow / known), stress_known_MPa=vm, stress_MPa=float(np.median(s)), ratio_stress=float(np.median(s) / vm))


def seat(d):
    """a block with a bore for a 26 mm bearing, 1000 N down: held in the tool's way (all round) and only where a real bearing would push. Two halves, glued, so that one half of the bore can be picked"""
    f = Path(d) / "a.step"
    def make(o):
        for y in (0, -20):
            o.cut([(3, o.addBox(-20, y, 0, 40, 20, 5))], [(3, o.addCylinder(0, 0, 0, 0, 0, 5, 13))])
    S = cad(f, make)
    (tu, Fu), (tl, Fl) = sorted(S.items(), key=lambda q: -np.mean([x[1][1] for x in q[1]]))
    bore = lambda F: [q[0] for q in F if q[3] == "Cylinder"]
    base = [q[0] for q in Fl if abs(q[1][1] + 20) < .01]
    hold = lambda F, k: dict(faces=bore(F), member=k, type="cylindrical", axis=[0, 0, 1], centre_m=[0, 0, 0], axial="fixed", tangential="free")
    out = {}
    for name, sup in (("all round", [hold(Fu, 0), hold(Fl, 1)]), ("pushing half only", [hold(Fl, 1)])):
        r, z = run(dict(file=str(f), h_mm=2., members=[dict(tag=tu, material=AL, name="upper"), dict(tag=tl, material=AL, name="lower")], supports=sup, loads=[dict(faces=base, member=1, force=[0, 1000., 0])]), d)
        b = z["v"][:, 1] < -.01999
        out[name] = dict(move_um=float(z["u"][b, 1].mean() * 1e6), stress_99_MPa=float(np.percentile(z["vm"], 99)))
    return out


def glue(d):
    """the same two discs as the elbow flange of study_joints, tied by the tool: how far does the upper one turn under a tilting moment of 10 N m?"""
    f = Path(d) / "a.step"
    def make(o):
        a = o.cut([(3, o.addCylinder(0, 0, 0, 0, 0, 10, 22))], [(3, o.addCylinder(0, 0, 0, 0, 0, 10, 7.5))])
        b = o.cut([(3, o.addCylinder(0, 0, -6.5, 0, 0, 6.5, 26))], [(3, o.addCylinder(0, 0, -6.5, 0, 0, 6.5, 7.5))])
    S = cad(f, make)
    (ta, Fa), (tb, Fb) = sorted(S.items(), key=lambda q: -np.mean([x[1][2] for x in q[1]]))
    side = [q[0] for q in Fa if q[3] == "Cylinder" and q[2] > 1000]
    base = [q[0] for q in Fb if abs(q[1][2] + 6.5) < .01]
    r, z = run(dict(file=str(f), h_mm=2.5, members=[dict(tag=ta, material=AL, name="A"), dict(tag=tb, material=AL, name="B")], supports=[dict(faces=base, member=1)], loads=[dict(faces=side, member=0, moment=[0, 10., 0])]), d)
    v, u = z["v"], z["u"]
    m = (np.abs(np.hypot(v[:, 0], v[:, 1]) - .022) < 1e-5) & (v[:, 2] > -1e-6)
    return dict(turn_mrad=float(-(u[m, 2] * v[m, 0]).sum() / (v[m, 0] ** 2).sum() * 1e3))


CASES = dict(hole=hole, ring=ring, seat=seat, glue=glue)


def one(k):
    with tempfile.TemporaryDirectory() as d:
        try:
            return k, CASES[k](d)
        except Exception as e:                           # shown, not hidden
            import traceback
            return k, dict(error=traceback.format_exc()[-600:])


if __name__ == "__main__":
    import multiprocessing as mp
    if len(sys.argv) > 1:
        CASES = {k: CASES[k] for k in sys.argv[1:]}
    with mp.get_context("spawn").Pool(4) as pool:
        for k, r in pool.imap_unordered(one, list(CASES)):
            print(k, r, flush=True)
