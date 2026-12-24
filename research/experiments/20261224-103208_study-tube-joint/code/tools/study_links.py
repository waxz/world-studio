"""How far do reBot's two links let the tool drop, with the real parts and with closed links that use the same screw holes?
Bodies are meshed from the maker's STEP files, joined at their screws (small rigid spots) or bonded; units N, mm, MPa. Load: 2 kg at the tool, arm stretched and level."""
import multiprocessing as mp
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "8")
os.environ.setdefault("MKL_NUM_THREADS", "8")
import gmsh
import numpy as np
import skfem as fem
from pypardiso import PyPardisoSolver
from skfem.models.elasticity import lame_parameters, linear_elasticity

import exprec
from study_cad_fem import E as E_AL, NU, bar_check
from study_cad_shapes import CAD

D = CAD / "rebot/hardware/reBot_B601_RS"
ZI, T0, F = 29.75, 3., 2 * 9.81                                  # inner face of the plates, their thickness, load
RHO = dict(al=2.68e-6, abs=1.05e-6)                              # kg/mm3 (5052; ABS solid)
E_ABS, FILL = dict(solid=2200., printed=700.), .30               # MPa: solid ABS, and an assumed value for the print with 30 % filling
# upper arm: x from the shoulder axis, y up from it; forearm: coordinates of the maker's assembly, elbow axis at (216, 145), wrist axis at (-12, 217.73)
ARM = dict(upper=dict(hub=(0., 0.), tip=(236., 0.), rh=33., rt=33., out=1, box=(51., -14.5), sx=(57., 179.), sy=(-6.5, 17.5), rest=508., cut=(88., 148.), add=.3 * 236),
           fore=dict(hub=(216., 145.), tip=(-12., 217.73), rh=15., rt=28.5, out=-1, box=(31., 198.7), sx=(37., 159.), sy=(206.73, 230.73), rest=280., cut=(68., 128.), add=.3 * 228))
SCREWS = [(i, j, s) for i in (0, 1) for j in (0, 1) for s in (-1, 1)]
CLAMP_N = 1150 / (.16 * .5 + .58 * 2.675 * .1 + .5 * 4.6 * .1)   # preload of one M3 8.8 at 1.15 N m, friction 0.10


# ---- shapes ----------------------------------------------------------------------------------------------------------
def step(name, kind="Metal_Parts", move=(0, 0, 0), turn=False, mirror=False):
    o = gmsh.model.occ
    v = [e for e in o.importShapes(str(D / kind / f"{name}.step")) if e[0] == 3]
    if turn:
        o.rotate(v, 0, 0, 0, 0, 0, 1, np.pi)
    o.translate(v, *move)
    if mirror:
        o.mirror(v, 0, 0, 1, 0)
    return v


def holes(a, z, h, r=1.6):
    return [(3, gmsh.model.occ.addCylinder(x, y, z, 0, 0, h, r)) for x in a["sx"] for y in a["sy"]]


ELBOW = {"bracket left": ("2-RSM3-ROTATOR-L", 33.25), "bracket right": ("2-RSM3-ROTATOR-R", -33.25), "cross piece": ("2-SPACE-UP-2", 0)}      # carry the forearm's plates at the elbow motor
PAD = [(159., 217.73), (174., 202.73), (174., 232.73), (189., 217.73)]                                                                        # bracket to plate, both sides
BAR = [(174., 208.73), (174., 223.23)]                                                                                                       # plate to cross piece, both sides


def plates(link, straight):
    o, a = gmsh.model.occ, ARM[link]
    if not straight:
        if link == "upper":
            return step("2-LINK-2_3", move=(0, 0, ZI)) + step("2-LINK-2_3", move=(0, 0, ZI), mirror=True)
        return step("2-LINK-3_4-L", move=(230, 146.73, ZI)) + step("2-LINK-3_4-R", move=(230, 146.73, -ZI))
    ends = [(0, 0, 33.5, 22.5), (236, 0, 33.5, 22.5)] if link == "upper" else [(-12, 217.73, 28.5, 20), (174, 217.73, 28.5, 0)]
    out = []
    for z in (ZI, -ZI - T0):
        s = [(3, o.addCylinder(x, y, z, 0, 0, T0, r)) for x, y, r, _ in ends]
        s = o.fuse(s, [(3, o.addBox(ends[0][0], a["box"][1], z, ends[1][0] - ends[0][0], 40, T0))])[0]
        out += o.cut(s, [(3, o.addCylinder(x, y, z, 0, 0, T0, r)) for x, y, _, r in ends if r] + holes(a, z, T0) + [(3, o.addCylinder(x, y, z, 0, 0, T0, 1.6)) for x, y in PAD + BAR if link == "fore"])[0]
    return out


def core(link, t):
    """the part between the plates: the maker's printed box (t = 0) or a rectangular aluminium tube 40 x 59.5 mm with wall t"""
    o, a = gmsh.model.occ, ARM[link]
    if not t:
        return step("1-SPACE-UP", "3D_Printed_Parts", *(((0, 79.25, 0), True) if link == "upper" else ((216, 145, 0), False)))
    x, y = a["box"]
    s = o.cut([(3, o.addBox(x, y, -ZI, 134, 40, 2 * ZI))], [(3, o.addBox(x - 1, y + t, -ZI + t, 136, 40 - 2 * t, 2 * (ZI - t)))])[0]
    return o.cut(s, holes(a, -ZI, 2 * ZI))[0]


TRIES = ((1, 2.5, 6, 6, 1), (.4, 2, 14, 5, 10), (.4, 2, 14, 6, 1), (.4, 2, 8, 6, 1), (.3, 2, 14, 5, 10))      # part of the size, smallest element = size / second, elements per turn, surface and volume method


def mesh(link, metal, inside, size):
    """points, elements, material of each element (0 aluminium, 1 plastic), volumes; all touching bodies are bonded. Small fillets of the maker's parts can defeat one setting, so several are tried"""
    for k in TRIES:
        try:
            return mesh_once(metal, inside, size * k[0], *k[1:])
        except Exception as e:
            print("mesh again:", link, str(e)[:60], flush=True)
            if gmsh.isInitialized():
                gmsh.finalize()
    raise RuntimeError(f"no mesh for {link}")


def mesh_once(metal, inside, size, lo, curve, flat, full):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    o, own = gmsh.model.occ, {}
    a = [e for f in metal for e in f()]
    b = inside() if inside else []
    if len(a) + len(b) > 1:
        _, back = o.fragment(a + b, [])
        for k, v in enumerate(back):
            own.update({t: int(k >= len(a)) for _, t in v})
    else:
        own = {t: 0 for _, t in a + b}
    o.synchronize()
    for k, v in dict(MeshSizeMax=size, MeshSizeMin=size / lo, MeshSizeFromCurvature=curve, Algorithm=flat, Algorithm3D=full).items():
        gmsh.option.setNumber("Mesh." + k, v)
    gmsh.model.mesh.generate(3)
    tag, xyz, _ = gmsh.model.mesh.getNodes()
    at = np.zeros(int(tag.max()) + 1, int)
    at[tag.astype(int)] = np.arange(len(tag))
    T, mat, vol, P = [], [], [0., 0.], xyz.reshape(-1, 3)
    for _, t in gmsh.model.getEntities(3):
        n = at[gmsh.model.mesh.getElementsByType(4, t)[1].astype(int)].reshape(-1, 4)
        p, v = P[n], o.getMass(3, t)
        got = np.abs(np.einsum("ij,ij->i", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0])).sum() / 6
        assert abs(got / v - 1) < .03, f"mesh fills {got / v:.3f} of a body"
        T.append(n)
        mat.append(np.full(len(n), own[t]))
        vol[own[t]] += v
    gmsh.finalize()
    used, T = np.unique(np.vstack(T), return_inverse=True)
    return P[used], T.reshape(-1, 4), np.concatenate(mat), vol


# ---- stiffness between rigid spots -------------------------------------------------------------------------------------
def condense(P, T, mat, E, sets):
    """stiffness between rigid node sets, six rows and columns each (move x, y, z, turn about x, y, z)"""
    m, e = fem.MeshTet(P.T, T.T), fem.ElementVector(fem.ElementTetP2())
    b = fem.Basis(m, e, intorder=2)
    K = sum(fem.asm(linear_elasticity(*lame_parameters(E[k], NU)), fem.Basis(m, e, intorder=2, elements=np.flatnonzero(mat == k))) for k in np.unique(mat)).tocsr()
    X, comp = b.doflocs, np.zeros(b.N, int)
    for d in range(3):
        for dofs in (b.nodal_dofs, b.edge_dofs):
            comp[dofs[d]] = d
    U, fixed = np.zeros((b.N, 6 * len(sets))), np.zeros(b.N, bool)
    for k, (f, ref) in enumerate(sets):
        M = np.flatnonzero(f(X) & ~fixed)
        assert len(M) > 20, (k, len(M))
        fixed[M] = True
        r = X[:, M] - np.asarray(ref, float)[:, None]
        for j in range(3):
            U[M[comp[M] == j], 6 * k + j] = 1
            U[M, 6 * k + 3 + j] = np.cross(np.eye(3)[j], r.T)[np.arange(len(M)), comp[M]]
    I, B = np.flatnonzero(~fixed), np.flatnonzero(fixed)
    s = PyPardisoSolver()
    U[I] = s.solve(K[I][:, I].tocsr(), -(K[I][:, B] @ U[B]))
    s.free_memory(everything=True)
    return U.T @ (K @ U), b.N


def near(x, y, r, side=0):
    return lambda X: (np.hypot(X[0] - x, X[1] - y) < r) & ((X[2] * side > 0) if side else True)


def body(job, check=False):
    """one body or bonded group: (link, kind, long) -> stiffness between hub, second hub (forearm), tip and the eight screws it has"""
    link, kind, long, size = job
    a = ARM[link]
    straight = kind.startswith("straight")
    t = float(kind.split("tube")[1]) if "tube" in kind else 0
    inside = (lambda: core(link, t)) if "bonded" in kind or kind == "box" or kind.startswith("tube") else None
    metal = [] if kind == "box" or kind.startswith("tube") else [lambda: step(ELBOW[kind][0])] if kind in ELBOW else [lambda: plates(link, straight)]
    P, T, mat, vol = mesh(f"{link}, {kind}", metal, inside, size)
    if kind in ELBOW:
        P = P + [216, 145, ELBOW[kind][1]]                         # moved after meshing: the mesher is sensitive to rounding
    if check:
        return job, len(T), vol
    if t:
        mat, vol = mat * 0, [sum(vol), 0]
    elif kind == "box":
        mat, vol = mat * 0 + 1, [0, sum(vol)]
    A, sx = dict(a), list(a["sx"])
    if long:                                                       # only the flat middle is drawn out; the steps, the ends and the screws keep their shape
        x0, x1 = a["cut"]
        P = P.copy()
        P[:, 0] += np.clip((P[:, 0] - x0) / (x1 - x0), 0, 1) * a["add"] if link == "upper" else -np.clip((x1 - P[:, 0]) / (x1 - x0), 0, 1) * a["add"]
        grow = (x1 - x0 + a["add"]) / (x1 - x0)
        if link == "upper":
            A["tip"], sx = (a["tip"][0] + a["add"], a["tip"][1]), [sx[0], sx[1] + a["add"]]
        else:
            A["tip"], sx = (a["tip"][0] - a["add"], a["tip"][1]), [sx[0] - a["add"], sx[1]]
        p = P[T]
        v = np.abs(np.einsum("ij,ij->i", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0])) / 6
        vol = [v[mat == 0].sum(), v[mat == 1].sum()]
    names, sets = [], []
    def add(name, f, ref):
        names.append(name)
        sets.append((f, ref))

    if kind in ELBOW:
        side = np.sign(ELBOW[kind][1])
        if side:
            add("hub" if side > 0 else "hub2", near(*A["hub"], a["rh"]), (*A["hub"], side * ZI))
            for k, (u, w) in enumerate(PAD):
                add(f"pad{k}{side:+.0f}", near(u, w, 4.6), (u, w, side * (ZI + T0)))
        else:
            for k, (u, w) in enumerate(BAR):
                for v in (-1, 1):
                    add(f"bar{k}{v:+d}", (lambda X, f=near(u, w, 4.6, v): f(X) & (np.abs(X[2]) > ZI - 4)), (u, w, v * ZI))
        K, n = condense(P, T, mat, (E_AL, E_ABS["solid"]), sets)
        return job, names, K, n, vol
    if metal:
        if link == "upper":
            add("hub", near(*A["hub"], a["rh"]), (*A["hub"], 0))
        else:
            for v in (-1, 1):
                for k, (u, w) in enumerate(PAD):
                    add(f"pad{k}{v:+d}", near(u, w, 4.6, v), (u, w, v * (ZI + T0)))
                for k, (u, w) in enumerate(BAR):
                    add(f"bar{k}{v:+d}", near(u, w, 4.6, v), (u, w, v * ZI))
        add("tip", near(*A["tip"], a["rt"]), (*A["tip"], 0))
    if "bonded" not in kind:
        z = ZI - max(t, .6) - .05
        for i, j, v in SCREWS:
            add(f"screw{i}{j}{v:+d}", (lambda X, f=near(sx[i], a["sy"][j], 4.6, v): f(X) & (np.abs(X[2]) > z)), (sx[i], a["sy"][j], v * ZI))
    K, n = condense(P, T, mat, (E_AL, E_ABS["solid"]), sets)
    return job, names, K, n, vol


def solve(link, long, *bodies, scale=(1,), at_joint=False):
    """tool movement up/down and sideways (mm) under the load, and the largest force across a screw (N)"""
    a = ARM[link]
    names = list(dict.fromkeys(n for b in bodies for n in b[0]))
    K = np.zeros((6 * len(names),) * 2)
    scale = (*scale, *[1] * (len(bodies) - len(scale)))
    for (nm, k), s in zip(bodies, scale):
        i = np.concatenate([6 * names.index(n) + np.arange(6) for n in nm])
        K[np.ix_(i, i)] += s * k
    fixed = {6 * names.index("hub") + i for i in range(6)}
    if "hub2" in names:                                            # the second side of the elbow turns in a bearing
        fixed |= {6 * names.index("hub2") + i for i in range(3)}
    free = [i for i in range(len(K)) if i not in fixed]
    rest = a["out"] * (a["rest"] + (ARM["fore"]["add"] if long and link == "upper" else 0))
    rest = 0 if at_joint else rest
    G = np.zeros((len(K), 2))
    t = 6 * names.index("tip")
    G[t + 1, 0], G[t + 5, 0] = F, F * rest
    G[t + 2, 1], G[t + 4, 1] = F, -F * rest
    u = np.zeros_like(G)
    u[free] = np.linalg.solve(K[np.ix_(free, free)], G[free])
    q = 0.
    for (nm, k), c in list(zip(bodies, scale))[1:2] if len(bodies) > 1 and "screw00-1" in bodies[1][0] else []:
        f = (c * k @ u[np.concatenate([6 * names.index(n) + np.arange(6) for n in nm]), 0]).reshape(-1, 6)
        q = float(np.hypot(f[:, 0], f[:, 1]).max())
    return G[:, 0] @ u[:, 0] / F, G[:, 1] @ u[:, 1] / F, q


# ---- the study ---------------------------------------------------------------------------------------------------------
CASES = [("maker: metal parts only", "plates", None, None, 1), ("maker: printed box on its 8 screws, 30 % filled", "plates", "box", None, E_ABS["printed"] / E_ABS["solid"]),
         ("maker: box solid and bonded (upper limit)", None, None, "bonded", 1), ("straight plates only", "straight", None, None, 1),
         ("closed: straight plates, tube 2 mm, 8 screws", "straight", "tube2", None, 1), ("closed: straight plates, tube 3 mm, 8 screws", "straight", "tube3", None, 1),
         ("closed: straight plates, tube 2 mm, bonded", None, None, "straight bonded tube2", 1)]


def main():
    size = float(sys.argv[1]) if len(sys.argv) > 1 else 5.
    kinds = ["plates", "box", "bonded", "straight", "tube2", "tube3", "straight bonded tube2"]
    jobs = [(k, n, g, size) for g in (False, True) for k in ("fore", "upper") for n in kinds] + [("fore", n, False, size) for n in ELBOW]
    jobs += [("upper", n, False, size * .7) for n in ("plates", "straight bonded tube2")]                          # finer mesh as a check
    with exprec.run("study-links", question="How far do reBot's upper arm and forearm let the tool drop under 2 kg with their real parts, and how much stiffer are closed links that use the same screw holes?",
                    inputs=[D / "Metal_Parts" / f"{n}.step" for n in ("2-LINK-2_3", "2-LINK-3_4-L", "2-LINK-3_4-R", "2-RSM3-ROTATOR-L", "2-RSM3-ROTATOR-R", "2-SPACE-UP-2")] + [D / "3D_Printed_Parts/1-SPACE-UP.step"],
                    settings=dict(load_kg=2, mesh_mm=size, E_MPa=E_AL, abs_MPa=E_ABS, filling=FILL)) as x:
        with mp.get_context("spawn").Pool(3) as pool:
            chk = pool.apply_async(bar_check)
            R = {j: (n, K, N, v) for j, n, K, N, v in pool.imap_unordered(body, jobs, chunksize=1)}
            b, _ = chk.get()
        x.table("solver_check", dict(case=["stretch", "bending, wide side", "bending, thin side", "twist"], fem_over_theory=b))
        rows = []
        for long in (False, True):
            for name, p, c, whole, sc in CASES:
                r = dict(length="x 1.3" if long else "as built", design=name)
                mass = 0
                for link in ("upper", "fore"):
                    g = lambda n: R[link, n, long, size]
                    use = [g(whole)] if whole else [g(p)] + ([g(c)] if c else [])
                    more = [R["fore", n, False, size] for n in ELBOW] if link == "fore" else []
                    d, s, q = solve(link, long, *[(u[0], u[1]) for u in use + more], scale=(1, sc) if c and not whole else (1,))
                    r |= {f"{link}_mm": d, f"{link}_side_mm": s, f"{link}_screw_N": q}
                    m = sum(u[3][0] * RHO["al"] + u[3][1] * RHO["abs"] * (1 if whole else FILL + .15) for u in use + more)   # 0.15: closed outer skins of the print, assumed
                    r[f"{link}_kg"] = m
                r |= dict(both_mm=r["upper_mm"] + r["fore_mm"], both_side_mm=r["upper_side_mm"] + r["fore_side_mm"], kg=r["upper_kg"] + r["fore_kg"])
                rows.append(r)
        t = {k: [r[k] for r in rows] for k in rows[0]}
        x.table("links", t, units={k: k.split("_")[-1] for k in t if k not in ("length", "design")}, about=dict(both_mm="drop of the tool from both links, 2 kg, arm stretched and level", both_side_mm="the same force sideways", kg="link parts incl. the forearm's elbow brackets; print mass estimated"),
                note="ideal grip at the motors, second elbow side turns freely in its bearing, screws as rigid spots of 9 mm across, no contact beside them; motors, gears and bearings rigid")
        el = [R["fore", n, False, size][:2] for n in ELBOW]
        stiff = {g: solve("fore", False, R["fore", g, False, size][:2], *el, scale=(1000,))[0] for g in ("plates", "straight")}
        up = {}                                                    # test T0b: 100 N at the next joint, not at the tool
        for name, p, c, whole, sc in CASES:
            for link in ("upper", "fore"):
                use = [R[link, n, False, size][:2] for n in ((whole,) if whole else (p, c) if c else (p,))]
                up.setdefault(f"{link}_mm_100N", []).append(solve(link, False, *use, *(el if link == "fore" else []), scale=(1, sc) if c and not whole else (1,), at_joint=True)[0] * 100 / F)
        x.table("test_T0b", dict(design=[c[0] for c in CASES], **up), units={k: "mm" for k in up}, note="movement of the next joint for 100 N across the link in the plane of motion, first joint clamped")
        ref, eff = rows[1], dict(design=[], length=[], mass_kg=[], shoulder_Nm=[], payload_kg=[])
        for q in rows:                                             # static torque of the changed parts at the shoulder; the middle of each link carries its mass
            ref = rows[1] if q["length"] == "as built" else rows[1 + len(CASES)]
            g = 1.3 if q["length"] != "as built" else 1.
            du, df = q["upper_kg"] - ref["upper_kg"], q["fore_kg"] - ref["fore_kg"]
            tq = 9.81 * (du * .118 * g + df * (.236 + .114) * g)
            for k, v in dict(design=q["design"], length=q["length"], mass_kg=du + df, shoulder_Nm=tq, payload_kg=-tq / 9.81 / (.464 * g + .280)).items():
                eff[k].append(v)
        x.table("payload_effect", eff, units=dict(mass_kg="kg", shoulder_Nm="N m", payload_kg="kg"), note="against the maker's design with the printed box, same length; arm stretched and level")
        fine = [(n, solve("upper", False, *[(u[0], u[1]) for u in [R["upper", n, False, s]]])[0]) for n in ("plates", "straight bonded tube2") for s in (size, size * .7)]
        x.table("checks", dict(case=["forearm: elbow brackets alone (plates 1000 times stiffer)"] + [f"upper arm, {n}, mesh {s:.1f} mm" for n in ("plates", "straight bonded tube2") for s in (size, size * .7)], drop_mm=[stiff["plates"], *[v for _, v in fine]]))
        x.finding(f"With 2 kg at the stretched tool, both links together let the tool drop {t['both_mm'][2]:.2f} to {t['both_mm'][0]:.2f} mm as built and {t['both_mm'][4]:.2f} mm with closed links on the same screws.")
        print("largest model", max(v[2] for v in R.values()), "M3 friction hold N", round(.15 * CLAMP_N))
        print("|".join(t))
        for r in rows:
            print(" | ".join(f"{v:.3g}" if isinstance(v, (float, np.floating)) else str(v) for v in r.values()))
        for t in (dict(design=[c[0] for c in CASES], **up), eff):
            for q in zip(*t.values()):
                print(" | ".join(f"{v:.3g}" if isinstance(v, (float, np.floating)) else str(v) for v in q))
        print(fine, "brackets", stiff, "bar", np.round(b, 3))


if __name__ == "__main__":
    main()
