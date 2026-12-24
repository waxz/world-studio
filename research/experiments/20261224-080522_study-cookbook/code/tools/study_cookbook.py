"""Numbers and figures of the arm-design cookbook (research/cookbook): one running example, a 6-joint arm that carries 1 kg at 0.5 m; and the corrected deflection of reBot's upper arm.
    python tools/study_cookbook.py"""
import json
import multiprocessing as mp
from collections import defaultdict

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import brentq

import exprec
from study_cad_fem import E as E_FEM, bar_check, mesh_step, stiffness, tube
from study_cad_shapes import CAD, HOME

OUT = HOME / "research/cookbook/figures"
G9 = 9.81
L1, L2, LT = .25, .17, .08                           # shoulder to elbow, elbow to wrist, wrist to load (m)
LOAD, GRIP = 1.0, .3                                 # kg
# (name, output peak N m, rated N m, mass kg, rotor inertia kg m2, ratio): maker's data, robotnode's actuator library
MOTORS = {"DM-J4310": (7, 3, .300, 1.8e-5, 10), "RS00": (14, 5, .310, 1e-5, 10), "AKE80-8": (30, 12, .57, 1.47e-4, 8), "DM-J4340P": (27, 9, .375, 2e-5, 40), "RS06": (36, 11, .621, 1.48e-4, 9), "DM-J8009P": (40, 20, .93, 1.118e-4, 9)}
# E GPa, density g/cm3, yield MPa, smallest practical tube wall mm
MATERIALS = {"aluminium 6061-T6": (68.9, 2.70, 276, 1.0), "aluminium 7075-T6": (71.7, 2.81, 503, 1.0), "structural steel": (205, 7.85, 235, .8), "carbon tube, roll wrapped": (90, 1.60, None, 1.0), "PLA, printed": (2.3, 1.24, 51, 1.6)}
BLUE, ORANGE, GREEN, GREY = "#2a78d6", "#d9762b", "#2f9e63", "#777777"
RNG = np.random.default_rng(7)


def rows(**k):
    return {a: list(b) for a, b in k.items()}


# ---- 1. torque, motors -----------------------------------------------------------------------------------------------
def torque(elbow_kg, wrist_kg=.31, tube_kg=(.20, .12), acc=8.0):
    """stretched arm, level: (static N m, inertia kg m2) at the shoulder and at the elbow; point masses at the joints, tubes in their middles"""
    m = np.array([tube_kg[0], elbow_kg + .10, tube_kg[1], 3 * wrist_kg + .10, LOAD + GRIP])    # .10 kg of bracket and screws at each place (assumed)
    r = np.array([L1 / 2, L1, L1 + L2 / 2, L1 + L2, L1 + L2 + LT])
    e = r - L1
    e[:2] = 0
    return [(float((m * d).sum() * G9), float((m * d ** 2).sum()), acc) for d in (r, e)]


def motors(x):
    t, need = defaultdict(list), {}
    first = [(LOAD + GRIP) * G9 * (L1 + L2 + LT), (LOAD + GRIP) * G9 * (L2 + LT)]
    for joint, k in (("elbow", 1), ("shoulder", 0)):
        for n, (peak, rated, mass, _, _) in MOTORS.items():
            elbow = MOTORS[need.get("elbow", n)][2]
            st, I, a = torque(elbow)[k]
            top, mean = st + I * a, st * .7                                   # the arm is stretched only part of the time: 70 % of the stretched torque as the lasting value (assumed)
            ok = peak >= 1.3 * top and rated >= mean
            for c, v in dict(joint=joint, motor=n, static_nm=st, moving_nm=top, lasting_nm=mean, peak_nm=peak, rated_nm=rated, mass_kg=mass, peak_reserve=peak / top, rated_reserve=rated / mean, ok=ok).items():
                t[c].append(v)
        good = [i for i in range(len(t["ok"])) if t["ok"][i] and t["joint"][i] == joint]
        need[joint] = t["motor"][min(good, key=lambda i: t["mass_kg"][i])]
    x.table("motor_choice", t, units=dict(static_nm="N m", moving_nm="N m", lasting_nm="N m", peak_nm="N m", rated_nm="N m", mass_kg="kg"),
            about=dict(moving_nm="static plus 8 rad/s2", lasting_nm="70 % of the static torque", ok="peak at least 1.3 x moving and rated at least the lasting torque"))
    x.table("first_estimate", rows(joint=["shoulder", "elbow"], load_only_nm=first, full_static_nm=[q[0] for q in torque(MOTORS[need["elbow"]][2])]))
    return t, need, first


# ---- 2. tubes --------------------------------------------------------------------------------------------------------
def tube_i(D, t):
    return np.pi / 64 * (D ** 4 - (D - 2 * t) ** 4)


def tool_drop(E, I, L, rest, F):
    """movement of the tool, mm: link of length L bends under force F at a distance `rest` beyond its end; N, mm, MPa"""
    M = F * rest
    end, turn = F * L ** 3 / 3 / E / I + M * L ** 2 / 2 / E / I, F * L ** 2 / 2 / E / I + M * L / E / I
    return end + turn * rest


def materials(x, F, limit=.10):
    t = defaultdict(list)
    for n, (E, rho, sy, tmin) in MATERIALS.items():
        for D in (30., 50., 70.):
            f = lambda w: tool_drop(E * 1e3, tube_i(D, w), 1e3 * L1, 1e3 * (L2 + LT), F) - limit
            w = brentq(f, 1e-3, D / 2 - 1e-6) if f(D / 2 - 1e-6) < 0 else np.nan
            made = max(w, tmin) if w == w else np.nan
            A = np.pi / 4 * (D ** 2 - (D - 2 * made) ** 2)
            for c, v in dict(material=n, diameter_mm=D, wall_needed_mm=w, wall_made_mm=made, mass_g=A * 250 * rho / 1e3).items():
                t[c].append(v)
    x.table("tube_material", t, about=dict(wall_needed_mm=f"wall for which the upper arm alone lets the tool drop {limit} mm under the load"))
    ix = rows(material=MATERIALS, tie=[v[0] / v[1] for v in MATERIALS.values()], beam=[v[0] ** .5 / v[1] for v in MATERIALS.values()], panel=[v[0] ** (1 / 3) / v[1] for v in MATERIALS.values()])
    x.table("material_index", ix, about=dict(tie="E/rho: tube of given diameter, tie", beam="E^(1/2)/rho: solid section free to grow", panel="E^(1/3)/rho: plate free to grow thicker"))
    return t, ix


# ---- 3. screws and bearings ------------------------------------------------------------------------------------------
def joints(x, peak):
    mu, P, d2, Dk = .10, .7, 3.545, 5.75                                      # M4, 8.8, 2.64 N m (Beckhoff table, VDI 2230, friction 0.10); Dk: mean diameter under the head
    pre = lambda T, mu: T * 1e3 / (.159 * P + .578 * d2 * mu + .5 * Dk * mu)
    F = pre(2.64, mu)
    s = rows(friction_in_thread=[.10, .14, .20], preload_n=[pre(2.64, m) for m in (.10, .14, .20)])
    n, r, mus = 6, 20.0, .15                                                  # screws, radius of the screw circle mm, friction between the clamped faces (assumed)
    s["flange_torque_nm"] = [n * f * mus * r / 1e3 for f in s["preload_n"]]
    s["reserve"] = [q / peak for q in s["flange_torque_nm"]]
    x.table("screws", s, units=dict(preload_n="N", flange_torque_nm="N m"), note=f"{n} screws M4 8.8 at 2.64 N m on a circle of radius {r:g} mm, friction {mus} between the faces; reserve against {peak:g} N m")
    M, C = 20.0, 4500.0                                                       # tilting moment N m; dynamic load rating N, an example value
    b = defaultdict(list)
    for span in (10., 20., 30., 50.):
        f = M * 1e3 / span
        L10 = (C / f) ** 3
        for c, v in dict(span_mm=span, bearing_force_n=f, life_mrev=L10, life_h_at_10rpm=L10 * 1e6 / 600, tilt_urad_per_um=1e3 / span).items():
            b[c].append(v)
    x.table("bearing_span", b, note="pair of ball bearings, moment 20 N m, C = 4,500 N (example value)")
    return F, s, b


# ---- 4. geometry, tolerances, calibration ----------------------------------------------------------------------------
def rot(axis, a):
    c, s, o = np.cos(a), np.sin(a), np.zeros_like(a)
    e = np.ones_like(a)
    R = {"x": [e, o, o, o, c, -s, o, s, c], "y": [c, o, s, o, e, o, -s, o, c], "z": [c, -s, o, s, c, o, o, o, e]}[axis]
    return np.moveaxis(np.array(R), 0, -1).reshape(*np.shape(a), 3, 3)


AX = "zyyxyx"
ARM = np.array([[0, 0, .12], [0, 0, 0], [L1, 0, 0], [L2, 0, 0], [0, 0, 0], [0, 0, 0], [LT, 0, 0]])        # vector before each joint, then the tool


def tool(q, dq=0., dl=0., tilt=0., comp=0., load=0.):
    """tool position (n, 3) mm. dq (6) angle errors rad; dl (7, 3) mm; tilt (6, 3) small turns of each joint's seat, rad; comp (6) joint compliance rad/(N m); load N, down"""
    q = np.atleast_2d(q) + dq
    n = len(q)
    if np.any(comp):
        e, J = 1e-6, []
        p0 = tool(q, 0., dl, tilt)
        J = np.stack([(tool(q + e * np.eye(6)[j], 0., dl, tilt) - p0)[:, 2] / e for j in range(6)], 1) / 1e3
        q = q - J * load * np.asarray(comp)
    p, R = np.zeros((n, 3)), np.broadcast_to(np.eye(3), (n, 3, 3))
    V = ARM * 1e3 + dl
    T = np.broadcast_to(tilt, np.broadcast_shapes(np.shape(tilt), (6, 3)))
    for j in range(6):
        p = p + (R @ V[j][..., None])[..., 0] if np.ndim(V[j]) > 1 else p + R @ V[j]
        for k, a in enumerate("xyz"):
            R = R @ rot(a, np.broadcast_to(T[..., j, k], (n,)))
        R = R @ rot(AX[j], q[:, j])
    return p + R @ V[6]


POSE = np.array([.3, -.7, 1.2, .2, .6, .1])          # elbow up, tool in front


def tolerances(x, n=20000):
    """tool error of n random arms built with each source of error alone, then with all"""
    src = {"zero angle of each joint, ±0.1°": dict(dq=np.radians(.1)), "seats of the bearings not parallel, ±0.05 mm on 50 mm": dict(tilt=1e-3), "lengths, ±0.1 mm": dict(dl=.1),
           "play in the gears, ±0.05°": dict(dq=np.radians(.05)), "encoder, 14 bit": dict(dq=np.pi / 2 ** 14)}
    p0 = tool(POSE)[0]
    q = np.repeat(POSE[None], n, 0)
    t, total = defaultdict(list), 0
    for name, s in src.items():
        u = lambda shape: RNG.uniform(-1, 1, shape)
        if "dq" in s:
            d = tool(q + s["dq"] * u((n, 6))) - p0
        elif "tilt" in s:
            d = tool(q, tilt=s["tilt"] * u((n, 6, 3))) - p0
        else:
            d = np.array([tool(POSE, dl=s["dl"] * u((7, 3)))[0] for _ in range(n // 10)]) - p0
        e = np.linalg.norm(d, axis=1)
        total = total + d[RNG.integers(0, len(d), n)]
        t["source"].append(name), t["median_mm"].append(np.median(e)), t["p95_mm"].append(np.quantile(e, .95))
    e = np.linalg.norm(total, axis=1)
    t["source"].append("all together"), t["median_mm"].append(np.median(e)), t["p95_mm"].append(np.quantile(e, .95))
    x.table("tolerances", t, units=dict(median_mm="mm", p95_mm="mm"), about=dict(p95_mm="error not exceeded by 95 % of the arms"), note="uniform errors within the stated limits, one pose, small-angle superposition")
    return t


REPS = 10


def calibration(x):
    """find 5 zero angles (the sixth joint turns about the line to the tool: no position shows it), 3 lengths and 3 joint compliances from measured tool positions; error on 200 other poses, with load"""
    true_dq, true_dl = RNG.normal(0, np.radians(.12), 6), np.zeros((7, 3))
    true_dl[[2, 3, 6], 0] = RNG.normal(0, .15, 3)
    comp = np.array([0, 1 / 3000, 1 / 2000, 0, 1 / 800, 0])                   # rad/(N m); assumed joint stiffness 3,000, 2,000, 800 N m/rad
    F = (LOAD + GRIP) * G9
    draw = lambda n: np.array([0, -.8, 1.4, 0, .4, 0]) + RNG.uniform(-1, 1, (n, 6)) * [1.2, .6, .8, 1.2, .9, 1.2]
    noise, test = .05, draw(200)

    def model(v, q, load):
        dl = np.zeros((7, 3))
        dl[[2, 3, 6], 0] = v[5:8]
        return tool(q, np.r_[v[:5], 0] * 1e-3, dl, 0., np.array([0, v[8], v[9], 0, v[10], 0]) * 1e-3, load)

    truth = lambda q, load: tool(q, true_dq, true_dl, 0., comp, load)
    err = lambda v: np.linalg.norm(model(v, test, F) - truth(test, F), axis=1)
    t = defaultdict(list)

    def add(name, n, v, want, found):
        e = err(v)
        for c, w in dict(method=name, poses=n, mean_mm=e.mean(), max_mm=e.max(), wanted=want, found=found).items():
            t[c].append(w)
    add("none", 0, np.zeros(11), 0, 0)
    for name, use, loads in (("angles and lengths, no load", 8, (0.,)), ("angles, lengths and joint springs, no load", 11, (0.,)), ("angles and lengths, with load", 8, (F,)), ("angles, lengths and joint springs, half with load", 11, (0., F))):
        for n in (10, 40):
            E = np.zeros((REPS, 3))
            for k in range(REPS):
                Q = draw(n)
                w = np.array([loads[i % len(loads)] for i in range(n)])
                y = np.zeros((n, 3))
                for f in loads:
                    y[w == f] = truth(Q[w == f], f)
                y = y + RNG.normal(0, noise, (n, 3))

                def res(v):
                    r = np.zeros((n, 3))
                    v = np.r_[v, np.zeros(11 - use)]
                    for f in loads:
                        r[w == f] = model(v, Q[w == f], f) - y[w == f]
                    return r.ravel()
                v = np.zeros(use)
                for _ in range(2):                                            # Gauss-Newton: the problem is almost linear
                    r0 = res(v)
                    A = np.stack([(res(v + 1e-3 * np.eye(use)[j]) - r0) / 1e-3 for j in range(use)], 1)
                    v = v - np.linalg.lstsq(A, r0, rcond=1e-6)[0]
                sv = np.linalg.svd(A, compute_uv=False)
                e = err(np.r_[v, np.zeros(11 - use)])
                E[k] = e.mean(), e.max(), (sv > 1e-6 * sv[0]).sum()
            for c, v in dict(method=name, poses=n, mean_mm=np.median(E[:, 0]), max_mm=np.median(E[:, 1]), wanted=use, found=int(np.median(E[:, 2]))).items():
                t[c].append(v)
    x.table("calibration", t, units=dict(mean_mm="mm", max_mm="mm"), about=dict(wanted="unknown values", found="values that the measurements can show (rank)"),
            note="simulated arm; measuring noise 0.05 mm on each axis; median of 10 repetitions; judged on 200 other poses with the load")
    return t


# ---- 5. stiffness, vibration, optimum --------------------------------------------------------------------------------
def stiff(x, D=(50., 40.), w=(1.5, 1.5), E=68.9e3):
    """tool drop from each cause, arm stretched and level, and the two frequencies of the shoulder"""
    F, r = (LOAD + GRIP) * G9, np.array([.5, .25, .08])
    k = np.array([3000., 2000., 800.])
    t = rows(cause=["shoulder drive", "elbow drive", "wrist drive", "upper arm", "forearm"],
             drop_mm=[*(1e3 * F * r ** 2 / k), tool_drop(E, tube_i(D[0], w[0]), 250, 250, F), tool_drop(E, tube_i(D[1], w[1]), 170, 80, F)])
    t["share"] = [v / sum(t["drop_mm"]) for v in t["drop_mm"]]
    x.table("stiffness_budget", t, units=dict(drop_mm="mm"), note="joint stiffness 3,000, 2,000 and 800 N m/rad is assumed; tubes of aluminium 50 x 1.5 and 40 x 1.5 mm; load 12.8 N; bearings, screws and the base are left out")
    return t


def shoulder(x, need):
    peak, rated, m, J, N = MOTORS[need["shoulder"]]
    _, I, _ = torque(MOTORS[need["elbow"]][2])[0]
    Jm = J * N ** 2
    f = np.linspace(1, 60, 1200)
    s, k = 2j * np.pi * f, 3000.
    out = rows(what=["rotor seen at the joint", "arm and load"], inertia=[Jm, I])
    fa, fr = np.sqrt(k / I) / 2 / np.pi, np.sqrt(k * (1 / I + 1 / Jm)) / 2 / np.pi
    x.table("shoulder", rows(motor=[need["shoulder"]], rotor_kgm2=[Jm], arm_kgm2=[I], stiffness=[k], antiresonance_hz=[fa], resonance_hz=[fr]))
    c = .02 * 2 * np.sqrt(k * Jm)
    H = (I * s ** 2 + c * s + k) / (s * ((Jm * s + 0) * (I * s ** 2 + c * s + k) + I * s * (c * s + k)))
    del out
    return f, np.abs(H), fa, fr, Jm, I


def pareto(x):
    """outer diameter and wall of both tubes, two materials: mass of the tubes against drop of the tool; then the same with uncertain values"""
    F = (LOAD + GRIP) * G9
    D, w = np.arange(30., 81., 2.5), np.arange(1., 4.01, .25)
    A = np.array(np.meshgrid(D, w, D, w, indexing="ij")).reshape(4, -1)
    A = A[:, (A[2] <= A[0])]
    res, t = {}, defaultdict(list)
    base = 1e3 * F * (np.array([.5, .25, .08]) ** 2 / [3000., 2000., 800.])
    for n in ("aluminium 6061-T6", "carbon tube, roll wrapped"):
        E, rho = MATERIALS[n][0] * 1e3, MATERIALS[n][1]
        area = lambda d, w: np.pi * w * (d - w)
        mass = (area(A[0], A[1]) * 250 + area(A[2], A[3]) * 170) * rho / 1e3
        bend = tool_drop(E, tube_i(A[0], A[1]), 250, 250, F) + tool_drop(E, tube_i(A[2], A[3]), 170, 80, F)
        o = np.argsort(mass)
        front = o[np.r_[True, bend[o][1:] < np.minimum.accumulate(bend[o])[:-1]]]
        res[n] = mass, bend, front
        for i in front:
            for c, v in dict(material=n, mass_g=mass[i], bend_mm=bend[i], d1=A[0, i], w1=A[1, i], d2=A[2, i], w2=A[3, i]).items():
                t[c].append(v)
    x.table("pareto", t, units=dict(mass_g="g", bend_mm="mm"))
    # limit on the whole drop: chosen with exact values, then judged with random errors of E, wall and joint stiffness
    mass, bend, front = res["aluminium 6061-T6"]
    n = 4000
    limit, k = 1.90, RNG.normal(1, .10, (n, 3))
    g = (base / k).sum(1)
    e = RNG.normal(1, .03, n)
    fails = np.array([(g + bend[i] / e > limit).mean() for i in front])
    exact = front[np.flatnonzero(base.sum() + bend[front] <= limit)[0]]
    sure = [i for i, q in zip(front, fails) if q <= .05]
    u = rows(design=["lightest with exact values", "lightest that fails in at most 5 %"], mass_g=[mass[exact], mass[sure[0]] if sure else np.nan], bend_mm=[bend[exact], bend[sure[0]] if sure else np.nan],
             fails=[(g + bend[exact] / e > limit).mean(), (g + bend[sure[0]] / e > limit).mean() if sure else np.nan])
    x.table("robust", u, note=f"limit {limit} mm for the whole drop of the tool; drives alone {base.sum():.2f} mm; joint stiffness ±10 %, E and wall ±3 % (standard deviations, assumed)")
    return res, u, base.sum(), limit


def drop_map(x):
    """drop of the tool per 10 N at each place of a two-link arm (joint springs only) with the elbow up"""
    X, Z = np.meshgrid(np.linspace(.05, .52, 95), np.linspace(-.25, .5, 151))
    a, b = L1, L2 + LT
    c = (X ** 2 + Z ** 2 - a * a - b * b) / 2 / a / b
    ok = np.abs(c) <= 1
    q2 = np.arccos(np.where(ok, c, 0))
    ex = X - (a * np.cos(np.arctan2(Z, X) + np.arctan2(b * np.sin(q2), a + b * np.cos(q2))))        # tool minus elbow, level
    d = 1e3 * 10 * (X ** 2 / 3000 + ex ** 2 / 2000)
    return X, Z, np.where(ok, d, np.nan)


# ---- 6. the correction for the main report ---------------------------------------------------------------------------
def rebot(case):
    """tool movement of the stretched reBot under 2 kg from its upper arm, by finite elements: straight strips, the maker's plates with their middles tied, the plates alone"""
    F, L, rest, r0 = 2 * G9, 236., 508., 33.
    held, moved = (lambda X: np.hypot(X[0], X[1]) < r0), (lambda X: np.hypot(X[0] - L, X[1]) < r0)
    Q, mid = np.kron(np.eye(4), np.diag([1., -1, -1])), -29.75
    spots = lambda X: np.min([np.hypot(X[0] - u, X[1] - w) for u, w in ((93, 19), (143, 19), (118, -7))], 0) < 4.5
    P, T, _ = mesh_step(None, 5., (-33.5, -14., 0., 303., 40., 3.)) if case == "strips" else mesh_step(CAD / "rebot/hardware/reBot_B601_RS/Metal_Parts/2-LINK-2_3.step", 4.)
    K, _ = stiffness(P, T, held, *[(moved, (L, 0, mid)), (spots, (118, 0, mid))][:2 if case == "tied" else 1])
    q = Q[:len(K), :len(K)]
    C = np.linalg.inv(K + q @ K @ q)[:6, :6]
    return float(np.array([0, 1, 0, 0, 0, rest]) @ C @ np.array([0, F, 0, 0, 0, F * rest]))      # force across the arm in the plane of motion and its moment about the joint axis


def rebot_table(x, fem):
    sec = json.loads((HOME / "docs/design-validation/link_section.json").read_text())
    beam = {n: tool_drop(E_FEM, sec[n]["I_weak_mm4"][1], l, r, 2 * G9) for n, l, r in (("upper arm", 236., 508.), ("forearm", 228., 280.))}
    t = rows(upper_arm=["study: straight beam between the joint centres", "finite elements: straight strips", "finite elements: maker's plates, middles tied rigidly", "finite elements: maker's plates, no spacer"], upper_mm=[beam["upper arm"], *fem])
    t["with_forearm_mm"] = [v + beam["forearm"] for v in t["upper_mm"]]
    x.table("rebot_deflection", t, units=dict(upper_mm="mm", with_forearm_mm="mm"), about=dict(with_forearm_mm="upper arm plus the unchanged beam value of the forearm"), note="2 kg at the tool, arm stretched and level, tool 508 mm beyond the elbow; ideal grip at the joints")
    return t


# ---- figures ---------------------------------------------------------------------------------------------------------
def save(f, n):
    f.savefig(OUT / n, bbox_inches="tight")
    plt.close(f)


def figures(mat, bud, tol, cal, sh, par, reb):
    OUT.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "path", "font.family": "sans-serif"})
    f, ax = plt.subplots(figsize=(6.4, 2.7))
    D = np.linspace(25, 80, 200)
    for w, c in ((1., BLUE), (2., ORANGE), (3., GREEN)):
        y = tool_drop(68.9e3, tube_i(D, w), 250, 250, 12.75)
        ax.plot(D, y, color=c, lw=2)
        ax.annotate(f"wall {w:g} mm", (D[14 if w == 1 else 6], y[14 if w == 1 else 6]), (6, 0), textcoords="offset points", color="#333", fontsize=8)
    ax.set(xlabel="outer diameter of the tube (mm)", ylabel="drop of the tool (mm)", ylim=(0, .8))
    ax.grid(axis="y", color="#e5e5e5")
    save(f, "diameter.svg")

    def bars(name, labels, v, xlabel, fmt="{:.2f}", colour=BLUE, h=None, xmax=None):
        f, ax = plt.subplots(figsize=(5.6, h or .33 * len(v) + .6))
        y = np.arange(len(v))[::-1]
        ax.barh(y, v, .6, color=colour)
        for a, b in zip(y, v):
            ax.text(b + .012 * max(v), a, fmt.format(b), va="center", color="#333")
        ax.set_yticks(y, labels)
        ax.set_xlabel(xlabel)
        ax.set_xlim(0, xmax or 1.12 * max(v))
        save(f, name)
    bars("budget.svg", bud["cause"], bud["drop_mm"], "drop of the tool under 1.3 kg (mm)", colour=[ORANGE] * 3 + [BLUE] * 2)
    bars("tolerances.svg", tol["source"], tol["p95_mm"], "tool error not exceeded by 95 % of the arms (mm)", colour=[BLUE] * 5 + [GREY])
    f, ax = plt.subplots(figsize=(6.2, 2.6))
    F, H, fa, fr, *_ = sh
    ax.semilogy(F, H, color=BLUE, lw=2)
    ax.annotate(f"antiresonance {fa:.0f} Hz:\nthe motor stands almost still,\nthe arm swings", (fa, H.min() * 1.3), (fa + 3.0, H.min() * 1.1), fontsize=8, color="#333", va="bottom")
    k = np.argmin(abs(F - fr))
    ax.annotate(f"resonance {fr:.0f} Hz", (fr, H[k]), (5, 0), textcoords="offset points", fontsize=8, color="#333")
    ax.set(xlabel="frequency (Hz)", ylabel="motor speed per torque\n(rad/s per N m)")
    save(f, "resonance.svg")
    f, ax = plt.subplots(figsize=(6.2, 2.9))
    for (n, (m, b, fr_)), c in zip(par[0].items(), (BLUE, "#222222")):
        ax.plot(m[fr_], b[fr_], "-", color=c, lw=2, label=n)
    ax.set(xlabel="mass of both tubes (g)", ylabel="drop of the tool\nfrom the tubes (mm)", xlim=(50, 600), ylim=(0, 1))
    for m, b, l, dx in zip(par[1]["mass_g"], par[1]["bend_mm"], ("lightest with exact values", "lightest with 5 % failures"), (8, 8)):
        ax.plot(m, b, "o", color=ORANGE, ms=8, mec="white", mew=1.5)
        ax.annotate(l, (m, b), (dx, 6), textcoords="offset points", fontsize=8, color="#333")
    ax.legend(frameon=False)
    save(f, "pareto.svg")
    X, Z, d = drop_map(None)
    f, ax = plt.subplots(figsize=(4.4, 3.5))
    c = ax.contourf(X, Z, d, levels=np.arange(0, 1.21, .15), cmap="Blues")
    f.colorbar(c, label="drop of the tool per 10 N (mm)")
    ax.plot([0, L1 * np.cos(.9), .42], [0, L1 * np.sin(.9), .08], "-o", color=ORANGE, lw=3, ms=6)
    ax.set(aspect="equal", xlabel="distance from the shoulder (m)", ylabel="height above the shoulder (m)")
    save(f, "map.svg")
    del mat, cal, reb


def main():
    with exprec.run("study-cookbook", question="What does each design step of a small robot arm give in numbers, for an arm that carries 1 kg at 0.5 m; and how much does the real plate shape change the deflection stated for the reBot?",
                    inputs=[HOME / "docs/design-validation/link_section.json"], settings=dict(load_kg=LOAD, gripper_kg=GRIP, lengths_m=[L1, L2, LT], seed=7)) as x:
        pool = mp.get_context("spawn").Pool(3)                                    # the finite elements run beside the rest
        job = pool.map_async(rebot, ("strips", "tied", "alone"))
        b, _ = bar_check()
        x.table("solver_check", dict(case=["stretch", "bending, wide side", "bending, thin side", "twist"], fem_over_theory=b))
        F = (LOAD + GRIP) * G9
        mc, need, first = motors(x)
        mat, ix = materials(x, F)
        pre, scr, brg = joints(x, MOTORS[need["shoulder"]][0])
        tol = tolerances(x)
        cal = calibration(x)
        bud = stiff(x)
        sh = shoulder(x, need)
        par = pareto(x)
        reb = rebot_table(x, job.get())
        figures(mat, bud, tol, cal, sh, par, reb)
        x.finding(f"With 2 kg at the stretched tool, reBot's real upper-arm plates let the tool move {reb['upper_mm'][2]:.1f} to {reb['upper_mm'][3]:.1f} mm; the straight beam of the study gave {reb['upper_mm'][0]:.2f} mm.")
        x.finding(f"In the example arm, the drives cause {100 * sum(bud['share'][:3]):.0f} % of the tool's drop and the tubes {100 * sum(bud['share'][3:]):.0f} % (joint stiffness assumed).")
        print("need", need, "load only", first, "shoulder", sh[2:], "drives alone", par[2], "preload", pre)
        for n, t in dict(motors=mc, material=mat, index=ix, screws=scr, bearings=brg, tolerances=tol, calibration=cal, budget=bud, robust=par[1], rebot=reb).items():
            print("##", n, "|".join(t))
            for r in zip(*t.values()):
                print(" | ".join(f"{v:.4g}" if isinstance(v, (float, np.floating)) else str(v)[:58] for v in r))


if __name__ == "__main__":
    main()
