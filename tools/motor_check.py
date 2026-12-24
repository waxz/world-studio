"""The motor list against the makers' own documents, and what the differences change.
OFFICIAL (read 2026-12-22): gear, rated / peak torque at the output (N m), mass (kg), inertia at the joint (kg m^2; None: the maker gives none), friction at the output (back-drive
torque, N m; None: not given), no-load speed (rpm at the voltage used), rated speed not used.
  CubeMars    the product pages (robotnode/actuator_library.yaml has the links)
  RobStride   RS series specification 2026-12-08 and user manuals 2026-07-13, github.com/RobStride/Product_Information. The inertia is stated at the output.
  DAMIAO      manuals at damiao.enactic.ai (DAMIAO's text), the 2025 selection catalogue; the rotor inertia only in Seeed's table (wiki.seeedstudio.com/damiao_series): x gear^2
  MyActuator  X6-7 (RMD-X6 1:6 V2) and X8-25 (RMD-X8 Pro 1:9 V2) sheets, myactuator.com/downloads-xseries; both discontinued. The X6 sheets show that "Inertia" is the rotor's x gear
              (800 g cm^2 x 6 = 4.8 kg cm^2): the rotor's x gear^2 is used
BENCH: RobStride motors measured by others (MotomindKR/bello-stack pull request 157, 7 units each): not the maker's, and far above it.
PYTHONPATH=robotnode/src:linkmsg/src python tools/motor_check.py  ->  docs/design-validation/motor_check.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_speed as ss  # noqa: E402

OFFICIAL = {  # gear, rated, peak, mass, inertia at the joint, friction, no-load rpm
    "cubemars_ak45_10_v3_kv75": (10, 2.5, 7, .262, 157.33e-7 * 100, .1, 150), "cubemars_ak60_6_v3_kv80": (6, 3, 9, .380, 243.5e-7 * 36, .2, 320),
    "cubemars_ake60_8_kv80": (8, 5, 12.5, .260, 647.39e-7 * 64, None, 240), "cubemars_ak80_9_v3_kv100": (9, 9, 22, .490, 1118.32e-7 * 81, .51, 570),
    "cubemars_ak70_10_kv100": (10, 8.3, 24.8, .621, 753.48e-7 * 100, .48, 480), "cubemars_ak80_8_kv60": (8, 10, 25, .575, 1232.62e-7 * 64, .75, 360),
    "cubemars_ak70_9_v3_kv60": (9, 8.5, 29.2, .540, 866.31e-7 * 81, .8, 320), "cubemars_ake80_8_kv30": (8, 12, 30, .570, 1471.75e-7 * 64, None, 195),
    "cubemars_ak10_9_v3_kv60": (9, 18, 53, .940, 1002e-7 * 81, None, 320),
    "robstride_rs00": (10, 5, 14, .310, .001, None, 315), "robstride_rs06": (9, 11, 36, .615, .012, None, 480),
    "damiao_dm_j4310_2ec": (10, 3, 7, .300, 1.8e-5 * 100, None, 200), "damiao_dm_j4340_2ec": (40, 9, 27, .362, 2e-5 * 1600, None, 52),
    "damiao_dm_j4340p_2ec_24v": (40, 9, 27, .375, 2e-5 * 1600, None, 52), "damiao_dm_j8009p_2ec": (9, 20, 40, .930, None, None, 160),
    "myactuator_rmd_x6_6": (6, 3.5, 7, .350, 8e-5 * 36, .08, 670), "myactuator_rmd_x8_9": (9, 10, 25, .710, 3.4e-4 * 81, .61, 254)}
BENCH = {"robstride_rs00": .0203, "robstride_rs06": .0198}
KEYS = ("N", "rated", "peak", "m", "jref", "fr")
OURS = {k: dict(v) for k, v in do.CAT.items()}                          # the list before the correction of 2026-12-22 (the library now has the makers' values):
for k, v in {"robstride_rs00": dict(jref=.0015733), "robstride_rs06": dict(jref=.0099841), "damiao_dm_j4310_2ec": dict(jref=.0015733), "damiao_dm_j4340_2ec": dict(jref=.0251728),
             "damiao_dm_j4340p_2ec_24v": dict(jref=.03896), "myactuator_rmd_x6_6": dict(m=.335, fr=.175, jref=.00288), "myactuator_rmd_x8_9": dict(rated=9.0, peak=22.5, m=.568, jref=.02106, fr=.45)}.items():
    OURS[k].update(v)


def use(case):
    for k, o in OFFICIAL.items():
        do.CAT[k].update(OURS[k])
        if case != "ours":
            do.CAT[k].update({a: float(b) for a, b in zip(KEYS, o) if b is not None})
        if case == "bench" and k in BENCH:
            do.CAT[k]["jref"] = BENCH[k]


def motors(n):
    C = json.load(open(do.OUT / "design_six_checked.json"))["chosen"]
    d = {"current arm": do.BUILT, "design B": C["equal"]["design"], "design C": C["stop first"]["design"]}.get(n)
    return d, [do.motor(d, j) for j in range(1, 7)] if d else ["damiao_dm_j4340p_2ec_24v"] * 3 + ["damiao_dm_j4310_2ec"] * 3


def stop(a):
    """The stop at 1 m/s (hold, worst direction) on the poses of the work zone; limit: only directions in which every joint stays below 90 % of its no-load speed."""
    case, n, limit, k, K = a
    use(case)
    from robotnode.design_tests import even_poses
    from robotnode.drive_arch import tip_qdd
    kin, jr, pk = sp.arm(n)
    w = np.array([.9 * OFFICIAL[m][6] * np.pi / 30 for m in motors(n)[1]]) if limit else np.full(6, np.inf)
    out = []
    for q in even_poses(kin, 3000, 1)[k::K]:
        J6, t = kin.jacobian(q), kin.tip_pose(q)[0]
        if not .3 <= np.hypot(t[0], t[1]) <= .65:
            continue
        J = J6[:3]
        V0 = [dq for e in sp.dirs(t).values() if np.abs(dq := tip_qdd(J6, e)).max() <= sp.QD_MAX and (np.abs(dq) <= w).all() and np.linalg.norm(J @ dq - e) < 1e-3]
        if not V0:
            out.append([None] * 3)
            continue
        M, g = kin.mass_matrix(q) + np.diag(jr), kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
        out.append([float(ss.six(M + m * J.T @ J, g + m * sp.G0 * J[2], J, pk, np.array(V0))[0].max()) for m in sp.LOADS])
    return out


def rest(a):
    case, n = a
    use(case)
    r = dt.evaluate(motors(n)[0], 600, 3000)
    return {k: r[k] for k in ("load_kg", "stop_mm", "arm_kg", "push_hard_n", "own_weight_rated_pct")}


if __name__ == "__main__":
    rows, res = [], {}
    for k, o in OFFICIAL.items():
        c = OURS[k]
        rows.append(dict(id=k, name=c["name"], **{a: [c[a], b] for a, b in zip(KEYS, o)}))
        print(f"{c['name']:32s}", "  ".join(f"{a} {c[a]:.4g}" + (" ok" if b is not None and abs(c[a] / b - 1) < .011 else f" (maker {b:.4g})" if b is not None else " (not given)") for a, b in zip(KEYS, o)))
    with ProcessPoolExecutor(28) as ex:
        A = ("current arm", "design B", "design C")
        for x, r in zip([(c, n) for c in ("ours", "official", "bench") for n in A], ex.map(rest, [(c, n) for c in ("ours", "official", "bench") for n in A])):
            res["/".join(x)] = r
            print(x, {k: round(v, 2) for k, v in r.items()})
        for case, limit in (("ours", False), ("official", False), ("official", True), ("bench", True)):
            for n in (*A, "reBot DM"):
                P = [p for c in ex.map(stop, [(case, n, limit, k, 28) for k in range(28)]) for p in c]
                G = np.array([p for p in P if p[0] is not None])
                o = dict(possible_pct=100 * len(G) / len(P), typical=np.median(G, 0).tolist(), p90=np.percentile(G, 90, axis=0).tolist())
                res[f"stop/{case}{'/speed limit' if limit else ''}/{n}"] = o
                print("stop", case, "speed limit" if limit else "", n, "possible", round(o["possible_pct"]), "% typical", np.round(o["typical"]), "90 %", np.round(o["p90"]), flush=True)
    (do.OUT / "motor_check.json").write_text(json.dumps(dict(motors=rows, results=res), indent=1), newline="\n")
