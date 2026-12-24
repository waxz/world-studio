"""The active stop over the workspace and the load: d(q, m, e), the tool's way after the stop signal at the pose q, with the load m on the tool, moving at 1 m/s along e.
  the motion   the tool along e, not turning: dq = J+ e v (drive_arch.tip_qdd's rule); six directions: outward, inward, both sides, up, down; the worst counts.
               All loads and directions of one pose count together. A pose where a joint would have to turn faster than 10 rad/s for one of them is left out for that direction (near a singular pose).
  best case    all joints slow down together, the tool on its line: d = v^2 / (2 a), a the largest with |tau_g - a M J+ e| <= tau_peak at every joint
  hold         the present position held by the normal position mode, the same gains for all arms (tools/stop_minimal.py's short calculation, M and tau_g of the pose, the
               load in both and known to the controller)
Poses even over reach and height (design_tests.even_poses). Typical: median; 90 %: the way that 90 % of the poses keep below.
PYTHONPATH=robotnode/src:linkmsg/src python tools/stop_map.py  ->  docs/design-validation/stop_map.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import stop_minimal as sm  # noqa: E402

LOADS, V, G0, QD_MAX = (0.0, 1.0, 2.0), 1.0, 9.81, 10.0
N = 3000


def arm(n):
    C = json.load(open(do.OUT / "design_six_checked.json"))["chosen"]
    if n == "reBot DM":
        import yaml
        from qdd_compare import J10, J43P, rows

        from robotnode.control.kinematics import Kinematics
        c = yaml.safe_load((do.ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml").read_text(encoding="utf-8"))["robot"]
        r = rows([J43P] * 3 + [J10] * 3)
        return Kinematics((do.ROOT / "examples/rebot_b601_dm" / c["urdf"]).resolve(), c["joints"], c["tip"]), r["jref"], r["peak"]
    d = {"current arm": do.BUILT, "design B": C["equal"]["design"], "design C": C["stop first"]["design"]}[n]
    v = do.drives(d)
    return cd.model(d), np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])


def dirs(t):
    o = np.array([t[0], t[1], 0]) / max(np.hypot(t[0], t[1]), 1e-9)
    s, z = np.array([-o[1], o[0], 0]), np.array([0, 0, 1.0])
    return dict(outward=o, inward=-o, left=s, right=-s, up=z, down=-z)


def pose(kin, jr, pk, q):
    """{load: {direction: (best case mm or None, hold mm)}}"""
    from robotnode.drive_arch import tip_qdd

    J6 = kin.jacobian(q)
    J, t = J6[:3], kin.tip_pose(q)[0]
    M0, g0 = kin.mass_matrix(q) + np.diag(jr), kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
    out = {}
    for m in LOADS:
        M, g = M0 + m * J.T @ J, g0 + m * G0 * J[2]
        R = {}
        for n, e in dirs(t).items():
            dq = tip_qdd(J6, V * e)
            if np.abs(dq).max() > QD_MAX or np.linalg.norm(J @ dq - V * e) > 1e-3:
                continue
            c = M @ dq / V                                                   # the torque per m/s^2 of slowing
            a = np.inf
            for gi, ci, pi in zip(g, c, pk):
                a = 0.0 if abs(gi) > pi else min(a, (pi + gi) / ci if ci > 1e-12 else (pi - gi) / -ci if ci < -1e-12 else np.inf)
                if a == 0:
                    break
            R[n] = (1e3 * V * V / (2 * a) if a > 0 else None, 1e3 * sm.six(M, g, J, sm.KP, sm.KD, pk, dq))
        out[m] = R
    return dict(q=q.tolist(), r=float(np.hypot(t[0], t[1])), z=float(t[2]), d=out)


def chunk(a):
    n, k, K = a
    from robotnode.design_tests import even_poses

    kin, jr, pk = arm(n)
    return [pose(kin, jr, pk, q) for q in even_poses(kin, N, 1)[k::K]]


def check(a):
    """The hold in MuJoCo (controller and torque limit only), the arm's mass matrix changing as it moves."""
    import metric_agreement as ma
    import payload_cases as pc

    from robotnode.drive_arch import tip_qdd
    q, m, n = np.array(a[0]), a[1], a[2]
    kin, c, A = pc.setup(do.BUILT)
    ma.KP, ma.KD = sm.KP, sm.KD
    ma.CMD = ma.MEAS = ma.PLAY = 0
    ma.TAU = ma.DT
    ma.clean(A)
    v0 = tip_qdd(kin.jacobian(q), V * dirs(kin.tip_pose(q)[0])[n])
    D, far = ma.begin(A, q, np.zeros(6), v0, load=m, peak=c["peak"]), 0.0
    A.m.dof_damping[:] = 0
    p0, d = A.tip().copy(), A.d
    for _ in range(int(.6 / ma.DT)):
        A.mj.mj_forward(A.m, d)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[A.dof] = D(q, np.zeros(6), d.qfrc_bias[A.dof].copy(), d.qpos[A.adr].copy(), d.qvel[A.dof].copy())
        A.mj.mj_step(A.m, d)
        far = max(far, float(np.linalg.norm(A.tip() - p0)))
    return 1e3 * far


if __name__ == "__main__":
    K, out = 28, {}
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        for n in ("current arm", "design B", "design C", "reBot DM"):
            P = [p for c in ex.map(chunk, [(n, k, K) for k in range(K)]) for p in c]
            o = dict(poses=len(P), cells=[], loads={})
            W = {}
            for m in LOADS:
                w = [(p["r"], p["z"], max((x[0] if x[0] is not None else np.inf) for x in p["d"][m].values()), *max(((x[1], n2) for n2, x in p["d"][m].items()))) for p in P if p["d"][m]]
                W[m] = w
                full = np.array([len(p["d"][m]) == 6 for p in P if p["d"][m]])         # the check: only the poses where all six directions are possible
                r, best, hold = (np.array([x[i] for x in w], float) for i in (0, 2, 3))
                Z = (r >= .3) & (r <= .65)
                q_ = lambda x, p: float(np.percentile(np.where(np.isfinite(x), x, 1e6), p))  # noqa: E731
                bins = [dict(r=float(lo + .025), n=int(b.sum()), hold=[q_(hold[b], 50), q_(hold[b], 90)], best=[q_(best[b], 50), q_(best[b], 90)]) for lo in np.arange(.2, r.max(), .05) if (b := (r >= lo) & (r < lo + .05)).sum() >= 30]
                F = Z & full
                o["loads"][f"{m:g}"] = dict(n=len(w), zone=int(Z.sum()), zone_all=int(sum(.3 <= p["r"] <= .65 for p in P)), strict=dict(n=int(F.sum()), hold=[q_(hold[F], 50), q_(hold[F], 90)], best=[q_(best[F], 50), q_(best[F], 90)]), hold=[q_(hold[Z], 50), q_(hold[Z], 90)], best=[q_(best[Z], 50), q_(best[Z], 90)], cannot_stop_pct=float(100 * np.mean(~np.isfinite(best[Z]))), bins=bins,
                                           worst_direction={k: float(100 * np.mean([x[4] == k for x, z in zip(w, Z) if z])) for k in ("outward", "inward", "left", "right", "up", "down")})
                print(n, m, "kg: hold typical/90 %", np.round(o["loads"][f"{m:g}"]["hold"], 1), "best", np.round(o["loads"][f"{m:g}"]["best"], 1), "strict", {k: np.round(v, 1).tolist() for k, v in o["loads"][f"{m:g}"]["strict"].items()}, "cannot", round(o["loads"][f"{m:g}"]["cannot_stop_pct"], 1), "% by reach", [(round(b["r"], 2), round(b["hold"][0])) for b in bins], {k: round(v) for k, v in o["loads"][f"{m:g}"]["worst_direction"].items()}, flush=True)
            H = .03
            for m in LOADS:
                c = {}
                for x in W[m]:
                    c.setdefault((int(x[0] / H), int(x[1] / H)), []).append(x[3])
                o["cells"].append([[*k, round(float(np.median(v)), 1), len(v)] for k, v in c.items()])
            out[n] = o
            if n == "current arm":
                rng = np.random.default_rng(3)
                S = []
                for i in rng.permutation(len(P))[:420]:
                    p, m = P[i], LOADS[len(S) % 3]
                    if p["d"][m] and .25 <= p["r"]:
                        e = max(p["d"][m], key=lambda k: p["d"][m][k][1])
                        S.append((p["q"], m, e, p["d"][m][e][1]))
                S = S[:150]
                R = list(ex.map(check, S))
                e = np.array([100 * (y / s[3] - 1) for s, y in zip(S, R)])
                out["mujoco"] = dict(n=len(S), difference_pct=np.percentile(e, [10, 50, 90]).tolist(), rows=[[s[1], s[2], s[3], y] for s, y in zip(S, R)])
                print("MuJoCo against the short calculation", len(S), "samples, %:", np.percentile(e, [0, 10, 50, 90, 100]).round(1), {m: np.percentile([x for x, s_ in zip(e, S) if s_[1] == m], [10, 50, 90]).round(1).tolist() for m in LOADS}, flush=True)
    (do.OUT / "stop_map.json").write_text(json.dumps(out), newline="\n")
