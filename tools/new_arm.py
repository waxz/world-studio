"""Three arms from the good ones of tools/design_direct.py, measured beside the reBot RS and DM with the rules of the talk, and checked in MuJoCo.
  the picks   chosen after the search had been seen: its equal weights alone gave an arm that stops later than the reBot with an empty hand (a goal has only the stop with 2 kg).
              same price: no stop longer than the reBot's (empty, 2 kg), not dearer; equal weights.  strong: no stop longer, at most 50 % dearer; load and stop weigh.
              cheap: the search's own pick with the price first
  loads       at the work distance, moving (dt.evaluate); own weight for hours; press force; level reach; the smallest force felt; weight; price
  stop        1 m/s, hold, the worst of six directions, 3,000 poses (the zone's): typical and 90 % for 0, 1, 2 kg; the highest speed that stops within 50 mm
  MuJoCo      the stop of 150 random samples (controller and torque limit only) against the short calculation
  errors      300 random errors in the motor values (tools/motor_uncertainty.py's ranges), the new arm against the reBot RS
  choices     the four picks by weights, and how many of the good arms beat the reBot in all three goals
PYTHONPATH=robotnode/src:linkmsg/src python tools/new_arm.py  ->  docs/design-validation/new_arm.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402
import motor_check as mc  # noqa: E402
import motor_uncertainty as mu  # noqa: E402
import stop_map as sp  # noqa: E402
import stop_speed as ss  # noqa: E402

for k_, v_ in do.catalogue().items():
    do.CAT[k_].update(v_)
DD = json.load(open(do.OUT / "design_direct.json"))
_b, _G = DD["rebot"], DD["good"]
_ok = [g for g in _G if g["stop0_mm"] <= _b["stop0_mm"] and g["stop2_mm"] <= _b["stop2_mm"]]
_w = lambda g, p: -g["load_kg"] / _b["load_kg"] + g["stop2_mm"] / _b["stop2_mm"] + p * g["price"] / _b["price"]  # noqa: E731
PICK = {"same price": min((g for g in _ok if g["price"] <= _b["price"]), key=lambda g: _w(g, 1)), "strong": min((g for g in _ok if g["price"] <= 1.5 * _b["price"]), key=lambda g: _w(g, 0)), "cheap": DD["chosen"]["price first"]}
PICK = {k: v["design"] for k, v in PICK.items()}
_arm, _motors = sp.arm, mc.motors


def arm(n):
    if n in PICK:
        import contact_design as cd
        v = do.drives(PICK[n])
        return cd.model(PICK[n]), np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    return _arm(n)


sp.arm = arm
mc.motors = lambda n: (PICK[n], [do.motor(PICK[n], j) for j in range(1, 7)]) if n in PICK else _motors(n)


def check(a):
    import metric_agreement as ma
    import payload_cases as pc
    import stop_minimal as sm

    from robotnode.drive_arch import tip_qdd
    q, m, n = np.array(a[0]), a[1], a[2]
    kin, c, A = pc.setup(PICK[a[4]])
    ma.KP, ma.KD, ma.CMD, ma.MEAS, ma.PLAY, ma.TAU = sm.KP, sm.KD, 0, 0, 0, ma.DT
    ma.clean(A)
    D, far = ma.begin(A, q, np.zeros(6), tip_qdd(kin.jacobian(q), sp.dirs(kin.tip_pose(q)[0])[n]), load=m, peak=c["peak"]), 0.0
    A.m.dof_damping[:] = 0
    p0, d = A.tip().copy(), A.d
    for _ in range(int(.6 / ma.DT)):
        A.mj.mj_forward(A.m, d)
        d.qfrc_applied[:] = 0
        d.qfrc_applied[A.dof] = D(q, np.zeros(6), d.qfrc_bias[A.dof].copy(), d.qpos[A.adr].copy(), d.qvel[A.dof].copy())
        A.mj.mj_step(A.m, d)
        far = max(far, float(np.linalg.norm(A.tip() - p0)))
    return 1e3 * far


def trial(s):
    rng = np.random.default_rng(s)
    f = {k: {a: float(np.exp(rng.uniform(np.log(lo), np.log(20 if a == "jref" and k == "robstride_rs00" else hi)))) for a, (lo, hi) in mu.R.items()} for k in mu.BASE}
    return [mu.measure(n, f) for n in ("current arm", "same price", "strong")]


if __name__ == "__main__":
    out = {}
    with ProcessPoolExecutor(28) as ex:
        for n, d in (("reBot RS", dd.REBOT), *PICK.items()):
            r = ex.submit(dt.evaluate, d, 1200, 4000).result()
            P = [p for c in ex.map(ss.chunk, [("current arm" if n == "reBot RS" else n, k, 56) for k in range(56)]) for p in c]
            Z = [p for p in P if .3 <= p[1] <= .65]
            i1 = list(ss.VS).index(1.0)
            o = {k: r[k] for k in ("load_kg", "force_n", "reach_level_m", "push_easy_n", "push_hard_n", "arm_kg", "bend", "own_weight_rated_pct", "price", "stop_mm")}
            o["stop"] = {f"{m:g}": [float(np.percentile([p[3][m][0][i1] for p in Z], k)) for k in (50, 90)] for m in sp.LOADS}
            o["vmax"] = {f"{m:g}": [float(np.percentile([ss.vmax(p[3][m][0]) for p in Z], k)) for k in (50, 10)] for m in sp.LOADS}
            out[n] = o
            print(n, json.dumps(o, default=lambda x: round(x, 2)), flush=True)
            o["design"] = d
            if n != "reBot RS":
                rng, S = np.random.default_rng(3), []
                for i in rng.permutation(len(P)):
                    m = sp.LOADS[len(S) % 3]
                    if P[i][1] >= .25 and len(S) < 100:
                        S.append((P[i][0], m, P[i][3][m][2][i1], float(P[i][3][m][0][i1]), n))
                e = 100 * (np.array(list(ex.map(check, S))) / np.array([x[3] for x in S]) - 1)
                o["mujoco_pct"] = np.percentile(e, [0, 10, 50, 90, 100]).tolist()
                print("MuJoCo minus calculation, %", np.round(o["mujoco_pct"], 1), flush=True)
        T = np.array(list(ex.map(trial, range(300))))
    out["errors"] = {}
    for c, name in ((1, "same price"), (2, "strong")):
        x = T[:, c] / T[:, 0] - 1
        out["errors"][name] = {n: dict(better_pct=float(100 * np.mean(x[:, i] * s > 0)), change_pct=np.percentile(100 * x[:, i], [5, 50, 95]).tolist()) for i, (n, s) in enumerate((("load", 1), ("stop", -1), ("feel", -1)))}
        print("errors", name, out["errors"][name])
    (do.OUT / "new_arm.json").write_text(json.dumps(out, indent=1), newline="\n")
