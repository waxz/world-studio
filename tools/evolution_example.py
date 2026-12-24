"""One change at a time on the current arm, followed through: the changed link's or motor's mass, the inertia and weight torque at the shoulder (arm stretched
out), the metrics, and what NSGA-II's rules say about it against the current arm (limits first, then the three goals of tools/design_task.py).
PYTHONPATH=robotnode/src:linkmsg/src python tools/evolution_example.py  ->  docs/design-validation/evolution_example.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402

from robotnode.design_tests import level_pose  # noqa: E402

B, Z = do.BUILT, np.zeros(6)
CASES = {"current": {}, "upper arm 199 mm": dict(lu=.8444), "upper arm 212 mm": dict(lu=.9), "upper arm 283 mm": dict(lu=1.2), "forearm 182 mm": dict(lf=.8), "forearm 274 mm": dict(lf=1.2),
         "elbow motor at the shoulder": dict(elbow_at="shoulder")}
CASES |= {f"elbow {k}": dict(elbow=k) for k in ("robstride_rs00", "damiao_dm_j4340p_2ec_24v", "cubemars_ak70_9_v3_kv60", "cubemars_ake80_8_kv30", "damiao_dm_j8009p_2ec", "cubemars_ak10_9_v3_kv60")}
CASES |= {f"wrist {k}": dict(wrist=k) for k in ("cubemars_ake60_8_kv80", "damiao_dm_j4310_2ec", "damiao_dm_j4340p_2ec_24v", "robstride_rs06")}
# rule 4 with numbers: parents 212 mm and 236 mm, lambda 0.7: 219 mm; a random change of -4 mm: 215 mm; the wrist motors from the second parent
CASES |= {"child": dict(lu=(.7 * 236 * .9 + .3 * 236 - 4) / 236, wrist="cubemars_ake60_8_kv80")}
CASES |= {f"shoulder {k}": dict(shoulder=k) for k in ("damiao_dm_j8009p_2ec", "cubemars_ak10_9_v3_kv60", "damiao_dm_j4340p_2ec_24v")}


def run(ch):
    d = {**B, **ch}
    r = dt.evaluate(d, 1200, 3000)
    kin, v = cd.model(d), do.drives(d)
    q = level_pose(kin)
    L = do.lumps(d)
    r["upper_kg"], r["fore_kg"] = float(L["link2"][0][0]), float(L["link3"][0][0])
    r["upper_I"], r["fore_I"] = float(L["link2"][0][2][2, 2]), float(L["link3"][0][2][2, 2])          # about the link's own centre, bending axis
    (m, c, I), (m2, c2, I2) = L["link2"][0], L["link3"][0]
    r["upper_I_joint"], r["fore_I_joint"] = float(I[2, 2] + m * (c[0] ** 2 + c[1] ** 2)), float(I2[2, 2] + m2 * (c2[0] ** 2 + c2[1] ** 2))   # about the joint that turns it
    r["M22"], r["tg2"] = float(kin.mass_matrix(q)[1, 1] + v[1]["jref"]), float(abs(kin.inverse_dynamics(q, Z, Z)[1]))
    r["r"] = float(np.linalg.norm(kin.jacobian(q)[:3, 1]))
    return r


if __name__ == "__main__":
    with ProcessPoolExecutor(min(20, os.cpu_count())) as ex:
        R = dict(zip(CASES, ex.map(run, CASES.values())))
    b = R["current"]
    lim = dict(kg=b["arm_kg"] + 1e-6, push=b["push_hard_n"] + 1e-6, own=b["own_weight_rated_pct"] - 1e-6)
    out = {}
    for n, r in R.items():
        S, S0 = dt.score(r, lim), dt.score(b, lim)
        w = float(np.mean([x / abs(y) for x, y in zip(S[1], S0[1])]) - np.mean([x / abs(y) for x, y in zip(S0[1], S0[1])]))
        out[n] = {**{k: r[k] for k in ("load_kg", "stop_mm", "price", "arm_kg", "push_hard_n", "bend", "reach_level_m", "force_n", "own_weight_rated_pct", "upper_kg", "fore_kg", "upper_I", "fore_I", "upper_I_joint", "fore_I_joint", "M22", "tg2", "r")},
                  "violation": S[0], "beats": bool(do.dominates(S, S0)), "beaten": bool(do.dominates(S0, S)), "weighted_change": w}
        out[n]["limits_broken"] = [t for t, bad in (("weight", r["arm_kg"] > lim["kg"] * 1.0001), ("bending", r["bend"] > 1.0002), ("smallest force", r["push_hard_n"] > lim["push"] * 1.0001), ("own weight", r["own_weight_rated_pct"] < lim["own"] - .001), ("load", r["load_kg"] < dt.JOB["load"]), ("force", r["force_n"] < dt.JOB["force"]), ("reach", r["reach_level_m"] < dt.JOB["reach"])) if bad]
        print(f"{n:38s}", {k: round(v, 3) if isinstance(v, float) else v for k, v in out[n].items()})
    P = {n: dt.score(R[n], lim) for n in ("upper arm 212 mm", "wrist cubemars_ake60_8_kv80", "child")}
    out["child"]["beats_parent"] = {n: bool(do.dominates(P["child"], P[n])) for n in P if n != "child"}
    print("child beats", out["child"]["beats_parent"])
    (do.OUT / "evolution_example.json").write_text(json.dumps(out, indent=1), newline="\n")
