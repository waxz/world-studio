"""The touch per joint and for the whole arm, in the MOTORS' coordinates: a push F e at the tool gives motor i the torque F |(G^-T J^T e)_i|; it moves when that passes its back-drive torque
tau_f,i = (friction + N x 0.02 N m) / efficiency (robotnode/drive_arch.py). Two friction sets for the RS06 / RS00: the estimate of the motor list, 5 % of the rated torque (0.55 / 0.25 N m), and
what others measured (0.16 / 0.10 N m, docs/design-metrics.md). For each task:
  least push   the smallest of the joints' values, per direction; the easiest and the hardest of 200 directions
  shoulder     the push that motor 2 needs to notice, in its best direction: tau_f,2 / |(G^-T J_v^T)_2|
  force error  how wrong a tool force from all six motor currents can be: sum over the joints of |column i of the force part of (J^T)^-1 G^T| tau_f,i
Spring friction adds to motor 2. PYTHONPATH=robotnode/src:linkmsg/src python tools/report_touch.py"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
import report_core as rc  # noqa: E402

POSES, SEED, SIGMA = 4000, 1, .05
FR = {"estimated": {}, "measured by others": {"robstride_rs06": .16, "robstride_rs00": .10}}
R = rc.dd.REBOT
CASES = {"reBot RS": (R, {}, {}), "arm 1": (rc.ARM1, {}, {}), "base side": (R | rc.BASE, dict(ground=True), {}), "base side, 0.3 N m": (R | rc.BASE, dict(ground=True), {2: .2})}
CASES |= {f"spring, {k:g} N m": (R, {}, {1: k}) for k in (.25, .5, 1, 2)}                      # (moved motors have 0.1 N m already: 0.1 + 0.2 = 0.3)


def ball(n):
    i = np.arange(n) + .5
    z, p = 1 - 2 * i / n, np.pi * (1 + 5 ** .5) * i
    return np.c_[np.sqrt(1 - z * z) * np.cos(p), np.sqrt(1 - z * z) * np.sin(p), z]


def job(a):
    (d, k, extra), fr = CASES[a[0]], FR[a[1]]
    arm, U = rc.Arm(d, **k), ball(200)
    f = np.array([fr[m] + (arm.fr[j] - rc.do.CAT[m]["fr"]) if (m := rc.do.motor(d, j + 1)) in fr else arm.fr[j] for j in range(6)])
    f = f + np.array([extra.get(j, 0) for j in range(6)])
    tf = rc.da.backdrive_torque(f, arm.N, arm.eta, .02)
    out = []
    for q in rc.reach_tasks(arm, rc.tasks(POSES, SEED)):
        if np.isnan(q).any():
            out.append([np.nan] * 8)
            continue
        J = arm.kin.jacobian(q)
        s = np.linalg.svd(J, compute_uv=False)[-1]
        P = (tf / np.maximum(np.abs(U @ J[:3]), 1e-9)).min(1)
        err = (np.linalg.norm(np.linalg.inv(J.T)[:3], axis=0) * tf).sum() if s > SIGMA else np.nan
        out.append([P.min(), P.max(), *(tf / np.maximum(np.linalg.norm(J[:3], axis=0), 1e-9))[:5], err])
    return a, tf, np.array(out)


if __name__ == "__main__":
    with exprec.run("report-touch", question="What does the base-side elbow motor, or friction of a spring, do to the push that each joint can feel?", inputs=[rc.do.BASE, rc.NEW],
                    settings=dict(poses=POSES, pose_seed=SEED, directions=200, friction_sets=FR, rotor_drag_n_m=.02, cases={n: dict(design=c[0], **c[1], extra_friction={str(k + 1): v for k, v in c[2].items()}) for n, c in CASES.items()}, least_singular_value=SIGMA)) as x:
        J = [(c, f) for f in FR for c in CASES]
        with ProcessPoolExecutor(8) as ex:
            O = list(ex.map(job, J))
        fine = {a: ~np.isnan(o).any(1) for a, _, o in O}
        ok = np.all([v for (c, _), v in fine.items() if c != "arm 1"], 0)
        both = ok & fine["arm 1", "estimated"]
        print("arm 1 against the reBot on the", int(both.sum()), "tasks both reach (median N, easiest, hardest direction):", {f"{c}, {f}": np.round(np.median(o[both][:, :2], 0), 2).tolist() for (c, f), _, o in O if c in ("arm 1", "reBot RS")})
        a1 = [(k, tf, o) for k, tf, o in O if k[0] in ("arm 1", "reBot RS")]
        x.table("arm1", dict(case=np.repeat([f"{k[0]}; {k[1]}" for k, *_ in a1], both.sum()), task=np.tile(np.flatnonzero(both), len(a1)), easy_n=np.concatenate([o[both, 0] for *_, o in a1]), hard_n=np.concatenate([o[both, 1] for *_, o in a1])), units=dict(easy_n="N", hard_n="N"),
                about=dict(case="arm; friction set", task="tool tasks that both arms reach", easy_n="least push, easiest direction", hard_n="least push, hardest direction"))
        x.metric("arm1_hard", "arm1", "hard_n", "median", by="case", unit="N", label="Arm 1: least push, hardest direction", better="lower", reference="reBot RS; estimated")
        O, J = [o for o in O if o[0][0] != "arm 1"], [j for j in J if j[0] != "arm 1"]
        name = [f"{c}; {f}" for c, f in J]
        n = int(ok.sum())
        print("tasks", len(ok), "counted (every arm reaches, away from singular poses)", n)
        for (c, f), (_, tf, _) in zip(J, O):
            print("%-20s %-20s back-drive torque (N m)" % (c, f), np.round(tf, 2))
        V, c = np.concatenate([o[ok] for *_, o in O]), ["easy_n", "hard_n", *[f"joint{i}_n" for i in range(1, 6)], "force_error_n"]
        x.table("touch", dict(case=np.repeat(name, n), task=np.tile(np.flatnonzero(ok), len(J)), **{k: V[:, i] for i, k in enumerate(c)}), units={k: "N" for k in c},
                about=dict(case="arm; friction set", task="number of the tool task", easy_n="least push that moves any joint, easiest direction", hard_n="the same, hardest direction", force_error_n="largest error of a tool force from all six motor currents", **{f"joint{i}_n": f"least push that moves motor {i}, in its best direction" for i in range(1, 6)}), note="Joint 6 turns about a line through the tool point: a push there gives it no torque.")
        ref = "reBot RS; estimated"
        for m, k, l in (("easy", "easy_n", "Least push, easiest direction"), ("hard", "hard_n", "Least push, hardest direction"), ("shoulder", "joint2_n", "Push that the shoulder motor feels"), ("elbow", "joint3_n", "Push that the elbow motor feels"), ("error", "force_error_n", "Error of a force from all motors")):
            x.metric(m, "touch", k, "median", by="case", unit="N", label=l, better="lower", reference=ref)
        for i, nm in enumerate(name):
            v = np.median(V[i * n:(i + 1) * n], 0)
            print("%-42s" % nm, dict(zip(c, np.round(v, 2).tolist())))
        x.finding("Friction is constant here (no difference between start and slide, no load dependence); neither friction set was measured on our motors.")
