"""The inner loop of the co-design: for today's arm and every arm of the search that is at least as good on all goals, the position controller is tuned for
the shortest stop, and the arms are ranked again.
  body x     from docs/design-validation/optimize.json (the search itself assumed a full brake at once)
  control u  each joint's damping as a share of the most it can have (its own limit below), and the stiffness as damping x a rate (1/s; the config's is 20)
  goal       the tool's largest way after the reference is frozen at 1 m/s, stretched out, the worst joint (simulated, torque clipped at the peak)
  limit      stable with all gains doubled (6 dB) in 200 poses' linear model, with the delay of the loop inside the drive: 1 ms, and 3 ms for a loop over
             the bus (both placeholders, rebot_b601_rs_actuator_mit.yaml). Rigid joints, no encoder noise: a real gear allows less.
PYTHONPATH=robotnode/src:linkmsg/src python tools/codesign_control.py  ->  docs/design-validation/codesign_control.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
from metric_layers import KD, KP  # noqa: E402

from robotnode.design_tests import even_poses, level_pose  # noqa: E402

H, T = 5e-4, .4
SHARE, RATE = np.linspace(.3, 1, 36), (20, 40, 80, 120, 160, 240, 320, 480)


def stable(M, kp, kd, delay):
    """The delayed loop M ddx = -kp x(t-d) - kd dx(t-d), sampled at H: all its modes decay."""
    n, k = len(M), int(round(delay / H))
    Mi = np.linalg.inv(M)
    Z = np.zeros((2 * n + n * k,) * 2)                      # x, v, and the k torques still on their way
    Z[:n, :n] = Z[n:2 * n, n:2 * n] = np.eye(n)
    Z[:n, n:2 * n] = H * np.eye(n)
    Z[n:2 * n, 2 * n:3 * n] = H * Mi
    Z[:n, 2 * n:3 * n] = H * H * Mi
    for i in range(k - 1):
        Z[(2 + i) * n:(3 + i) * n, (3 + i) * n:(4 + i) * n] = np.eye(n)
    Z[-n:, :n], Z[-n:, n:2 * n] = -np.diag(kp), -np.diag(kd)
    return np.abs(np.linalg.eigvals(Z)).max() < 1


def stop(kin, jr, pk, ql, kp, kd, delay):
    J, p0 = kin.jacobian(ql)[:3], kin.tip_pose(ql)[0]
    z, out, k = np.zeros(6), 0.0, int(round(delay / H))
    g0 = kin.inverse_dynamics(ql, z, z)
    for j in range(6):
        r = np.linalg.norm(J[:, j])
        if r < .1 * np.hypot(*p0[:2]):
            continue
        dq = np.zeros(6)
        dq[j] = (-1.0 if g0[j] >= 0 else 1.0) / r
        q, buf = ql.copy(), [g0] * k
        for _ in range(int(T / H)):
            buf.append(np.clip(kin.inverse_dynamics(q, z, z) + kp * (ql - q) - kd * dq, -pk, pk))
            dq = dq + H * np.linalg.solve(kin.mass_matrix(q) + np.diag(jr), buf.pop(0) - kin.inverse_dynamics(q, dq, z))
            q = q + H * dq
            out = max(out, float(np.linalg.norm(kin.tip_pose(q)[0] - p0)))
    return 1e3 * out


def tune(a):
    d, delay = a
    kin, v = cd.model(d), do.drives(d)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    ql = level_pose(kin)
    Ms = [kin.mass_matrix(q) + np.diag(jr) for q in even_poses(kin, 200, 2)]
    ok = lambda kp, kd: all(stable(M, 2 * kp, 2 * kd, delay) for M in Ms)  # noqa: E731
    I = [min(1 / np.linalg.inv(M)[j, j] for M in Ms) for j in range(6)]          # what the joint feels, the others free: its lightest pose
    grid = []
    for w in RATE:
        top = []
        for j in range(6):                                                       # the most damping of each joint alone
            lo, hi = 0.0, 200.0
            for _ in range(18):
                m = (lo + hi) / 2
                lo, hi = (m, hi) if stable(np.array([[I[j]]]), np.array([2 * m * w]), np.array([2 * m]), delay) else (lo, m)
            top.append(lo)
        for sh in SHARE[::-1]:                                                   # the most that is stable, and less of it
            kd = sh * np.array(top)
            if ok(w * kd, kd):
                for f in (1, .85, .7):
                    grid.append((stop(kin, jr, pk, ql, f * w * kd, f * kd, delay), float(f * sh), w, (f * kd).round(2).tolist()))
                break
    best = min(grid)
    return dict(today_gains_mm=stop(kin, jr, pk, ql, KP, KD, delay), today_gains_ok=bool(ok(KP, KD)), tuned_mm=best[0], share=best[1], rate=best[2], kd=best[3], allowed=len(grid))


if __name__ == "__main__":
    o = json.load(open(do.OUT / "optimize.json"))
    b = o["base"]
    S = o["designs"]
    # as in design_optimize: on the front, and at least as good as today's (its 120-pose value) on all three goals
    b120 = do.evaluate(do.BUILT)
    arms = [("today", do.BUILT, None)] + [(f"arm {i}", S[i]["d"], S[i]) for i in o["front"] if S[i]["payload_kg"] >= b120["payload_kg"] - 5e-5 and S[i]["reach_level_m"] >= b120["reach_level_m"] - 5e-5 and S[i]["stop_mm"] <= b120["stop_mm"] + 5e-5]
    with ProcessPoolExecutor(min(16, os.cpu_count())) as ex:
        R = {t: list(ex.map(tune, [(a[1], t) for a in arms])) for t in (.001, .003)}
    out = []
    for (n, d, s), r, r3 in zip(arms, R[.001], R[.003]):
        m = s or b120
        out.append(dict(name=n, chosen=s is not None and all(abs(d[k] - o["chosen"]["balanced"]["design"][k]) < 1e-3 for k in ("lu", "lf", "tu", "tf")), payload_kg=m["payload_kg"], reach_m=m["reach_level_m"], ideal_mm=m["stop_mm"], design=d, **r, slow_loop=r3))
        print({k: round(v, 2) if isinstance(v, float) else v for k, v in out[-1].items() if k not in ("design", "kd", "slow_loop")}, "slow", round(r3["tuned_mm"], 1), r3["rate"], flush=True)
    for k in ("ideal_mm", "today_gains_mm", "tuned_mm"):
        print(k, "order:", [x["name"] for x in sorted(out, key=lambda x: x[k])][:6])
    print("order kept, ideal against tuned (Spearman):", round(float(np.corrcoef(*(np.argsort(np.argsort([x[k] for x in out[1:]])) for k in ("ideal_mm", "tuned_mm")))[0, 1]), 2))
    (do.OUT / "codesign_control.json").write_text(json.dumps(out, indent=1), newline="\n")
