"""What the mechanics allow whatever the controller, and where a controller lands: today's reBot arm and the arm of the search.
  stop     best: the benchmark's, the moving joint brakes at its peak torque, the others hold; then the tuned and today's position controller
           (codesign_control.json); motors off: the arm falls, friction only. The best is a bound for controllers that keep the arm's shape only: with
           every joint free to move (a linear programme per step) the tool alone stops in 2-4 mm, the light wrist thrown back while the arm goes on
  payload  best: peak torque, no acceleration (held for seconds); the benchmark: peak, 2 m/s^2; lasting: rated torque, no acceleration
  push     best: the friction taken off fully (the felt mass stays); motors off: the benchmark
PYTHONPATH=robotnode/src:linkmsg/src python tools/metric_bounds.py  ->  docs/design-validation/metric_bounds.json"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import brake, design_metrics, level_pose  # noqa: E402

Z = np.zeros(6)


def vals(d):
    v = do.drives(d)
    return cd.model(d), {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated", "fr", "N", "eta")}


def all_joints(kin, c, q0, j, h=5e-4):
    """The tool's way (m) when every joint may move: at each step the torques that slow the tool most."""
    J = kin.jacobian(q0)[:3]
    r = np.linalg.norm(J[:, j])
    g = kin.inverse_dynamics(q0, Z, Z)
    dq = np.zeros(6)
    dq[j] = (-1.0 if g[j] >= 0 else 1.0) / r
    q, way, u0 = q0.copy(), 0.0, J @ dq
    u0 = u0 / np.linalg.norm(u0)
    for _ in range(2000):
        J = kin.jacobian(q)[:3]
        v = J @ dq
        if v @ u0 <= 0:
            return way
        A = J @ np.linalg.inv(kin.mass_matrix(q) + np.diag(c["jref"]))
        s = linprog(u0 @ A, bounds=list(zip(-c["peak"], c["peak"])))
        dq = dq + h * np.linalg.solve(kin.mass_matrix(q) + np.diag(c["jref"]), s.x - kin.inverse_dynamics(q, dq, Z))
        q = q + h * dq
        way += h * float(v @ u0)
    return None


def off(kin, c, q0, j, T=.3, h=5e-4):
    """Motors off: the way after 0.3 s (friction only)."""
    B = da.backdrive_torque(c["fr"], c["N"], c["eta"], .02)
    J = kin.jacobian(q0)[:3]
    dq = np.zeros(6)
    dq[j] = (-1.0 if kin.inverse_dynamics(q0, Z, Z)[j] >= 0 else 1.0) / np.linalg.norm(J[:, j])
    q, p0 = q0.copy(), kin.tip_pose(q0)[0]
    for _ in range(int(T / h)):
        dq = dq + h * np.linalg.solve(kin.mass_matrix(q) + np.diag(c["jref"]), -B * np.tanh(dq / .02) - kin.inverse_dynamics(q, dq, Z))
        q = q + h * dq
    return float(np.linalg.norm(kin.tip_pose(q)[0] - p0))


if __name__ == "__main__":
    CC = json.load(open(do.OUT / "codesign_control.json"))
    out = {}
    for name, e in (("today", CC[0]), ("new", next(c for c in CC if c["chosen"]))):
        kin, c = vals(e["design"])
        ql = level_pose(kin)
        J, R = kin.jacobian(ql)[:3], np.hypot(*kin.tip_pose(ql)[0][:2])
        js = [j for j in range(6) if np.linalg.norm(J[:, j]) > .1 * R]
        one = {j + 1: 1e3 * brake(kin, ql, j, c["jref"], c["peak"], 1 / np.linalg.norm(J[:, j]))["path"] for j in js}
        S = {j + 1: 1e3 * all_joints(kin, c, ql, j) for j in js}
        B = da.backdrive_torque(c["fr"], c["N"], c["eta"], .02)
        m = {k: design_metrics(kin, c["jref"], c[t], c["rated"], B, n=1200, accel=a) for k, t, a in (("hold_peak", "peak", 0.), ("rule", "peak", 2.), ("hold_rated", "rated", 0.))}
        out[name] = dict(stop_one_joint_mm=one, stop_all_joints_free_mm=S, stop_tuned_mm=e["tuned_mm"], stop_today_gains_mm=e["today_gains_mm"],
                         motors_off_300ms_mm=1e3 * max(off(kin, c, ql, j) for j in js), payload_p10={k: v["payload_kg"] for k, v in m.items()}, payload_median={k: v["payload_median_kg"] for k, v in m.items()},
                         push_n=[m["rule"]["push_easy_n"], m["rule"]["push_hard_n"]], reach_m=m["rule"]["reach_level_m"])
        print(name, json.dumps(out[name], indent=1))
    best = min(c["tuned_mm"] for c in CC[1:])
    out["screen"] = dict(best_tuned_mm=best, below_bound=sum(c["tuned_mm"] < c["ideal_mm"] for c in CC), cannot_win=sum(c["ideal_mm"] > best for c in CC[1:]), of=len(CC) - 1)
    print(out["screen"])
    (do.OUT / "metric_bounds.json").write_text(json.dumps(out, indent=1), newline="\n")
