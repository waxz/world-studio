"""Which layer moves the four metrics: the body, the motor, or the control? One thing is changed at a time on today's reBot arm (QDD), all else kept.
The benchmark (design_tests.py) has no controller: full brake at once, motors off. Here the control layer is added to it:
  torque limit     the drives held to their rated (continuous) torque in place of the peak
  acceleration     the payload moved gently (0.5 m/s^2) or fast (5)
  friction comp.   a share of the motor's friction taken off by the controller, so that a hand must beat the rest only
  reaction time    the arm runs on at 1 m/s before the brake starts
  gains            the stop by the position controller (reference frozen, gravity carried, torque clipped at the peak) in place of a full brake: simulated
PYTHONPATH=robotnode/src:linkmsg/src python tools/metric_layers.py  ->  docs/design-validation/metric_layers.json"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import brake, design_metrics, level_pose  # noqa: E402

KP, KD = np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])     # rebot_b601_rs.yaml
N = 300


def measure(d, peak=1.0, rated=False, comp=0.0, accel=2.0, delay=0.0):
    kin, v = cd.model(d), do.drives(d)
    c = {k: np.array([x[k] for x in v], float) for k in ("jref", "peak", "rated", "fr", "N", "eta")}
    B = da.backdrive_torque(c["fr"], c["N"], c["eta"], .02) * (1 - comp)
    m = design_metrics(kin, c["jref"], c["rated"] if rated else c["peak"] * peak, c["rated"], B, n=N, accel=accel)
    s = m["stop_mm"]
    return dict(payload_kg=m["payload_kg"], reach_m=m["reach_level_m"], push_easy_n=m["push_easy_n"], push_hard_n=m["push_hard_n"], stop_mm=None if s is None else s + 1e3 * delay)


def stop_by_gains(d, scale=1.0, h=2e-4, T=1.0):
    """The tool's largest way (mm) after the reference is frozen, the worst joint. scale: on the stiffness; the damping with its root."""
    kin, v = cd.model(d), do.drives(d)
    jr, pk = np.array([x["jref"] for x in v]), np.array([x["peak"] for x in v])
    ql = level_pose(kin)
    J = kin.jacobian(ql)[:3]
    out = []
    for j in range(6):
        r = np.linalg.norm(J[:, j])
        if r < .1 * np.hypot(*kin.tip_pose(ql)[0][:2]):
            continue
        g0 = kin.inverse_dynamics(ql, np.zeros(6), np.zeros(6))
        dq = np.zeros(6)
        dq[j] = (-1.0 if g0[j] >= 0 else 1.0) / r                                       # moving down, its weight against the brake
        q, p0, far = ql.copy(), kin.tip_pose(ql)[0], 0.0
        for _ in range(int(T / h)):
            g = kin.inverse_dynamics(q, np.zeros(6), np.zeros(6))
            tau = np.clip(g + KP * scale * (ql - q) - KD * np.sqrt(scale) * dq, -pk, pk)
            bias = kin.inverse_dynamics(q, dq, np.zeros(6))
            dq = dq + h * np.linalg.solve(kin.mass_matrix(q) + np.diag(jr), tau - bias)
            q = q + h * dq
            far = max(far, float(np.linalg.norm(kin.tip_pose(q)[0] - p0)))
        out.append(1e3 * far)
    return max(out)


if __name__ == "__main__":
    B = do.BUILT
    new = json.load(open(do.OUT / "optimize.json"))["chosen"]["balanced"]["design"]
    CASES = {("base", "today, ideal control"): (B, {}),
             ("body", "links 20 % longer"): ({**B, "lu": 1.2, "lf": 1.2}, {}), ("body", "links 20 % shorter"): ({**B, "lu": .8, "lf": .8}, {}),
             ("body", "elbow motor at the shoulder"): ({**B, "elbow_at": "shoulder"}, {}),
             ("motor", "elbow motor RS00"): ({**B, "elbow": "robstride_rs00"}, {}), ("motor", "shoulder and elbow DM-J4340P (40:1)"): ({**B, "shoulder": "damiao_dm_j4340p_2ec_24v", "elbow": "damiao_dm_j4340p_2ec_24v"}, {}),
             ("control", "torque limit 70 % of the peak"): (B, dict(peak=.7)), ("control", "rated torque only"): (B, dict(rated=True)),
             ("control", "gentle, 0.5 m/s2"): (B, dict(accel=.5)), ("control", "fast, 5 m/s2"): (B, dict(accel=5.)),
             ("control", "friction compensation 70 %"): (B, dict(comp=.7)),
             ("control", "reaction 10 ms"): (B, dict(delay=.01)), ("control", "reaction 50 ms"): (B, dict(delay=.05))}
    out = {"cases": []}
    for (layer, name), (d, k) in CASES.items():
        m = measure(d, **k)
        out["cases"].append(dict(layer=layer, name=name, **m))
        print(f"{layer:8s}{name:38s}", {a: None if b is None else round(b, 2) for a, b in m.items()}, flush=True)
    b, n = measure(B), measure(new)
    out["gain_of_new_arm_pct"] = {f"{int(1e3 * t)} ms": 100 * ((n["stop_mm"] + 1e3 * t) / (b["stop_mm"] + 1e3 * t) - 1) for t in (0, .01, .05, .1)}
    print("shorter stop of the new arm, %:", out["gain_of_new_arm_pct"])
    out["stop_by_gains_mm"] = {f"{s:g}": dict(today=stop_by_gains(B, s), new=stop_by_gains(new, s)) for s in (.1, .3, 1, 3)}
    print("stop by the controller, mm:", out["stop_by_gains_mm"])
    (do.OUT / "metric_layers.json").write_text(json.dumps(out, indent=1), newline="\n")
