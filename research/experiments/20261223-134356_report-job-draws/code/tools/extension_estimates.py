"""First estimates of the four extensions of the arm search (research/arm-codesign/): each alone on the reBot B601-RS, scored by robotnode/codesign.py's metrics.
  motor place   the elbow motor at the shoulder's axis, a 1:1 belt (tools/design_optimize.py's assumptions: 0.05 kg, 0.1 N m, 5 %)
  motor on the base   the elbow motor stands still on the shoulder's housing and turns the forearm by a 1:1 parallelogram: it holds the forearm against the ground, not
                against the upper arm. Torques, speeds, rotor inertia and limits are taken at the motors: motor angles G q, tau_joint = G^T tau_motor
  wall          the upper arm's and forearm's structure x 0.7 and x 1.3 in mass (strength not checked here)
  spring        a balancing torque. "one spring": joint 2 only, K sin(q2 + c), what a zero-free-length spring from the base to the upper arm gives, fitted to the arm's own
                weight; "two springs": joints 2 and 3 of the planar arm balanced in every pose (the second through a parallelogram); each also for the weight with half the load
                Friction in the spring's guide, as a share of its largest torque, is counted against motor 2 in every number (moving up it is; a stop it would help) and
                added to what a push must overcome: 5 % (rollers, assumed), 27 % (a sliding pin: the share of the gravity torque Lee and Yoo 2026 measured)
  7th joint     only its cost: an RS00 (0.31 kg) and 0.15 kg of housing in the middle of the upper arm; its gain needs other metrics
Loads at the motors' full peak torque, as the talk. "hours": the load held still at the rated (continuous) torque.
PYTHONPATH=robotnode/src:linkmsg/src python tools/extension_estimates.py  ->  docs/design-validation/extension_estimates.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_direct as dd  # noqa: E402
import design_optimize as do  # noqa: E402
import exprec  # noqa: E402
import stop_minimal as sm  # noqa: E402

from robotnode import codesign as cm  # noqa: E402
from robotnode import drive_arch as da  # noqa: E402
from robotnode.design_tests import add_mass, even_poses  # noqa: E402

CASES = {"reBot RS": {}, "elbow motor at the shoulder": dict(elbow_at="shoulder"), "elbow motor on the base": dict(elbow_at="shoulder", ground=True), "walls x 0.7": dict(tu=.7, tf=.7), "walls x 1.3": dict(tu=1.3, tf=1.3), "one spring, arm": dict(spring=(1, 0)), "one spring, arm + 1 kg": dict(spring=(1, 1.0)),
         "two springs, arm": dict(spring=(2, 0)), "two springs, arm + 1 kg": dict(spring=(2, 1.0)), "one spring, 5 % friction": dict(spring=(1, 0), rub=.05), "one spring, 27 % friction": dict(spring=(1, 0), rub=.27),
         "base motor + one spring": dict(elbow_at="shoulder", ground=True, spring=(1, 0)), "base motor + spring, 5 %": dict(elbow_at="shoulder", ground=True, spring=(1, 0), rub=.05),
         "7th joint's weight": dict(seventh=True)}


POSES, HOLD_POSES = 6000, 3000


class Sprung:
    """A Kinematics whose weight torque has the springs' in it."""

    def __init__(self, kin, n, kg):
        self.k, self.n, z = kin, n, np.zeros(6)
        Q = even_poses(kin, 1500, 5)
        W = np.array([kin.inverse_dynamics(q, z, z) + kg * 9.81 * kin.jacobian(q)[2] for q in Q])
        self.f = (lambda q: np.c_[np.sin(q[:, 1]), np.cos(q[:, 1])]) if n == 1 else (lambda q: np.c_[np.sin(q[:, 1]), np.cos(q[:, 1]), np.sin(q[:, 1] - q[:, 2]), np.cos(q[:, 1] - q[:, 2]), np.sin(q[:, 1] + q[:, 2]), np.cos(q[:, 1] + q[:, 2])])
        self.c = [np.linalg.lstsq(self.f(Q), W[:, j], rcond=None)[0] for j in ((1,) if n == 1 else (1, 2))]
        self.left = [float(np.abs(W[:, 1 + i] - self.f(Q) @ c).max()) for i, c in enumerate(self.c)]
        self.most = [float(np.abs(W[:, 1 + i]).max()) for i in range(len(self.c))]
        self.amp = float(np.hypot(*self.c[0][:2]))

    def __getattr__(self, a):
        return getattr(self.k, a)

    def inverse_dynamics(self, q, dq, ddq):
        t = np.array(self.k.inverse_dynamics(q, dq, ddq), float)
        for i, c in enumerate(self.c):
            t[1 + i] -= float((self.f(np.asarray(q)[None]) @ c)[0])
        return t


class AtMotors:
    """The arm in its motors' coordinates: motor 3's angle is the forearm's against the ground (joint 2 + joint 3 along joint 2's axis)."""

    def __init__(self, kin):
        J = kin.jacobian(np.array([0, 1.0, 1.0, 0, 0, 0]))
        s = float(np.sign(J[3:, 1] @ J[3:, 2]))                              # the two axes parallel or opposite
        G = np.eye(6)
        G[2, 1] = s                                                        # motor 3 = joint 3 + s x joint 2
        self.k, self.G, self.Gi = kin, G, np.linalg.inv(G)

    def __getattr__(self, a):
        return getattr(self.k, a)

    def jacobian(self, q):
        return self.k.jacobian(q) @ self.Gi

    def mass_matrix(self, q):
        return self.Gi.T @ self.k.mass_matrix(q) @ self.Gi

    def inverse_dynamics(self, q, dq, ddq):
        return self.Gi.T @ np.asarray(self.k.inverse_dynamics(q, self.Gi @ dq, self.Gi @ ddq), float)


def run(n):
    ch = dict(CASES[n])
    spring, seventh, ground, rub = ch.pop("spring", None), ch.pop("seventh", False), ch.pop("ground", False), ch.pop("rub", 0)
    d = dd.REBOT | ch
    kin, v = cd.model(d), do.drives(d)
    if seventh:
        add_mass(kin, 1, .46, [-.118, 0, -.03])
    if ground:
        kin = AtMotors(kin)
    if spring:
        kin = Sprung(kin, *spring)
    c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    loss = np.eye(6)[1] * (rub * kin.amp if spring else 0.0)
    peak, rated = c("peak") - loss, c("rated") - loss
    r = cm.codesign_metrics(kin, c("jref"), peak, rated, da.backdrive_torque(c("fr"), c("N"), c("eta"), .02) + loss, sm.KP, sm.KD, n=POSES, samples=True)
    o = {k: x[0] for k, x in r["values"].items()} | dict(pm_load=r["values"]["load_kg"][1], pm_stop=r["values"]["stop_load_mm"][1])
    Q, z, up, hours, own, down = even_poses(kin, HOLD_POSES, 3), np.zeros(6), np.array([0, 0, 1.0]), [], [], []
    for q in Q:
        t = kin.tip_pose(q)[0]
        if .3 <= np.hypot(t[0], t[1]) <= .65:
            g, J = kin.inverse_dynamics(q, z, z), kin.jacobian(q)
            hours.append(da.dyn_payload(kin, q, c("jref"), up, 0.0, rated))
            own.append(bool((np.abs(g) <= rated).all()))
            down.append(da.push_capacity(g, J[2], peak, 1.0))
    o |= dict(hours_p50=float(np.median(hours)), hours_p10=float(np.percentile(hours, 10)), own_rated_pct=100 * float(np.mean(own)), press_down_n=float(np.percentile(down, 10)))
    if spring:
        o |= dict(spring_nm=kin.amp, left_nm=kin.left, most_nm=kin.most)
    return n, o, r["samples"], np.array(hours)


if __name__ == "__main__":
    from robotnode import actuator_library as lib
    with exprec.run("arm-extensions", question="How much load and stop distance does each change of the reBot RS give, alone?", inputs=[do.BASE, lib.FILE],
                    settings=dict(baseline=dd.REBOT, cases=CASES, job=cm.JOB, poses=POSES, pose_seed=1, hold_poses=HOLD_POSES, hold_seed=3, controller=dict(kp=sm.KP, kd=sm.KD), torque="the motors' full peak")) as x:
        with ProcessPoolExecutor(14) as ex:
            R = list(ex.map(run, CASES))
        out = {n: o for n, o, _, _ in R}
        for t, k in (("poses", "zone"), ("outer", "outer")):
            P = [(n, {a: b[s[k]] for a, b in s.items()}, np.flatnonzero(s[k])) for n, _, s, _ in R]
            cat = lambda f: np.concatenate([f(s, i) for _, s, i in P])  # noqa: E731
            x.table(t, dict(arm=np.concatenate([[n] * len(i) for n, _, i in P]), pose=cat(lambda s, i: i), **{f"q{j + 1}": cat(lambda s, i, j=j: s["q"][:, j]) for j in range(6)}, r_m=cat(lambda s, i: s["r"]), z_m=cat(lambda s, i: s["xyz"][:, 2]),
                            load_kg=cat(lambda s, i: s["load_kg"]), stop_empty_mm=cat(lambda s, i: s["stop_empty_mm"]), stop_2kg_mm=cat(lambda s, i: s["stop_load_mm"])),
                    units=dict(r_m="m", z_m="m", load_kg="kg", stop_empty_mm="mm", stop_2kg_mm="mm", **{f"q{j + 1}": "rad" for j in range(6)}),
                    about=dict(arm="the changed arm", pose="number of the sampled pose", r_m="tool's distance from the base axis", z_m="tool's height", load_kg="largest load moved at 2 m/s2", stop_empty_mm="stop from 1 m/s, empty hand", stop_2kg_mm="stop from 1 m/s with 2 kg", **{f"q{j + 1}": f"angle of joint {j + 1}" for j in range(6)}),
                    note="Every sampled pose in the work zone, 0.3 to 0.65 m." if t == "poses" else "Of these, the zone's outer 0.1 m; the benchmark takes the smaller load of the two tables.")
        x.table("hold", dict(arm=np.concatenate([[n] * len(h) for n, _, _, h in R]), hours_kg=np.concatenate([h for _, _, _, h in R])), units=dict(hours_kg="kg"), about=dict(arm="the changed arm", hours_kg="load held still at the continuous torque"))
        f = "reBot RS"
        x.metric("load", "outer", "load_kg", "p10", by="arm", unit="kg", label="Load in 90 % of the poses, outer zone", better="higher", reference=f)
        x.metric("load_zone", "poses", "load_kg", "p10", by="arm", unit="kg", label="Load in 90 % of the poses, whole zone", better="higher", reference=f)
        x.metric("stop", "poses", "stop_2kg_mm", "p90", by="arm", unit="mm", label="Stop with 2 kg, 90 % of the poses", better="lower", reference=f)
        x.metric("stop_typical", "poses", "stop_2kg_mm", "median", by="arm", unit="mm", label="Stop with 2 kg, typical pose", better="lower", reference=f)
        x.metric("stop_empty", "poses", "stop_empty_mm", "p90", by="arm", unit="mm", label="Stop, empty hand, 90 % of the poses", better="lower", reference=f)
        x.metric("hours", "hold", "hours_kg", "median", by="arm", unit="kg", label="Load held for hours, typical pose", better="higher", reference=f)
        x.chart("bars", metric="load", title="Load in 90 % of the poses"), x.chart("bars", metric="stop", title="Stop distance with 2 kg"), x.chart("curve", "poses", y="stop_2kg_mm", by="arm", title="Stop with 2 kg over all poses", only=("reBot RS", "elbow motor at the shoulder", "elbow motor on the base", "one spring, 5 % friction", "base motor + spring, 5 %")), x.chart("curve", "outer", y="load_kg", by="arm", title="Load over all poses, outer zone", only=("reBot RS", "elbow motor at the shoulder", "elbow motor on the base", "one spring, 5 % friction", "base motor + spring, 5 %"))
        x.finding("Calculated with ideal parts; the friction of the spring and the losses of the belt are assumed. No collisions.")
        b = out["reBot RS"]
        for n, o in out.items():
            print(f"{n:28s} load {o['load_kg']:.2f} ({100 * (o['load_kg'] / b['load_kg'] - 1):+.0f} %, +-{o['pm_load']:.2f})  stop 2 kg {o['stop_load_mm']:.0f} ({100 * (o['stop_load_mm'] / b['stop_load_mm'] - 1):+.0f} %, +-{o['pm_stop']:.1f})  empty {o['stop_empty_mm']:.0f}  hours typical {o['hours_p50']:.2f}, 90 % {o['hours_p10']:.2f} kg  own weight held for hours {o['own_rated_pct']:.0f} %  press {o['press_n']:.0f} down {o['press_down_n']:.0f} N  feel {o['push_easy_n']:.1f}-{o['push_hard_n']:.1f}",
                  {k: np.round(o[k], 2).tolist() for k in ("spring_nm", "most_nm", "left_nm") if k in o})
    (do.OUT / "extension_estimates.json").write_text(json.dumps(out, indent=1), newline="\n")
