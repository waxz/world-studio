"""Balancing springs for the reBot's shoulder: the equations of research/arm-codesign/, checked, and what a real spring changes.
  law        tau = k (1 - s0/s) a L sin(theta), against a MuJoCo tendon
  real       the best spring of free length s0 for the wanted K sin(theta) over the shoulder's +-90 degrees: what is left
  two links  perfect balance of upper arm and forearm by three springs without a parallelogram: ground-upper arm, ground-forearm, upper arm-forearm; the energy over all poses
  size       K against the load for hours, the hold torque with an empty and a full hand, the push the arm feels with friction in the guide
  stop       the full, moving arm (Pinocchio) with the spring's torque following the angle, against the same with it held at the stop pose's value
PYTHONPATH=robotnode/src:linkmsg/src python tools/spring_model.py  ->  docs/design-validation/spring_model.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402
OUT = Path(__file__).resolve().parents[1] / "docs/design-validation"


def law(th, k, a, L, s0=0.0):
    s = np.sqrt(a * a + L * L - 2 * a * L * np.cos(th))
    return k * (1 - s0 / s) * a * L * np.sin(th), s


def tendon():
    import mujoco as mj
    k, a, L, s0 = 4000.0, .05, .08, .03
    m = mj.MjModel.from_xml_string(f"""<mujoco><worldbody><site name="A" pos="0 0 {a}"/><body><joint name="j" axis="0 1 0"/><geom type="sphere" size=".01" mass="1"/><site name="B" pos="0 0 {L}"/></body></worldbody>
      <tendon><spatial stiffness="{k}" springlength="{s0}"><site site="A"/><site site="B"/></spatial></tendon></mujoco>""")
    d, e = mj.MjData(m), []
    for th in np.linspace(-2, 2, 81):
        d.qpos[0] = th
        mj.mj_forward(m, d)
        e.append(d.qfrc_passive[0] + law(th, k, a, L, s0)[0])               # the spring pulls back to the top: -tau along the angle
    return float(np.abs(e).max())


def real(K=10.8):
    from scipy.optimize import least_squares
    th, R = np.radians(np.linspace(-90, 90, 181)), []
    for s0 in (0, .02, .04, .06):
        best = None
        for a0, L0 in ((.04, .06), (.06, .1), (.05, .15)):
            f = lambda x: law(th, x[0] * 1e4, x[1], x[2], s0)[0] - K * np.sin(th)  # noqa: E731
            q = least_squares(f, [.5, a0, L0], bounds=([.01, .02, .03], [20, .08, .16]))
            if best is None or q.cost < best.cost:
                best = q
        k, a, L = best.x * [1e4, 1, 1]
        t, s = law(th, k, a, L, s0)
        U = .5 * k * (s.max() - s0) ** 2
        R.append(dict(free_mm=1e3 * s0, k_n_m=k, a_mm=1e3 * a, L_mm=1e3 * L, left_nm=float(np.abs(t - K * np.sin(th)).max()), force_n=float(k * (s.max() - s0)), length_mm=[1e3 * s.min(), 1e3 * s.max()], energy_j=float(U), steel_kg=float(U / (600e6 ** 2 / (4 * 79e9) / 7850))))
    # a spring that is simply bought and hooked in: the same k, a, L as the ideal one
    i = R[0]
    for s0 in (.005, .01, .02):
        t, _ = law(th, i["k_n_m"], i["a_mm"] / 1e3, i["L_mm"] / 1e3, s0)
        R.append(dict(free_mm=1e3 * s0, same_as_ideal=True, left_nm=float(np.abs(t - K * np.sin(th)).max())))
    return R


def two_links(W1=8.0, W2=7.3, l1=.236, h=.10, b12=.06, b13=.12, c=.05):
    """W1 = (m1 c1 + m2 l1) g, W2 = m2 g c2 (N m). Energy over all poses, springs of zero free length."""
    k13 = W2 / (b13 * h)
    k12 = (W1 - l1 * k13 * h) / (b12 * h)
    k23 = k13 * b13 * l1 / c ** 2
    rng = np.random.default_rng(0)
    A, B = rng.uniform(-np.pi, np.pi, 2000), rng.uniform(-np.pi, np.pi, 2000)
    u = lambda t: np.c_[np.sin(t), np.cos(t)]  # noqa: E731
    u1, u2, z = u(A), u(B), np.array([0, 1.0])
    g = W1 * u1[:, 1] + W2 * u2[:, 1]
    U = .5 * k12 * ((b12 * u1 - h * z) ** 2).sum(1) + .5 * k13 * ((l1 * u1 + b13 * u2 - h * z) ** 2).sum(1) + .5 * k23 * ((c * u2 - c * u1) ** 2).sum(1)
    return dict(k12=k12, k13=k13, k23=k23, h_mm=1e3 * h, b12_mm=1e3 * b12, b13_mm=1e3 * b13, c_mm=1e3 * c, weight_energy_swing_j=float(np.ptp(g)), left_j=float(np.ptp(g + U)), elbow_spring_nm=float(k23 * c * c), elbow_weight_nm=W2)


def size(a):
    import contact_design as cd
    import design_direct as dd
    import design_optimize as do
    import extension_estimates as ee
    from robotnode import drive_arch as da
    from robotnode.design_tests import even_poses
    f, ground = a
    d = dd.REBOT | (dict(elbow_at="shoulder") if ground else {})
    kin, v = cd.model(d), do.drives(d)
    if ground:
        kin = ee.AtMotors(kin)
    s = ee.Sprung(kin, 1, 0)
    s.c = [f * s.c[0]]
    rated, pk, jr = (np.array([x[k] for x in v], float) for k in ("rated", "peak", "jref"))
    z, up, H, E, F, own = np.zeros(6), np.array([0, 0, 1.0]), [], [], [], []
    for q in even_poses(kin, 2500, 3):
        t = kin.tip_pose(q)[0]
        if .3 <= np.hypot(t[0], t[1]) <= .65:
            g, J = s.inverse_dynamics(q, z, z), kin.jacobian(q)
            H.append(da.dyn_payload(s, q, jr, up, 0.0, rated))
            E.append(g[1]), F.append(g[1] + 2 * 9.81 * J[2, 1])
    raw, E, F = (np.array(H), np.array(E), np.array(F)), np.abs(E), np.abs(F)
    return dict(raw=raw, K=f * s.amp, base_side=ground, hours_p50=float(np.median(H)), hours_p10=float(np.percentile(H, 10)), empty_worst=float(np.max(E)), full_worst=float(np.max(F)), full_rms=float(np.sqrt(np.mean(np.square(F)))), empty_rms=float(np.sqrt(np.mean(np.square(E)))))


def feel(rub):
    import contact_design as cd
    import design_direct as dd
    import design_optimize as do
    from robotnode import drive_arch as da
    from robotnode.design_tests import design_metrics
    kin, v = cd.model(dd.REBOT), do.drives(dd.REBOT)
    c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    r = design_metrics(kin, c("jref"), c("peak"), c("rated"), da.backdrive_torque(c("fr"), c("N"), c("eta"), .02) + rub * np.eye(6)[1])
    return rub, r["push_easy_n"], r["push_hard_n"]


def stops(n=60):
    import contact_design as cd
    import design_direct as dd
    import design_optimize as do
    import extension_estimates as ee
    import stop_minimal as sm
    from robotnode import codesign as cm
    from robotnode.design_tests import add_mass, even_poses
    kin, v = cd.model(dd.REBOT), do.drives(dd.REBOT)
    free = ee.Sprung(kin, 1, 0)
    pk, jr = (np.array([x[k] for x in v], float) for k in ("peak", "jref"))
    tip = kin.model.frames[kin.tip].placement.translation
    add_mass(kin, 5, 2.0, tip)                                              # the load in the model
    c, z, h, D = free.c[0], np.zeros(6), 2.5e-4, []
    spring = lambda q: float(np.array([np.sin(q[1]), np.cos(q[1])]) @ c)  # noqa: E731
    Q = [q for q in even_poses(kin, 400, 9) if .3 <= np.hypot(*kin.tip_pose(q)[0][:2]) <= .65][:n]
    S = cm.Stops(kin, np.array(Q), jr, sm.KP, sm.KD, pk)
    for i in np.random.default_rng(1).permutation(len(S.of))[:n]:
        q0, w = Q[S.of[i]], []
        for moving in (True, False):
            q, dq, far, since, p0 = q0.copy(), S.V[i].copy(), 0.0, 0.0, kin.tip_pose(q0)[0]
            while since < .05 and far < .8:
                ts = np.eye(6)[1] * spring(q if moving else q0)
                g = kin.inverse_dynamics(q, z, z)
                u = np.clip(sm.KP * (q0 - q) - sm.KD * dq + g - np.eye(6)[1] * spring(q), -pk, pk)
                if not moving:
                    u = np.clip(sm.KP * (q0 - q) - sm.KD * dq + g - ts, -pk, pk)
                dq = dq + h * np.linalg.solve(kin.mass_matrix(q) + np.diag(jr), u + ts - kin.inverse_dynamics(q, dq, z))
                q = q + h * dq
                d = float(np.linalg.norm(kin.tip_pose(q)[0] - p0))
                far, since = (d, 0.0) if d > far + 1e-7 else (far, since + h)
            w.append(far)
        D.append((w[0], w[1]))
    return np.array(D)


def main(REC):
    out = dict(tendon_worst_nm=tendon(), real=real(), two_links=two_links())
    print("law against MuJoCo's tendon: at most", f"{out['tendon_worst_nm']:.1e}", "N m apart")
    for r in out["real"]:
        print({k: np.round(v, 3).tolist() if not isinstance(v, bool) else v for k, v in r.items()})
    print("two links", {k: round(v, 3) for k, v in out["two_links"].items()})
    with ProcessPoolExecutor(12) as ex:
        A = ex.map(size, [(f, g) for g in (False, True) for f in (0, .5, .75, 1, 1.25, 1.5, 2)])
        B = ex.map(feel, (0, .25, .5, 1, 2, 3))
        C = ex.submit(stops)
        out["size"], out["feel"], W = list(A), list(B), C.result()
    out["stop_pct"] = np.percentile(100 * (W[:, 1] / W[:, 0] - 1), [0, 10, 50, 90, 100]).tolist()
    Z, raw = out["size"], [q.pop("raw") for q in out["size"]]
    name = [f"{'base side' if q['base_side'] else 'reBot RS'}, spring {q['K']:.1f} N m" for q in Z]
    n = [len(w[0]) for w in raw]
    REC.table("hold", dict(design=np.repeat(name, n), base_side=np.repeat([int(q["base_side"]) for q in Z], n), spring_nm=np.repeat([q["K"] for q in Z], n), hours_kg=np.concatenate([w[0] for w in raw]), empty_nm=np.concatenate([w[1] for w in raw]), full_nm=np.concatenate([w[2] for w in raw])),
              units=dict(spring_nm="N m", hours_kg="kg", empty_nm="N m", full_nm="N m"), about=dict(design="motor place and spring", base_side="1: the elbow's motor on the base side", spring_nm="largest torque of the shoulder spring", hours_kg="load held still at the continuous torque", empty_nm="holding torque of the shoulder motor, empty hand", full_nm="holding torque of the shoulder motor, 2 kg"), note="One row a pose in the work zone.")
    REC.table("stops", dict(stop=np.arange(len(W)), following_mm=1e3 * W[:, 0], constant_mm=1e3 * W[:, 1], error_pct=100 * (W[:, 1] / W[:, 0] - 1)), units=dict(following_mm="mm", constant_mm="mm", error_pct="%"), about=dict(stop="number", following_mm="stop, the spring's torque follows the angle", constant_mm="stop, the spring's torque held at its first value", error_pct="error of the simplification"))
    REC.table("feel", dict(friction_nm=np.array([f[0] for f in out["feel"]], float), easy_n=np.array([f[1] for f in out["feel"]]), hard_n=np.array([f[2] for f in out["feel"]])), units=dict(friction_nm="N m", easy_n="N", hard_n="N"), about=dict(friction_nm="friction in the spring's guide", easy_n="smallest push felt, easy direction", hard_n="smallest push felt, hard direction"))
    f = name[0]
    REC.metric("rms_full", "hold", "full_nm", "rms", by="design", unit="N m", label="Shoulder motor holding 2 kg, RMS torque", better="lower", reference=f), REC.metric("rms_empty", "hold", "empty_nm", "rms", by="design", unit="N m", label="Shoulder motor, empty hand, RMS torque", better="lower", reference=f)
    REC.metric("hours", "hold", "hours_kg", "median", by="design", unit="kg", label="Load held for hours, typical pose", better="higher", reference=f), REC.metric("simplification", "stops", "error_pct", "median", unit="%", label="Stop: error of a constant spring torque, typical")
    REC.chart("bars", metric="rms_full", title="Shoulder motor holding 2 kg, RMS torque"), REC.chart("line", "feel", x="friction_nm", y="hard_n", title="Friction in the spring's guide hides a push"), REC.chart("curve", "hold", y="full_nm", by="design", title="Holding torque with 2 kg over all poses", only=(name[0], name[3], name[7], name[10]))
    REC.finding("Ideal springs; the friction is an input here, not a result. Heat grows with the square of the RMS torque.")
    for r in out["size"]:
        print({k: v if isinstance(v, bool) else round(v, 2) for k, v in r.items()})
    print("friction in the guide (N m), push felt easy and hard (N):", np.round(out["feel"], 2).tolist())
    print("stop with the spring's torque held against following, %:", np.round(out["stop_pct"], 2))
    (OUT / "spring_model.json").write_text(json.dumps(out, indent=1, default=float), newline="\n")


if __name__ == "__main__":
    import design_optimize as do_
    from robotnode import actuator_library as lib_
    with exprec.run("shoulder-spring", question="How strong should a balancing spring at the shoulder be, and how much friction may it have?", inputs=[do_.BASE, lib_.FILE],
                    settings=dict(spring_factors=[0, .5, .75, 1, 1.25, 1.5, 2], poses=2500, pose_seed=3, zone_m=[.3, .65], load_kg=2.0, friction_nm=[0, .25, .5, 1, 2, 3], stops=60, stop_seed=1, step_s=2.5e-4)) as REC_:
        main(REC_)
