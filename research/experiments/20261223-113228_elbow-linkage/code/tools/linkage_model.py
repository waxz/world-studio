"""An elbow driven from the base side by a four-bar linkage: the reduced model of research/arm-codesign/ and what it leaves out.
  A the shoulder axis with the crank a (the elbow motor, standing on the base side), B the elbow axis with the follower b on the forearm, L the upper arm, c the coupler.
  closure   |B + b e(beta) - a e(alpha)| = c;   ratio R = d beta / d alpha = a sin(alpha - gamma) / (b sin(beta - gamma)), gamma the coupler's direction
  torques   tau_shoulder = u2 + u3,  tau_elbow = u3 / R;   coupler force F = tau_elbow / (b sin mu), mu = beta - gamma
checks (MuJoCo gives mass matrix, weight and Jacobians of the open tree; the loop is closed by its two constraint equations and solved exactly):
  weight and acceleration of a two-link arm with the reBot's lengths and masses, the bars' mass in or left out; 1:1 parallelogram and an unequal four-bar
then for the reBot: coupler force, stiffness, play and length errors over the elbow angle, and the arm's load and stop with losses (tools/extension_estimates.py's way).
PYTHONPATH=robotnode/src:linkmsg/src python tools/linkage_model.py  ->  docs/design-validation/linkage_model.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import exprec  # noqa: E402

L, FORE, OUT = .236, .55, Path(__file__).resolve().parents[1] / "docs/design-validation"


def beta(al, a, b, c, L=L, up=1):
    """The follower's angle for the crank's angle (upper arm along x); nan where the loop cannot close."""
    P = a * np.array([np.cos(al), np.sin(al)])
    d = P - [L, 0]
    D = np.hypot(*d)
    k = (b * b + D * D - c * c) / (2 * b * D)
    return np.nan if abs(k) > 1 else np.arctan2(d[1], d[0]) - up * np.arccos(k)


def ratio(al, be, a, b, L=L):
    P, S = a * np.array([np.cos(al), np.sin(al)]), np.array([L + b * np.cos(be), b * np.sin(be)])
    g = np.arctan2(*(S - P)[::-1])
    return a * np.sin(al - g) / (b * np.sin(be - g)), be - g


def branch(a, b, c, al):
    """The assembly whose follower lies on the crank's side."""
    return min((1, -1), key=lambda u: abs((beta(al, a, b, c, up=u) - al + np.pi) % (2 * np.pi) - np.pi) if np.isfinite(beta(al, a, b, c, up=u)) else 9)


def tree(a, b, c, bars, rotor=.012):
    """upper arm (1.34 kg), forearm with wrist and 2 kg, crank and coupler (bars: kg each); hinges about y seen as x-z plane."""
    X = f"""<mujoco><option gravity="0 0 -9.81"/><worldbody>
    <body name="upper"><joint name="q2" axis="0 -1 0" armature="{rotor}"/><inertial pos=".1 0 0" mass="1.34" diaginertia=".001 .007 .007"/>
      <body name="fore" pos="{L} 0 0"><joint name="be" axis="0 -1 0"/><inertial pos=".33 0 0" mass="4.3" diaginertia=".01 .06 .06"/><site name="S" pos="{b} 0 0"/></body></body>
    <body name="crank"><joint name="ph" axis="0 -1 0" armature="{rotor}"/><inertial pos="{a / 2} 0 0" mass="{bars}" diaginertia="{max(bars * 1e-4, 1e-9)} {max(bars * 1e-4, 1e-9)} {max(bars * 1e-4, 1e-9)}"/>
      <body name="coupler" pos="{a} 0 0"><joint name="co" axis="0 -1 0"/><inertial pos="{c / 2} 0 0" mass="{bars}" diaginertia="{max(bars * c * c / 12, 1e-9)} {max(bars * c * c / 12, 1e-9)} {max(bars * c * c / 12, 1e-9)}"/><site name="P" pos="{c} 0 0"/></body></body>
    </worldbody></mujoco>"""
    m = mj.MjModel.from_xml_string(X)
    return m, mj.MjData(m)


def check(a, b, c, bars, seed=0, n=200):
    """Worst difference (N m; rad/s^2) between the closed loop solved exactly and the reduced model without the bars."""
    rng, (m, d), up = np.random.default_rng(seed), tree(a, b, c, bars), None
    m0, d0 = tree(a, b, c, 1e-9)
    W, A, up = [], [], branch(a, b, c, 1.5)
    for _ in range(n):
        q2, al = rng.uniform(-1.2, 1.5), rng.uniform(.6, 2.4)
        be = beta(al, a, b, c, up=up)
        if not np.isfinite(be):
            continue
        R, mu = ratio(al, be, a, b)
        P, S = a * np.array([np.cos(al), np.sin(al)]), np.array([L + b * np.cos(be), b * np.sin(be)])
        ga = np.arctan2(*(S - P)[::-1])
        # joint coordinates: q2, be (against the upper arm), ph (against the ground), co (against the crank)
        for D, M_ in ((d, m), (d0, m0)):
            D.qpos[:] = [q2, be, q2 + al, ga - al]
            D.qvel[:] = 0
            mj.mj_forward(M_, D)

        def parts(M_, D):
            M = np.zeros((4, 4))
            mj.mj_fullM(M_, M, D.qM) if hasattr(D, "qM") else mj.mj_fullM(M_, D, M)
            Js, Jp = np.zeros((3, 4)), np.zeros((3, 4))
            mj.mj_jacSite(M_, D, Js, None, M_.site("S").id), mj.mj_jacSite(M_, D, Jp, None, M_.site("P").id)
            return M, D.qfrc_bias.copy(), (Js - Jp)[[0, 2]], np.linalg.norm(D.site("S").xpos - D.site("P").xpos)
        M, h, Jc, gap = parts(m, d)
        assert gap < 1e-9, gap
        B = np.zeros((4, 2))
        B[0, 0] = B[2, 1] = 1                                              # motor 2 on q2, motor 3 on the crank
        x = np.linalg.solve(np.c_[B, Jc.T], h)                             # hold still: B u + Jc^T lam = h
        # reduced: q = (q2, be): tau = [u2 + u3, u3 / R]
        M0, h0, _, _ = parts(m0, d0)
        g = h0[:2]
        u3 = R * g[1]
        W.append(np.abs(x[:2] - [g[0] - u3, u3]))
        # acceleration from rest under random torques: exact (at rest no speed terms) and reduced
        u = rng.uniform(-20, 20, 2)
        K = np.block([[M, -Jc.T], [Jc, np.zeros((2, 2))]])
        qa = np.linalg.solve(K, np.r_[B @ u - h, 0, 0])[:2]
        G = np.array([[1, 0], [1, 1 / R]])                                 # motor speeds from (q2', be')
        Mr = M0[:2, :2].copy()
        Mr[0, 0] -= .012
        Mr += G.T @ np.diag([.012, .012]) @ G
        A.append(np.abs(qa - np.linalg.solve(Mr, G.T @ u - g)) / max(np.abs(qa).max(), 1))
    return len(W), np.max(W, 0), 100 * np.max(A), 100 * np.median(A), np.array(W), 100 * np.array(A)


def arm(case):
    """The reBot with the elbow motor on the base side: losses on motor 3, parts' mass, an elbow window (degrees from straight)."""
    import contact_design as cd
    import design_direct as dd
    import design_optimize as do
    import extension_estimates as ee
    import stop_minimal as sm
    from robotnode import codesign as cm
    from robotnode import drive_arch as rd
    from robotnode.design_tests import add_mass
    n, loss, kg, fr, win = case
    d = dd.REBOT | (dict(elbow_at="shoulder") if n != "reBot RS" else {})
    kin, v = cd.model(d), do.drives(d)
    if kg:
        add_mass(kin, 1, kg, [-.118, 0, -.03])
    if win:
        kin.lower[2], kin.upper[2] = np.pi - np.radians(win[1]), np.pi - np.radians(win[0])
    if n != "reBot RS":
        kin = ee.AtMotors(kin)
    c = lambda k: np.array([x[k] for x in v], float)  # noqa: E731
    e = np.array([1, 1, 1 - loss, 1, 1, 1])
    r = cm.codesign_metrics(kin, c("jref"), c("peak") * e, c("rated") * e, rd.backdrive_torque(c("fr") + fr * np.eye(6)[2], c("N"), c("eta"), .02), sm.KP, sm.KD, n=6000, samples=True)
    return n, {k: r["values"][k] for k in ("load_kg", "stop_load_mm", "stop_empty_mm", "reach_m", "push_hard_n")}, r["samples"]


def main(REC):
    out, chk = {}, []
    for n, (a, b, c) in {"parallelogram 40/40": (.04, .04, L), "four-bar 40/50": (.04, .05, L)}.items():
        out[n] = {}
        for bars in (1e-9, .07):
            k, w, am, ad, W, A = check(a, b, c, bars)
            chk.append((f"{n}, bars {1e3 * bars:.0f} g", W, A))
            out[n][f"bars {bars:.2f} kg"] = dict(poses=k, weight_nm=w.tolist(), accel_worst_pct=am, accel_median_pct=ad)
            print(n, f"bars {bars:.2f} kg, {k} poses: holding torque off by at most {w.round(4)} N m, acceleration by {ad:.2f} % (median), {am:.2f} % (worst)")
    T, b, E, A = 34.2, .04, 69e9, 1e-4                                       # N m at the elbow; crank m; aluminium bar 10 x 10 mm
    rows = {}
    for th in (20, 45, 90, 120, 145):                                      # elbow angle from straight; middle of the window (82.5) at mu = 90
        mu = np.radians(90 + th - 82.5)
        s = np.sin(mu)
        k = E * A / L * (b * s) ** 2
        rows[th] = dict(mu_deg=float(np.degrees(mu)), force_n=T / (b * s), k_bar=k, twist_mrad=1e3 * T / k, play_mm=.04e-3 / (b * s) * FORE * 1e3, length_mm=.1e-3 / (b * s) * FORE * 1e3)
        print("elbow", th, {q: round(float(x), 2) for q, x in rows[th].items()})
    out["reBot 40 mm crank"] = rows
    print("buckling load of the bar, N:", round(np.pi ** 2 * E * (.01 ** 4 / 12) / L ** 2))
    al = np.linspace(.4, 2.7, 24)
    for a_, b_ in ((.04, .04), (.04, .05), (.04, .06)):
        u = branch(a_, b_, L, 1.5)
        X = [(np.degrees(x), *[float(z) for z in ratio(x, beta(x, a_, b_, L, up=u), a_, b_)]) for x in al if np.isfinite(beta(x, a_, b_, L, up=u))]
        print("cranks", a_, b_, "crank angle", round(X[0][0]), round(X[-1][0]), "ratio 1/R from", round(min(1 / x[1] for x in X), 2), "to", round(max(1 / x[1] for x in X), 2))
        out[f"cranks {1e3 * a_:.0f}/{1e3 * b_:.0f}"] = X
    C = [("reBot RS", 0, 0, 0, None), ("base side, ideal", 0, 0, 0, None), ("base side, 10 % loss", .10, 0, 0, None), ("base side, 10 % loss, 0.3 kg, 0.3 N m", .10, .3, .3, None), ("the same, elbow 20 to 145 deg", .10, .3, .3, (20, 145)), ("the same, elbow 10 to 150 deg", .10, .3, .3, (10, 150))]
    with ProcessPoolExecutor(6) as ex:
        full = list(ex.map(arm, C))
    R = {n: r for n, r, _ in full}
    REC.table("model", dict(case=np.repeat([c[0] for c in chk], [len(c[2]) for c in chk]), shoulder_nm=np.concatenate([c[1][:, 0] for c in chk]), elbow_nm=np.concatenate([c[1][:, 1] for c in chk]), accel_pct=np.concatenate([c[2].max(1) for c in chk])),
              units=dict(shoulder_nm="N m", elbow_nm="N m", accel_pct="%"), about=dict(case="linkage and mass of its bars", shoulder_nm="error of the shoulder motor's holding torque", elbow_nm="error of the elbow motor's holding torque", accel_pct="error of the acceleration, the larger of shoulder and elbow"), note="The simple model against the exactly closed loop, one row a pose.")
    for t, k in (("poses", "zone"), ("outer", "outer")):
        P = [(n, s, s[k]) for n, _, s in full]
        REC.table(t, dict(arm=np.concatenate([[n] * int(i.sum()) for n, _, i in P]), pose=np.concatenate([np.flatnonzero(i) for _, _, i in P]), r_m=np.concatenate([s["r"][i] for _, s, i in P]), z_m=np.concatenate([s["xyz"][i, 2] for _, s, i in P]), load_kg=np.concatenate([s["load_kg"][i] for _, s, i in P]), stop_2kg_mm=np.concatenate([s["stop_load_mm"][i] for _, s, i in P])),
                  units=dict(r_m="m", z_m="m", load_kg="kg", stop_2kg_mm="mm"), about=dict(arm="motor place and losses", pose="number of the sampled pose", r_m="tool's distance from the base axis", z_m="tool's height", load_kg="largest load moved at 2 m/s2", stop_2kg_mm="stop from 1 m/s with 2 kg"), note="Work zone, 0.3 to 0.65 m." if t == "poses" else "The zone's outer 0.1 m.")
    REC.metric("torque_error", "model", "shoulder_nm", "max", by="case", unit="N m", label="Largest error of the holding torque, shoulder", better="lower"), REC.metric("accel_error", "model", "accel_pct", "median", by="case", unit="%", label="Error of the acceleration, typical", better="lower")
    REC.metric("load", "outer", "load_kg", "p10", by="arm", unit="kg", label="Load in 90 % of the poses, outer zone", better="higher", reference="reBot RS"), REC.metric("stop", "poses", "stop_2kg_mm", "p90", by="arm", unit="mm", label="Stop with 2 kg, 90 % of the poses", better="lower", reference="reBot RS")
    REC.chart("bars", metric="load", title="Load with real losses"), REC.chart("bars", metric="stop", title="Stop with 2 kg, with real losses"), REC.chart("curve", "poses", y="stop_2kg_mm", by="arm", title="Stop over all poses")
    REC.finding("The losses (10 % torque, 0.3 kg, 0.3 N m) are assumed, not measured. The closed loop is checked at rest and at the start of a motion, not over a whole stop.")
    b0 = R["reBot RS"]
    for n, r in R.items():
        print(f"{n:40s}", {k: None if x[0] is None else round(x[0], 2) for k, x in r.items()}, f"load {100 * (r['load_kg'][0] / b0['load_kg'][0] - 1):+.0f} %, stop {100 * (r['stop_load_mm'][0] / b0['stop_load_mm'][0] - 1):+.0f} %")
    out["arm"] = R
    (OUT / "linkage_model.json").write_text(json.dumps(out, indent=1, default=float), newline="\n")


if __name__ == "__main__":
    import design_optimize as do_
    from robotnode import actuator_library as lib_
    with exprec.run("elbow-linkage", question="Is the simple model of a base-side elbow linkage right, and what is left of its gain with losses?", inputs=[do_.BASE, lib_.FILE],
                    settings=dict(cranks_mm=dict(parallelogram=[40, 40], four_bar=[40, 50]), upper_arm_m=L, bars_kg=[0, .07], check_poses=200, check_seed=0, losses=dict(torque=.10, mass_kg=.3, friction_nm=.3), elbow_deg=[[20, 145], [10, 150]], poses=6000, pose_seed=1)) as REC_:
        main(REC_)
