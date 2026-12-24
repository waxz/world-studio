"""S4: one pose, all numbers by hand (rounded inputs, school formulas), each beside the program (tools/study_core.py) and MuJoCo.
Case: the job task limited by the shoulder whose load is nearest to the 2.36 kg of 90 % of the outer tasks. The arm turns in the shoulder only (joint 2), 2 kg in the hand.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_example.py"""
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np
import study_core as sc
import study_mujoco as mu

import exprec

G = 9.81
R = lambda v, n: float(round(float(v), n))  # noqa: E731
rows = []


def line(step, what, eq, hand, prog, muj, unit, note=""):
    rows.append(dict(step=step, quantity=what, sum=eq, hand=float(hand), program=float(prog), mujoco=float(muj), unit=unit, note=note))
    d = lambda a: "%+.1f %%" % (100 * (hand / a - 1)) if np.isfinite(a) and a else "-"  # noqa: E731
    print("%-3s %-46s %-64s hand %8.3f  program %8.3f (%s)  MuJoCo %8.3f (%s) %s %s" % (step, what, eq, hand, prog, d(prog), muj, d(muj), unit, note))


if __name__ == "__main__":
    with exprec.run("study-example", question="Can one pose be calculated by hand, and do program and MuJoCo agree?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(load=sc.LOAD, accel=2.0, speed=1.0)) as x:
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
        arm, T = sc.Arm({}), sc.job_tasks()
        r = np.array([t[2] for t in T])
        lim = sc.SHARE * arm.peak
        m, j = sc.load(*sc.load_terms(arm, np.where((r >= sc.OUT)[:, None], Q, np.nan), 2.0), lim)
        i = int(np.nanargmin(np.where(j == 2, np.abs(m - 2.36), np.nan)))
        q = Q[i]
        print("task", i, "radius %.3f height %.3f" % (T[i][2], T[i][3]), T[i][4], "angles deg", np.degrees(q).round(1), "load %.3f kg, motor %d" % (m[i], j[i]))
        # the drawing: masses and places of the bodies, from the model, rounded to 1 g and 1 mm
        M0, ML = mu.model(arm), mu.model(arm, 2.0)
        md, d, a, tip = M0
        d.qpos[a] = q
        mj.mj_forward(md, d)
        s2, s4 = d.xanchor[md.joint("joint2").id].copy(), d.xanchor[md.joint("joint4").id].copy()
        ax = d.xaxis[md.joint("joint2").id].copy()
        ax4 = d.xaxis[md.joint("joint4").id].copy()
        u = np.cross(ax, [0, 0, 1])                                                        # level and square to the shoulder's axis, towards the tool
        u *= np.sign(u @ (d.xpos[tip] - s2)) / np.linalg.norm(u)
        parts = []
        for b in range(1, md.nbody):
            n = md.body(b).name
            if md.body_mass[b] > 1e-9 and n not in ("base_link", "link1", "world"):
                parts.append([n, R(md.body_mass[b], 3), R(u @ (d.xipos[b] - s2), 3), R(d.xipos[b][2] - s2[2], 3), R(u @ (d.xipos[b] - s4), 3)])
        X, Z = R(u @ (d.xpos[tip] - s2), 3), R((d.xpos[tip] - s2)[2], 3)
        X4 = R(u @ (d.xpos[tip] - s4), 3)
        print("shoulder at", s2.round(3), "axis", ax.round(3), "| joint 4 at", s4.round(3), "axis", ax4.round(3), "| tool from the shoulder x %.3f z %.3f, from joint 4 x %.3f" % (X, Z, X4))
        for p in parts:
            print("  %-14s %.3f kg  x %+.3f  z %+.3f m from the shoulder, x %+.3f from joint 4   torque %.3f N m" % (*p, p[1] * G * p[2]))
        x.table("parts", dict(part=np.array([p[0] for p in parts]), mass_kg=np.array([p[1] for p in parts]), x_m=np.array([p[2] for p in parts]), z_m=np.array([p[3] for p in parts]), x4_m=np.array([p[4] for p in parts])), units=dict(mass_kg="kg", x_m="m", z_m="m", x4_m="m"), about=dict(part="body", x_m="level distance from the shoulder", z_m="height over the shoulder", x4_m="level distance from joint 4"))
        g, Z6 = arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6), sc.Z6
        J = arm.kin.jacobian(q)
        s = np.sign(J[2, 1])                                                               # turning sense of joint 2 that lifts the tool
        s_4 = np.sign(J[2, 3])
        wrist = [p for p in parts if p[0] not in ("link2", "link3")]
        own = R(sum(p[1] * G * p[2] for p in parts), 2)
        own4 = R(sum(p[1] * G * p[4] for p in wrist), 2)
        gm = mu.inverse(M0, q, Z6, Z6)
        line("1", "own weight at the shoulder", " + ".join("%.3f x 9.81 x %.3f" % (p[1], p[2]) for p in parts if abs(p[2]) > .0005), own, s * g[1], s * gm[1], "N m")
        L = R(2 * G * X, 2)
        line("2", "2 kg in the hand, at the shoulder", f"2 x 9.81 x {X}", L, s * 2 * G * J[2, 1], s * (mu.inverse(ML, q, Z6, Z6) - gm)[1], "N m")
        I = R(sum(p[1] * (p[2] ** 2 + p[3] ** 2) for p in parts), 3)
        IL, N, jm = R(2 * (X * X + Z * Z), 3), arm.N[1], 1.4815e-4
        rot = R(jm * N ** 2, 4)
        e2 = np.eye(6)[1]
        fs = np.zeros((md.nv, md.nv))
        mj.mj_fullM(md, d, fs)
        Mm = fs[np.ix_(a, a)]
        MM = arm.kin.mass_matrix(q)
        line("3a", "moment of inertia of the arm about the shoulder", "sum of m x (x^2 + z^2)", I, MM[1, 1], Mm[1, 1], "kg m2", "the hand leaves out each part's own inertia")
        line("3b", "of the load", f"2 x ({X}^2 + {Z}^2)", IL, 2 * J[:3, 1] @ J[:3, 1], 2 * J[:3, 1] @ J[:3, 1], "kg m2")
        line("3c", "of the rotor at the joint", f"1.4815e-4 x {N:.0f}^2", rot, arm.jref[1], arm.jref[1], "kg m2")
        al = R(2.0 / X, 2)
        dd = s * al * e2
        full = lambda mass: s * mu.motor_torque(arm, mu.model(arm, mass) if mass else M0, q, Z6, dd)[1]  # noqa: E731
        Tp = lambda mass: s * (g + (MM + np.diag(arm.jref) + mass * J[:3].T @ J[:3]) @ dd + mass * G * J[2])[1]  # noqa: E731
        ac = R((I + IL + rot) * al, 2)
        line("3d", "starting upwards with 2 m/s2 at the tool", f"({I} + {IL} + {rot}) x 2 / {X}", ac, Tp(2.0) - s * (g[1] + 2 * G * J[2, 1]), full(2.0) - s * mu.inverse(ML, q, Z6, Z6)[1], "N m")
        tot = R(own + L + ac, 2)
        line("4", "all together", f"{own} + {L} + {ac}", tot, Tp(2.0), full(2.0), "N m", f"rated 11, peak 36, 85 % = 30.6")
        kg = R(G * X + al * IL / 2, 3)
        own_a = R(own + (I + rot) * al, 2)
        hand = R((30.6 - own_a) / kg, 2)
        f = lambda F: (30.6 - F(0)) / (F(1.0) - F(0))  # noqa: E731
        line("5", "largest load that the shoulder lifts", f"(30.6 - {own_a}) / {kg}", hand, f(Tp), f(full), "kg", f"the tables' value for this task: {m[i]:.2f} kg (all joints accelerate together)")
        # joint 4, held still
        L4 = R(2 * G * X4, 2)
        line("6a", "joint 4, held still with 2 kg", f"{own4} + 2 x 9.81 x {X4}", own4 + L4, s_4 * (g[3] + 2 * G * J[2, 3]), s_4 * mu.inverse(ML, q, Z6, Z6)[3], "N m", "rated 5, 85 % of the peak 11.9")
        line("6b", "largest load that joint 4 holds still at 85 %", f"(11.9 - {own4}) / (9.81 x {X4})", R((11.9 - own4) / (G * X4), 2), (11.9 - s_4 * g[3]) / (s_4 * G * J[2, 3]), (11.9 - s_4 * gm[3]) / (s_4 * (mu.inverse(mu.model(arm, 1.0), q, Z6, Z6) - gm)[3]), "kg", "in motion less: the next limit after the shoulder")
        need = R(tot / .85, 1)
        fit = sorted((sc.PRICE[k], k) for k in sc.IDS if sc.MOTORS[k]["peak_torque"] >= need)
        print("7   motor: peak needed %.1f / 0.85 = %.1f N m; motors with it:" % (tot, need), [(k, p, sc.MOTORS[k]["peak_torque"], sc.MOTORS[k]["rated_torque"]) for p, k in fit])
        p = sc.lib.preset("robstride_rs06", 13.5, None)
        line("8a", "reduction 9 -> 13.5: peak torque", "36 x 13.5 / 9 x 0.9", R(36 * 1.5 * .9, 1), p["peak_torque"], np.nan, "N m")
        line("8b", "reduction 9 -> 13.5: rotor inertia at the joint", "1.4815e-4 x 13.5^2", R(1.4815e-4 * 13.5 ** 2, 4), p["armature"], np.nan, "kg m2")
        n2 = R(1 / X * 60 / (2 * np.pi), 1)
        line("8c", "speed of the shoulder for 1 m/s downwards", f"1 / {X} x 60 / 6.283", n2, 1 / abs(J[2, 1]) * 60 / 2 / np.pi, 1 / abs(J[2, 1]) * 60 / 2 / np.pi, "rpm", "rated 100 at N 9, 66.7 at N 13.5")
        # heat: half of a cycle holding 2 kg, half empty
        h = R(np.sqrt((2.5 * (own + L) ** 2 + 2.5 * own ** 2) / 5), 2)
        w = lambda a_, b_: float(np.sqrt((a_ ** 2 + b_ ** 2) / 2))  # noqa: E731
        line("9a", "effective torque: 2.5 s with 2 kg, 2.5 s empty", f"root((({own + L:.2f})^2 + {own}^2) / 2)", h, w(g[1] + 2 * G * J[2, 1], g[1]), w(mu.inverse(ML, q, Z6, Z6)[1], gm[1]), "N m", "rated 11: it gets too warm")
        k1 = R(G * X, 3)                                                                   # (own + m k1)^2 + own^2 = 2 x 121
        lh = R((np.sqrt(2 * 121 - own ** 2) - own) / k1, 2) if 2 * 121 > 2 * own ** 2 else 0.0
        c = dict(weight=np.array([g, g]), load=np.array([J[2] * G] * 2), accel=np.zeros((2, 6)), friction=np.zeros((2, 6)), load_accel=np.zeros((2, 6)), on=np.array([[1.], [0.]]), t=np.array([.5, .5]))
        only = np.where(np.arange(6) == 1, arm.rated, 1e9)
        k_ = mu.inverse(mu.model(arm, 1.0), q, Z6, Z6)[1] - gm[1]
        line("9b", "load that this can go on with for ever", f"(root(2 x 11^2 - {own}^2) - {own}) / {k1}", lh, sc.cycle_load(c, only)[0], max(0.0, (np.sqrt(2 * 121 - gm[1] ** 2) - abs(gm[1])) / abs(k_)), "kg", "0: the arm's own weight alone is over the rated torque")
        nr = R(11 * 1.5 * .9, 2)
        line("9c", "the same with reduction 13.5 (rated 14.85)", f"(root(2 x {nr}^2 - {own}^2) - {own}) / {k1}", R((np.sqrt(2 * nr ** 2 - own ** 2) - own) / k1, 2), sc.cycle_load(c, np.where(np.arange(6) == 1, p["rated_torque"], 1e9))[0], (np.sqrt(2 * p["rated_torque"] ** 2 - gm[1] ** 2) - abs(gm[1])) / abs(k_), "kg")
        # stop: 1 m/s downwards at the tool, the shoulder brakes with 85 % of the peak
        om, It = 1 / X, I + IL + rot
        dec = (30.6 - own - L) / It
        way = R(1e3 * om ** 2 / (2 * dec) * np.hypot(X, Z), 0)
        A = dict(M=(MM + np.diag(arm.jref) + 2 * J[:3].T @ J[:3])[None], g=(g + 2 * G * J[2])[None])
        dp = (30.6 - s * A["g"][0][1]) / A["M"][0][1, 1]
        v = 1 / abs(J[2, 1])
        # MuJoCo: the other joints blocked, constant torque at the shoulder until it stands
        m_, d_, a_, t_ = mu.model(arm, 2.0, lock=(1, 3, 4, 5, 6))
        m_.dof_armature[a_[1]] = arm.jref[1]
        d_.qpos[a_], d_.qvel[a_] = q, -s * v * e2
        mj.mj_forward(m_, d_)
        p0, path, last = d_.xpos[t_].copy(), 0.0, d_.xpos[t_].copy()
        n = 0
        while s * d_.qvel[a_[1]] < 0 and n < 10000:
            d_.qfrc_applied[a_] = d_.qfrc_bias[a_]                                        # the blocked joints carry their weight
            d_.qfrc_applied[a_[1]] = s * 30.6
            mj.mj_step(m_, d_)
            path += np.linalg.norm(d_.xpos[t_] - last)
            last = d_.xpos[t_].copy()
            n += 1
        line("10a", "shortest stop from 1 m/s down, shoulder only", f"(1/{X})^2 x ({I}+{IL}+{rot}) / 2 / (30.6 - {own + L:.2f}) x {np.hypot(X, Z):.3f} m", way, 1e3 * v ** 2 / (2 * dp) * np.linalg.norm(J[:3, 1]), 1e3 * path, "mm", "way along the arc")
        S = sc.rc.starts(arm, sc.as_tasks(T), np.where((np.arange(len(Q)) == i)[:, None], Q, np.nan))
        W = sc.rc.stop(S, arm.K, arm.D, lim)
        b = sc.rc.brake(S, lim)
        k = int(np.argmax(W))
        line("10b", "stop with the position controller, worst direction", "not by hand", np.nan, W[k], mu.stop(arm, ML, q, S["V"][k], lim, 2.0), "mm", f"direction {S['key'][k] % 10}, best brake of this start {b[k]:.0f} mm")
        # stretch of a belt or a bar
        for nm, EA, L_, r_, tq, lev in (("belt to the elbow", 287775, .213, .030, 34.2, .56), ("belt to joint 4", 287775, .228, .020, 11.9, .29)):
            kk = 2 * EA / L_ * r_ ** 2
            print("11  %-18s k = 2 x %d / %.3f x %.3f^2 = %.0f N m/rad; at %.1f N m %.2f deg, %.1f mm at the tool (lever %.2f m); pull %.0f N" % (nm, EA, L_, r_, kk, tq, np.degrees(tq / kk), 1e3 * tq / kk * lev, lev, tq / r_))
        x.table("example", {k: np.array([r_[k] for r_ in rows]) for k in rows[0]}, about=dict(step="step", quantity="what", sum="the calculation by hand", hand="by hand, rounded inputs", program="tools/study_core.py", mujoco="MuJoCo", unit="unit", note="note"))
        x.finding("Masses and places are read from the model (the drawing); the hand calculation is independent only in its formulas.")
