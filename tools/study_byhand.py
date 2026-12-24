"""One place and one item of case 1 through the arm as sold and set A, at the shoulder, by hand and by the program. The place: the outer place, stopped by the shoulder, whose load on the arm as sold is nearest to the value of nine of ten places.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_byhand.py --job tools/study_job_bench.yaml"""
import numpy as np
import study_case as ca
import study_core as sc
import study_dir as sd
import study_reach as sr

import exprec

G, Z6 = sc.G0, sc.Z6
if __name__ == "__main__":
    with exprec.run("study-byhand", question="Can one item be followed through set A by hand?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB)) as x:
        Q = sd.posed({})
        _, _, r, z, d = sr.tasks(sd.BASE)
        S, A = sc.Arm({}), sc.Arm(sd.ARMS["set A"], Q)
        lim = sc.SHARE * S.peak
        L, j = sc.load(*sc.load_terms(S, np.where((r >= sc.OUT)[:, None], Q, np.nan), 2.0), lim)
        i = int(np.nanargmin(np.where(j == 2, np.abs(L - sc.pct(L, 10)), np.nan)))
        q = Q[i]
        J = S.kin.jacobian(q)
        s = np.sign(J[2, 1])
        lever = abs(J[2, 1])
        own = s * S.kin.inverse_dynamics(q, Z6, Z6)[1]
        spring = own - s * A.kin.k.inverse_dynamics(q, Z6, Z6)[1]                          # set A's wrist motor 4 is heavier: a small change of the own weight
        ownA = s * A.kin.k.inverse_dynamics(q, Z6, Z6)[1]
        netA = s * A.kin.inverse_dynamics(q, Z6, Z6)[1]
        T0, C = sc.load_terms(S, Q[[i]], 2.0)
        k = int(np.argmax(s * T0[0, :, 1]))
        acc0, per = s * T0[0, k, 1] - own, s * C[0, k, 1]                                  # start upwards: the arm's own part and the part of each kg
        TA, CA = sc.load_terms(A, Q[[i]], 2.0)
        print("place", i, "radius %.2f m, height %.2f m over the table, %s, angles %s" % (r[i], z[i], d[i], np.degrees(q).round(0).tolist()))
        rows = []

        def say(what, eq, hand, prog, unit):
            rows.append(dict(quantity=what, sum=eq, hand=float(hand), program=float(prog), unit=unit))
            print("%-58s %-52s hand %7.2f  program %7.2f %s" % (what, eq, hand, prog, unit))

        R = lambda v, n=1: float(round(float(v), n))  # noqa: E731
        o, a, l, sp = R(own), R(acc0), R(lever, 2), R(ownA - netA)
        oA = R(ownA)
        say("own weight of the arm", "", o, own, "N m")
        three = R(3 * 9.81 * l)
        say("item 2 kg and gripper 1 kg", f"3 x 9.81 x {l}", three, 3 * G * lever, "N m")
        ac = R(3 * 2 * l + a)
        say("start upwards with 2 m/s2: 3 kg and the arm", f"3 x 2 x {l} + {a}", ac, 3 * (per - G * lever) + acc0, "N m")
        tot = R(o + three + ac)
        say("as sold: together", f"{o} + {three} + {ac}", tot, s * T0[0, k, 1] + 3 * per, "N m")
        say("allowed", "0.85 x 36", 30.6, lim[1], "N m")
        kA = int(np.argmax(s * TA[0, :, 1]))
        fr = R(A.sfr[1])
        totA = R(oA - sp + three + ac + fr)
        say("set A: the spring carries", "", sp, ownA - netA, "N m")
        say("set A: left for the motor, with 0.5 N m spring friction", f"{oA} - {sp} + {three} + {ac} + {fr}", totA, s * TA[0, kA, 1] + 3 * s * CA[0, kA, 1] + A.sfr[1], "N m")
        # heat at the shoulder: 5 s of work in this place (2.5 s with the 0.8 kg item, 2.5 s without), 10 s waiting; gripper always in the hand. By hand without acceleration and friction.
        P = sd.cool_poses({})
        for n, arm, ow, spr in (("as sold", S, o, 0.0), ("set A", A, oA, sp)):
            base = R(ow - spr + 9.81 * l)
            item = R(.8 * 9.81 * l)
            st = lambda m: s * (arm.kin.inverse_dynamics(q, Z6, Z6) + (1 + m) * G * arm.kin.jacobian(q)[2])[1]  # noqa: E731
            w5 = np.sqrt(((base + item) ** 2 + base ** 2) / 2)
            say(f"{n}: effective torque while working", f"root((({base} + {item})^2 + {base}^2) / 2)", R(w5), np.sqrt((st(.8) ** 2 + st(0) ** 2) / 2), "N m")
            qc = ca.cool(arm, P)[0]
            tc = abs((arm.kin.inverse_dynamics(qc, Z6, Z6) + G * arm.kin.jacobian(qc)[2])[1])
            say(f"{n}: torque in the cool pose", "", R(tc), tc, "N m")
            say(f"{n}: 15 s, waiting where it stopped", f"root((5 x {R(w5)}^2 + 10 x {base}^2) / 15)", R(np.sqrt((5 * R(w5) ** 2 + 10 * base ** 2) / 15)), np.sqrt((2.5 * st(.8) ** 2 + 12.5 * st(0) ** 2) / 15), "N m")
            say(f"{n}: 15 s, waiting in the cool pose", f"root((5 x {R(w5)}^2 + 10 x {R(tc)}^2) / 15)", R(np.sqrt((5 * R(w5) ** 2 + 10 * R(tc) ** 2) / 15)), np.sqrt((2.5 * st(.8) ** 2 + 2.5 * st(0) ** 2 + 10 * tc ** 2) / 15), "N m")
        m1, m2, _ = ca.items()
        for n, arm in (("as sold", S), ("set A", A)):
            e = [ca.heat(ca.energies(arm, Q, [(i, i, 1.0)], P, mom=(m1, m2), stay=v), arm.rated, 2)[4][0] for v in (True, False)]
            print("full program, both places at this distance and height, turn 57 deg, 15 s,", n, ": use of the rated torque, motors 1-6, at the place", (100 * e[0]).round(0).tolist(), "cool pose", (100 * e[1]).round(0).tolist())
            rows += [dict(quantity=f"{n}: full program, hottest motor (number {int(v.argmax()) + 1}), {w}", sum="with acceleration, friction and drawn items", hand=np.nan, program=100 * float(v.max()), unit="% of rated") for w, v in zip(("waiting at the place", "cool pose"), e)]
            print("   load of this place: %.2f kg, motor %d" % tuple(v[0] for v in sc.load(*sc.load_terms(arm, Q[[i]], 2.0), sc.SHARE * arm.peak - arm.sfr)))
        # single parts of the torque of one place, for the figure: all six motors
        t = dict(motor=np.arange(1, 7), weight=S.kin.inverse_dynamics(q, Z6, Z6) * np.sign(J[2] + 1e-12), load=3 * G * np.abs(J[2]), allowed=lim)
        t["accel"] = (T0[0, k] + 3 * C[0, k]) * np.sign(J[2] + 1e-12) - t["weight"] - t["load"]
        x.table("parts", t, about=dict(motor="motor", weight="own weight of the arm, N m", load="3 kg at the tool, N m", accel="start upwards with 2 m/s2, N m", allowed="85 % of the peak torque, N m"))
        print({k_: np.round(v, 1).tolist() for k_, v in t.items()})
        x.table("byhand", {k_: np.array([q_[k_] for q_ in rows]) for k_ in rows[0]}, about=dict(quantity="what", sum="calculation by hand", hand="by hand, rounded", program="tools/study_core.py", unit="unit"))
