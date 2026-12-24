"""Do the screws and bearings of the reBot B601-RS hold? Loads from the arm's dynamics, screwed flanges by finite elements with contact, friction and preload,
bearings by Hertz contact, and the studio's strength check against known answers. Units N, mm, N m where named."""
import multiprocessing as mp
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "8")
os.environ.setdefault("MKL_NUM_THREADS", "8")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "8")
from pathlib import Path

import numpy as np

import bearing_model as bm
import check_fea_tool as tool
import fea_joint as fj

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "robotnode/src"))
URDF = ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf"
MU, G9 = .15, 9.81                                       # friction between the parts: assumed (dry aluminium 0.1 to 0.2 and more)
YIELD = {"A2-70": 450., "8.8": 640.}
PEAK = [36, 36, 36, 14, 14, 14]
SPEED, ACC = [1, 1, 1, 1.5, 1.5, 1.5], [3, 3, 3, 5, 5, 5]   # rad/s, rad/s2: the project's design file
# where the second bearing sits, seen from the joint's origin along its axis (CAD): motor side assumed 8 mm behind the motor's face
SPAN = {2: (-9., -54.5), 3: (-9., -54.5), 4: (-9.4, -58.8)}
M4 = fj.Flange(22, 26, 7.5, 10, 6.5, 4, 6, 12, 4.2, 7, 6, pins=3)                      # bracket on RS06 (joints 1, 2, 3): sizes from the CAD
M3 = fj.Flange(17.4, 17.4, 5, 3, 6, 3, 6, 13.5, 3.2, 5.5, 5, size=3.)                  # bracket on RS00 (joints 4, 5, 6)


def loads(n=20000, payload=2.):
    import pinocchio as pin
    m = pin.buildModelFromUrdf(str(URDF))
    fr = m.frames[m.getFrameId("gripper_end")]
    m.appendBodyToJoint(fr.parentJoint, pin.Inertia(payload, np.zeros(3), np.zeros((3, 3))), fr.placement)
    d, rng = m.createData(), np.random.default_rng(1)
    out = {}
    for kind in ("rest", "moving"):
        W, T = np.zeros((n, 6, 6)), np.zeros((n, 6))
        for i in range(n):
            q, v, a = rng.uniform(m.lowerPositionLimit, m.upperPositionLimit), np.zeros(m.nv), np.zeros(m.nv)
            q[6:] = 0
            if kind == "moving":
                v[:6], a[:6] = rng.uniform(-1, 1, 6) * SPEED, rng.choice([-1, 1], 6) * ACC
            T[i] = pin.rnea(m, d, q, v, a)[:6]
            W[i] = [d.f[j + 1].vector for j in range(6)]
        can = (np.abs(T) <= PEAK).all(1)                 # movements for which a motor is too weak do not happen
        print(kind, "share of the poses within the motors' peak torque", can.mean())
        out[kind] = W[can], T[can]
    return out


def split_check():
    """the project's bearing_loads against plain statics: two bearings at z1, z2 under known forces"""
    from robotnode.joint_loads import bearing_loads
    rng, worst = np.random.default_rng(2), 0.
    for _ in range(200):
        z = np.sort(rng.uniform(-.05, .05, 2))[::-1]
        if z[0] - z[1] < .01:
            continue
        R = [np.append(rng.normal(size=2) * 100, 0) for _ in z]
        F, M = sum(R), sum(np.cross([0, 0, q], r) for q, r in zip(z, R))
        got = bearing_loads(F, M, [0, 0, 1], z[0] - z[1], (z[0] + z[1]) / 2)
        worst = max(worst, max(abs(g - np.linalg.norm(r)) / 100 for g, r in zip(got, R)))
    return worst


def flange(job):
    """one flange, one load path: rows (case, load N m, ...)"""
    name, g, cases = job
    J = fj.Joint(g, mu=MU)
    J.standard()
    rows = []
    for case, grade, kind, levels, slack, extra in cases:
        J.d[:], J.q[:], J.tau[:] = 0, 0, 0
        J.tied = grade == "glued"
        for L in J.links:
            L["q0"], L["f0"] = 0 * L["q0"], np.zeros(len(L["q0"]))
            if L["kind"] == "pin":
                L["slack"] = slack if slack is not None else 9.                                        # None: no pins
        F = 0. if J.tied else fj.preload(g.d, YIELD[grade])[0]
        if J.tied:
            for L in J.links:
                L["k"] = L["k"] * 0 if L["kind"] == "screw" else L["k"]
        else:
            J.tighten(F)
        t0 = J.turn().copy()
        for lv in levels:
            n = J.step(**{kind: lv * 1000}, **extra)
            if n is None:
                rows.append(dict(flange=name, case=case, load=kind, load_Nm=lv, holds=0, preload_N=F, open_share=np.nan, slip_share=np.nan, turn_mrad=np.nan, screw_pull_N=np.nan, screw_side_N=np.nan, pin_N=np.nan))
                break
            s, t = J.screws(), J.turn() - t0
            on, slip, p = (np.ones(len(J.w), bool), np.zeros(len(J.w), bool), None) if J.tied else J.state
            near = np.hypot(J.xc[:, 0], J.xc[:, 1]) > 0
            rows.append(dict(flange=name, case=case, load=kind, load_Nm=lv, holds=1, preload_N=F, open_share=float((J.w * ~on)[near].sum() / J.w.sum()), slip_share=float((J.w * slip).sum() / max((J.w * on).sum(), 1e-9)),
                             turn_mrad=float(1e3 * t[5 if kind == "torque" else 4]), screw_pull_N=float(s[:, 2].max()) if not J.tied else 0., screw_side_N=float(np.hypot(s[:, 0], s[:, 1]).max()) if not J.tied else 0.,
                             pin_N=float(J.pins().max()) if g.pins else 0.))
    return "flange", rows


LV = [5, 10, 15, 20, 25, 30, 36]
JOBS = [("RS06 face, 6 x M4", M4, [("A2-70, no pins", "A2-70", "torque", LV, None, {}), ("A2-70, 3 tight pins", "A2-70", "torque", LV, 0., {}), ("8.8, no pins", "8.8", "torque", LV + [44, 50], None, {}),
                                   ("A2-70, pins with 0.02 mm play", "A2-70", "torque", [20, 36], .02, {})]),
        ("RS06 face, 6 x M4", M4, [("A2-70", "A2-70", "bend", [5, 10, 20, 32], 0., {}), ("glued", "glued", "bend", [10], 0., {}), ("glued", "glued", "bend", [32], 0., {})]),
        ("RS00 face, 6 x M3", M3, [("A2-70", "A2-70", "torque", [3, 6, 9, 12, 14, 18], None, {}), ("A2-70", "A2-70", "bend", [2, 4, 6, 8], None, {})]),
        ("RS06 face, finer mesh", fj.Flange(22, 26, 7.5, 10, 6.5, 4, 6, 12, 4.2, 7, 6, pins=3, size=3.4, curve=10), [("A2-70, no pins", "A2-70", "torque", [15, 30], None, {}), ("A2-70", "A2-70", "bend", [10, 32], 0., {})])]


def elbow():
    """share of the force of each screw between elbow brackets and forearm plates, per N m of elbow torque (body models of study_links, load at the stretched tool)"""
    import study_links as L
    R = {}
    for k in ("plates", "box", "bracket left", "bracket right", "cross piece"):
        _, n, K, _, _ = L.body(("fore", k, False, 5.))
        R[k] = n, K
    sc = dict(box=L.E_ABS["printed"] / L.E_ABS["solid"])
    names = list(dict.fromkeys(n for k in R for n in R[k][0]))
    ix = lambda nm: np.concatenate([6 * names.index(n) + np.arange(6) for n in nm])
    K = np.zeros((6 * len(names),) * 2)
    for k, (n, q) in R.items():
        K[np.ix_(ix(n), ix(n))] += sc.get(k, 1) * q
    fixed = {6 * names.index("hub") + i for i in range(6)} | {6 * names.index("hub2") + i for i in range(3)}
    fr = [i for i in range(len(K)) if i not in fixed]
    a = L.ARM["fore"]
    f, t = np.zeros(len(K)), 6 * names.index("tip")
    f[t + 1], f[t + 5] = L.F, -L.F * a["rest"]
    u = np.zeros(len(K))
    u[fr] = np.linalg.solve(K[np.ix_(fr, fr)], f[fr])
    T = L.F * (a["rest"] + a["hub"][0] - a["tip"][0]) / 1000
    rows = []
    for k, side in (("bracket left", "motor side"), ("bracket right", "bearing side"), ("cross piece", "cross piece")):
        w = (R[k][1] @ u[ix(R[k][0])]).reshape(-1, 6)
        rows += [dict(where=side, screw=n, side_N=float(np.hypot(*q[:2])), along_N=float(q[2]), per_Nm=float(np.hypot(*q[:2])) / T) for n, q in zip(R[k][0], w) if n[:3] in ("pad", "bar")]
    return "elbow", (rows, T)


def work(job):
    if job[0] == "tool":
        return "tool", (job[1], tool.one(job[1])[1])
    return elbow() if job[0] == "elbow" else flange(job)


def columns(rows):
    return {k: [r[k] for r in rows] for k in rows[0]}


def main():
    import exprec
    f1 = {(d, g): fj.preload(d, y) for d in (3, 4) for g, y in YIELD.items()}
    with exprec.run("study-joints", question="Do the screws and bearings of the reBot B601-RS hold 2 kg and the motors' peak torque, and can the project's finite-element tool calculate them?",
                    inputs=[URDF], settings=dict(friction=MU, screw_friction=.12, payload_kg=2, poses=20000, seed=1, speed_rad_s=SPEED, acceleration_rad_s2=ACC, motor_bearing_behind_face_mm=8)) as x:
        jobs = [JOBS[0], JOBS[3], ("elbow",), JOBS[2], JOBS[1], ("tool", "hole"), ("tool", "glue"), ("tool", "seat"), ("tool", "ring")]
        fl, tl = [], {}
        with mp.get_context("spawn").Pool(4) as pool:
            res = pool.imap_unordered(work, jobs)
            W = loads()
            for k, r in res:
                print("done", k, flush=True)
                if k == "flange":
                    fl += r
                elif k == "tool":
                    tl[r[0]] = r[1]
                else:
                    el, Tel = r
        # ---- joint loads
        rows, br = [], []
        from robotnode.joint_loads import bearing_loads
        for kind, (w, T) in W.items():
            for j in range(6):
                F, M = w[:, j, :3], w[:, j, 3:]
                rows.append(dict(state=kind, joint=j + 1, torque_Nm=np.abs(T[:, j]).max(), tilt_Nm=np.hypot(M[:, 0], M[:, 1]).max(), radial_N=np.hypot(F[:, 0], F[:, 1]).max(), axial_N=np.abs(F[:, 2]).max()))
                if j + 1 in SPAN:
                    a, b = (z / 1000 for z in SPAN[j + 1])
                    R = np.array([bearing_loads(p, q, [0, 0, 1], a - b, (a + b) / 2) for p, q in zip(F, M)])
                    br.append(dict(state=kind, joint=j + 1, motor_bearing_N=R[:, 0].max(), ball_bearing_6803_N=R[:, 1].max()))
        x.table("joint_loads", columns(rows), units=dict(torque_Nm="N m", tilt_Nm="N m", radial_N="N", axial_N="N"), note="largest of 20,000 random poses inside the joint limits, those left out that need more than a motor's peak torque; 2 kg at the gripper's end; tilt about the joint's origin")
        # ---- screws
        x.table("flanges", columns(fl), units=dict(load_Nm="N m", preload_N="N", turn_mrad="mrad", screw_pull_N="N", screw_side_N="N", pin_N="N"), note="largest screw and pin; holds = 0: no balance found")
        x.table("elbow_screws", columns(el), units=dict(side_N="N", along_N="N", per_Nm="N per N m"), note=f"elbow torque {Tel:.2f} N m; screws as rigid spots, printed box as in study-links")
        worst = max(r["per_Nm"] for r in el if r["where"] == "motor side")
        mean_ = np.mean([r["per_Nm"] for r in el if r["where"] == "motor side"])
        t3 = {(r["state"], r["joint"]): r["torque_Nm"] for r in rows}
        hold = []
        def add(where, n, d, r, T, what, per=None, pins=0):
            for g in YIELD:
                fv = f1[d, g][0]
                each = per * T if per else T * 1000 / n / r
                hold.append(dict(where=where, screws=f"{n} x M{d}", grade=g, state=what, torque_Nm=T, force_per_screw_N=each, friction_holds_N=MU * fv, share=each / (MU * fv), share_average=(mean_ / worst if per else 1.) * each / (MU * fv), pins=pins))
        for what, T2, T3, T4 in (("2 kg at rest", t3["rest", 2], t3["rest", 3], t3["rest", 4]), ("2 kg moving", t3["moving", 2], t3["moving", 3], t3["moving", 4]), ("motor peak", 36., 36., 14.)):
            add("motor face J2", 6, 4, 12, T2, what, pins=3)
            add("motor face J3", 6, 4, 12, T3, what, pins=3)
            add("elbow bracket to forearm plate", 4, 3, 15, T3, what, per=worst)
            add("motor J2 to upper-arm plates", 12, 3, 29.5, T2, what)
            add("motor face J4", 6, 3, 13.5, T4, what)
        x.table("screw_hold", columns(hold), units=dict(torque_Nm="N m", force_per_screw_N="N", friction_holds_N="N"), about=dict(share="most loaded screw over its friction grip", share_average="average of the screws; above 1 the joint slides as a whole"),
                note="preload at 90 % of the yield strength, screw friction 0.12; elbow from the body model, others: force = torque / (number x radius), confirmed by the contact model")
        L, D2 = 2.6, 2.675                               # threads of the M3 in the 3 mm plate, chamfers taken off; flank diameter
        strip = np.pi * 3 * L / .5 * (.25 + (3 - D2) * np.tan(np.radians(30))) * 138
        x.table("thread", dict(item=["plate thread strips at", "preload A2-70", "preload 8.8"], force_N=[strip, f1[3, "A2-70"][0], f1[3, "8.8"][0]]), units=dict(force_N="N"), note="M3 in the 3 mm plate of aluminium 5052 (shear strength 138 MPa, handbook value for H32)")
        # ---- bearings
        B, C, C0 = bm.Ball(14, 2.78, 21.5), 2470., 1460.  # lower of two makers' ratings; ball number and size estimated from the ring sizes
        bb = []
        for r in br:
            P = r["ball_bearing_6803_N"]
            for play in (0., .018):
                q, s = B.share(P, play)
                bb.append(r | dict(play_um=play * 1000, static_safety=C0 / P, life_h_at_10rpm=(C / P) ** 3 * 1e6 / 600, pressure_MPa=B.pressure(q.max()), shaft_moves_um=s * 1000))
        x.table("bearings", columns(bb), units=dict(motor_bearing_N="N", ball_bearing_6803_N="N", play_um="um", life_h_at_10rpm="h", pressure_MPa="MPa", shaft_moves_um="um"), note="6803: C = 2,470 N, C0 = 1,460 N; life if the worst load acted all the time")
        th = []
        for kind in W:
            w = W[kind][0][:, 0]
            M, Fz = np.hypot(w[:, 3], w[:, 4]), w[:, 2]
            pull = M * 1000 / 33.25 - np.abs(Fz)
            i = pull.argmax()
            th.append(dict(state=kind, tilt_Nm=M[i], weight_N=abs(Fz[i]), pull_on_motor_N=pull[i], tilt_that_weight_holds_Nm=abs(Fz[i]) * .03325, roller_ring_share=(M[i] * 1000 / 33.25) / 186000))
        x.table("base", columns(th), units=dict(tilt_Nm="N m", weight_N="N", pull_on_motor_N="N", tilt_that_weight_holds_Nm="N m"), note="needle thrust bearing AXK5578, mean roller radius 33.25 mm; limit in which the motor's own bearing resists no tilt")
        # ---- checks
        known = [("studio tool: plate with hole, plain mesh 3 mm", tl["hole"]["results"][0]["ratio"]), ("studio tool: plate with hole, 0.6 mm at the hole", tl["hole"]["results"][2]["ratio"]), ("studio tool: ring under pressure, growth", tl["ring"]["ratio_growth"]),
                 ("studio tool: ring under pressure, stress", tl["ring"]["ratio_stress"]), ("ball load share, over 4.37 F / Z", B.share(100.)[0].max() * 14 / 100 / 4.37)]
        x.table("checks", dict(check=[k for k, _ in known], over_known=[float(v) for _, v in known]))
        x.table("tool_limits", dict(case=["bearing seat held all round (tool)", "bearing seat held where it pushes", "flange tilted by 10 N m, glued (tool)"], value=[tl["seat"]["all round"]["move_um"], tl["seat"]["pushing half only"]["move_um"], tl["glue"]["turn_mrad"]],
                                        unit=["um", "um", "mrad"]))
        print("bearing_loads against statics, worst error", split_check())
        for t in (rows, fl, el, hold, bb, th):
            print("|".join(t[0]))
            for r in t:
                print(" | ".join(f"{v:.4g}" if isinstance(v, (float, np.floating)) else str(v) for v in r.values()))
        print("strip", strip, f1, tl, known)
        s = {(r["where"], r["grade"], r["state"]): r["share"] for r in hold}
        x.finding(f"The four M3 screws between elbow motor bracket and forearm plate are the weakest screw joint: they have no pins, and the most loaded one reaches {s['elbow bracket to forearm plate', 'A2-70', '2 kg at rest']:.2f} of the friction grip with 2 kg at rest and {s['elbow bracket to forearm plate', 'A2-70', 'motor peak']:.1f} at peak motor torque (A2-70, friction 0.15 assumed).")
        x.finding(f"The base motor's own bearing may have to hold up to {max(r['pull_on_motor_N'] for r in th):.0f} N of pull, because the thrust bearing only pushes. Its rating is not published.")


if __name__ == "__main__":
    main()
