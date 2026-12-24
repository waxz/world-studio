"""S1: what the job asks of every joint of the reBot B601-RS, against what its motor can give. For each joint: the torque split into the arm's own weight, the load, the acceleration (static tasks) and
the friction (cycle); the RMS torque over the pick-and-place cycle of tools/study_job.yaml against the rated torque; the speed against the rated speed; which motor stops the load, the
heat, the speed and the stop; and how far each motor's peak torque can fall alone before the load or the stop changes.
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_demand.py"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_core as sc

import exprec

CUTS, RAISE = (.3, .4, .5, .6, .7, .8, .9), 1.5
JN = [f"joint {j}" for j in range(1, 7)]


def cut(a):
    j, f, Q = a
    arm = sc.Arm({})
    lim = sc.SHARE * arm.peak * np.where(np.arange(6) == j, f, 1.0)
    T = sc.job_tasks()
    A = sc.rc.starts(arm, sc.as_tasks(T), Q)
    w = sc.rc.worst(A["key"], sc.rc.stop(A, arm.K, arm.D, lim), len(T))
    r = np.array([t[2] for t in T])
    l, k = sc.load(*sc.load_terms(arm, np.where((r >= sc.OUT)[:, None], Q, np.nan), sc.JOB["accel_m_s2"]), lim)
    return j, f, w, l, k


if __name__ == "__main__":
    with exprec.run("study-demand", question="How much torque, heat and speed does the job ask of every joint of the reBot, which joint limits what, and how much reserve has each?", inputs=[sc.do.BASE, sc.JOBFILE, sc.lib.FILE],
                    settings=dict(job=sc.JOB, arm=sc.REBOT, cuts=CUTS, raised=RAISE, speed_limit="rated speed at rated voltage")) as x:
        T = sc.job_tasks()
        with ProcessPoolExecutor(8) as ex:
            Q = sc.angles(ex, [(1.0,) * 4])[(1.0,) * 4]
            R = {(j, f): (w, l, k) for j, f, w, l, k in ex.map(cut, [(0, 1.0, Q)] + [(j, f, Q) for f in (RAISE,) + CUTS for j in range(6)])}
        arm, ok, r = sc.Arm({}), ~np.isnan(Q).any(1), np.array([t[2] for t in T])
        out = ok & (r >= sc.OUT)
        print("tasks", len(T), "reached", ok.sum(), "outer", out.sum(), "| rated", arm.rated, "peak", arm.peak, "speed limit", arm.speed.round(2))
        W, L, Ac, V, sg = [], [], [], [], []
        for q, t in zip(Q[ok], np.array([t[0] for t in T])[ok]):
            J, M = arm.kin.jacobian(q), arm.kin.mass_matrix(q)
            g = arm.kin.inverse_dynamics(q, sc.Z6, sc.Z6)
            dd = sc.da.tip_qdd(J, sc.JOB["accel_m_s2"] * sc.rc.UP)
            W.append(g), L.append(sc.LOAD * sc.G0 * J[2]), Ac.append((M + np.diag(arm.jref)) @ dd + sc.LOAD * sc.JOB["accel_m_s2"] * J[2])
            V.append(np.abs(sc.da.tip_qdd(J, sc.cm.directions(t).T)).max(1) * sc.JOB["speed_m_s"])
        W, L, Ac, V = map(np.array, (W, L, Ac, V))
        tot = np.maximum(np.abs(W + L + Ac), np.abs(W + L - Ac))
        x.table("static", dict(joint=np.repeat(JN, len(W)), task=np.tile(np.flatnonzero(ok), 6), weight_nm=W.T.ravel(), load_nm=L.T.ravel(), accel_nm=Ac.T.ravel(), total_nm=tot.T.ravel(), speed_rad_s=V.T.ravel()), units=dict(weight_nm="N m", load_nm="N m", accel_nm="N m", total_nm="N m", speed_rad_s="rad/s"),
                about=dict(joint="the joint", task="number of the job task", weight_nm="own weight", load_nm="2 kg at rest", accel_nm="arm and 2 kg, 2 m/s2 upward", total_nm="the larger of up and down", speed_rad_s="joint speed for 1 m/s of the tool, worst of six directions"))
        pairs = sc.cycles(Q)
        C = sc.cycle_terms(arm, Q, pairs)
        H, Pk = (np.array(z) for z in zip(*[sc.rms(c, sc.LOAD) for c in C]))
        H0 = np.array([sc.rms(c, 0.0)[0] for c in C])
        part = {k: np.array([np.sqrt((c["t"][:, None] * v(c) ** 2).sum(0)) for c in C]) for k, v in dict(weight=lambda c: c["weight"], load=lambda c: sc.LOAD * c["on"] * c["load"], accel=lambda c: c["accel"] + sc.LOAD * c["on"] * c["load_accel"], friction=lambda c: c["friction"]).items()}
        Vc = np.array([c["speed"] for c in C])
        lim_c = np.array([sc.cycle_load(c, arm.rated) for c in C])
        print("cycle time s: median %.2f, 10-90 %% %.2f-%.2f; move time median %.2f" % (np.median([c["total"] for c in C]), *np.percentile([c["total"] for c in C], [10, 90]), np.median([c["T"] for c in C])))
        x.table("cycle", dict(joint=np.repeat(JN, len(C)), cycle=np.tile(np.arange(len(C)), 6), rms_nm=H.T.ravel(), rms_empty_nm=H0.T.ravel(), peak_nm=Pk.T.ravel(), speed_rad_s=Vc.T.ravel(), **{f"{k}_nm": v.T.ravel() for k, v in part.items()}), units={k: "N m" for k in ("rms_nm", "rms_empty_nm", "peak_nm", "weight_nm", "load_nm", "accel_nm", "friction_nm")} | dict(speed_rad_s="rad/s"),
                about=dict(joint="the joint", cycle="number of the cycle", rms_nm="RMS torque with 2 kg", rms_empty_nm="RMS torque without a load", peak_nm="largest torque in the cycle", speed_rad_s="largest speed", weight_nm="RMS of the weight part alone", load_nm="RMS of the load part", accel_nm="RMS of the acceleration part", friction_nm="RMS of the friction part"), note="The parts are RMS values of their own; they do not add up to the total.")
        base = R[0, 1.0]
        d90, dt, P = sc.pct(base[0], 90), sc.pct(base[0], 50), sc.pct(base[1], 10)
        print("load p10 %.2f typical %.2f | stop d90 %.1f typical %.1f | load for ever in the cycle p10 %.2f typical %.2f | hold for hours typical %.2f" % (P, sc.pct(base[1], 50), d90, dt, *np.percentile(lim_c[:, 0], [10, 50]), np.nanmedian(sc.load(*sc.load_terms(arm, np.where(out[:, None], Q, np.nan), 0), arm.rated)[0])))
        hj = sc.load(*sc.load_terms(arm, np.where(out[:, None], Q, np.nan), 0), arm.rated)[1][out]
        weak = base[1][out] <= np.percentile(base[1][out], 20)
        rows = []
        for j in range(6):
            a = 90
            keep_l = min([f for f in CUTS + (1.0,) if all(sc.pct(R[(j, g) if g < 1 else (0, 1.0)][1], 10) > .99 * P for g in CUTS + (1.0,) if g >= f)])
            keep_s = min([f for f in CUTS + (1.0,) if all(sc.pct(R[(j, g) if g < 1 else (0, 1.0)][0], 90) < 1.01 * d90 for g in CUTS + (1.0,) if g >= f)])
            rows.append(dict(joint=JN[j], motor=arm.ids[j], rated_nm=arm.rated[j], peak85_nm=sc.SHARE * arm.peak[j], weight_p90=np.percentile(np.abs(W[:, j]), a), load_p90=np.percentile(np.abs(L[:, j]), a), accel_p90=np.percentile(np.abs(Ac[:, j]), a), total_p90=np.percentile(tot[:, j], a), use_peak_pct=100 * np.percentile(tot[:, j], a) / (sc.SHARE * arm.peak[j]),
                             rms_median=np.median(H[:, j]), rms_p90=np.percentile(H[:, j], a), use_rated_pct=100 * np.median(H[:, j]) / arm.rated[j], use_rated_p90_pct=100 * np.percentile(H[:, j], a) / arm.rated[j], heat_empty_pct=100 * np.median(H0[:, j]) / arm.rated[j], speed_p90=np.percentile(V[:, j], a), too_fast_pct=100 * np.mean(V[:, j] > arm.speed[j]), cycle_speed_p90=np.percentile(Vc[:, j], a),
                             limits_load_pct=100 * np.mean(base[2][out] == j + 1), limits_weak_pct=100 * np.mean(base[2][out][weak] == j + 1), limits_cycle_pct=100 * np.mean(lim_c[:, 1] == j + 1), limits_hold_pct=100 * np.mean(hj == j + 1),
                             raise_load_pct=100 * (sc.pct(R[j, RAISE][1], 10) / P - 1), raise_stop_pct=100 * (sc.pct(R[j, RAISE][0], 90) / d90 - 1), raise_stop_typ_pct=100 * (sc.pct(R[j, RAISE][0], 50) / dt - 1), cut_load=keep_l, cut_stop=keep_s))
            print(JN[j], {k: (round(float(v), 2) if not isinstance(v, str) else v) for k, v in rows[-1].items() if k not in ("joint", "motor")})
        x.table("joints", {k: np.array([q[k] for q in rows]) for k in rows[0]}, about=dict(use_peak_pct="torque of 90 % of the tasks over 85 % of the peak", use_rated_pct="RMS torque of the median cycle over the rated torque", too_fast_pct="share of tasks with a direction in which 1 m/s needs more than the rated speed", limits_load_pct="share of the outer tasks whose load this motor stops", limits_weak_pct="the same in the weakest fifth",
                limits_cycle_pct="share of cycles whose endless load this motor stops", limits_hold_pct="share of the outer tasks whose holding load this motor stops", raise_load_pct="change of the load when this motor alone has 1.5 x peak torque", raise_stop_pct="change of the stop, the same", cut_load="lowest tested share of its peak torque with less than 1 % loss of the load", cut_stop="the same for the stop"))
        for (j, f), (w, l, _) in sorted(R.items()):
            print("joint %d peak x %.1f load %.2f stop %.1f" % (j + 1, f, sc.pct(l, 10), sc.pct(w, 90)))
        x.metric("rms", "cycle", "rms_nm", "median", by="joint", unit="N m", label="RMS torque in the cycle, 2 kg")
        x.chart("bars", metric="rms", title="RMS torque in the cycle, 2 kg")
        x.finding("Calculated; the cycle's times and turn are assumed; rated torque holds with the maker's cooling plate.")
