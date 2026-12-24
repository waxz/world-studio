"""The Control tab's Agreement card: every analysis that shares a number with another, side by side at the arm's pose now.

Two kinds of pair:

* the equation and the simulator: the Load check's measured torque against gravity by the model (less a running push), the last Disturb push
  against the balance Tip feel solves, the Load test's path against the model torque, the Drive study's numbers against MuJoCo (drive_verify);
* two cards' equations: the Load test scan's standing payload against the Drive study's at no acceleration, Tip feel's tip mass and give
  against the Drive study's sweep.

They agree only on the same inputs, so the first rows say where the Drives card's what-ifs (which the equations use) differ from the actuator
the simulator runs. Every row: the two values, their largest difference and whether it is within the tolerance.
"""
from __future__ import annotations

import numpy as np

TOL_NM = 0.05        # N m: a torque pair agrees within this, or 3 % of the joint's rated torque if more
TOL_REL = 0.03
TOL_DEG = 0.1        # deg: a push's joint change
TOL_KG = 0.01


def _row(group, what, a_name, b_name, a, b, diff, unit, ok, note="", skip=None) -> dict:
    return {"group": group, "what": what, "a": a_name, "b": b_name, "a_val": a, "b_val": b, "diff": diff, "unit": unit,
            "ok": None if skip else bool(ok), "note": skip or note}


def _vec(x, n, default=0.0):
    if x is None:
        return np.full(n, default)
    return np.array([default if v is None else float(v) for v in x], float)


def _compliance_push_rows(kin, lp, friction) -> list[dict]:
    """A Disturb push under impedance or force control: the mode, not the drives' springs, holds the tool, so its own law is
    the model (robotnode.control.compliance): standing still, K e + W = 0 on the stiff axes (the tool gives way by the push
    over the stiffness: e = -W / K), and on force mode's free axes the commanded force is what holds the push (F = -W):
    a push equal and opposite to the asked force balances it, and the tool stands. W is the push as a wrench at the tool
    (its force, and its torque plus the lever from the tool to where it acts). The joints' dry friction can carry part of
    it standing still: the tolerance has it, seen at the tool (J^+T friction)."""
    G = "Disturb"
    c, p = lp["control"], lp["params"]
    mode, cp = c["mode"], c["params"]
    lab = "impedance" if mode == "cartesian_impedance" else "force control"
    if not lp.get("settled") or c.get("error") is None or c.get("force") is None:
        return [_row(G, f"the push under {lab}", "Disturb (simulator)", f"the {lab} law", None, None, None, "", False,
                     skip="the arm had not settled when the push ended (a longer push settles)" + ("" if mode == "cartesian_impedance" else
                          "; under force control it settles only when the push balances the asked force (the force card's Balance)"))]
    q1 = np.asarray(lp["q1"], float)
    F = np.asarray(p.get("force") or [0, 0, 0], float)
    T = np.asarray(p.get("torque") or [0, 0, 0], float)
    tip = kin.model.frames[kin.tip].name
    link = p.get("link") or tip
    pl, Rl = kin.frame_pose(q1, link)
    at = pl + Rl @ np.asarray(p.get("point") or [0, 0, 0], float)
    if p.get("frame") == "link":   # given in the link's axes: turned with it, where it stood
        F, T = Rl @ F, Rl @ T
    pt, Rt = kin.tip_pose(q1)
    W = np.concatenate([F, T + np.cross(at - pt, F)])
    K = np.asarray(cp.get("stiffness") or [300, 300, 300, 3, 3, 3], float).copy()
    free = [ "x y z rx ry rz".split().index(a) for a in (cp.get("axes") or ["z"])] if mode == "force" else []
    K[free] = 0.0
    e = np.asarray(c["error"], float)
    Fc = np.asarray(c["force"], float)
    J = kin.jacobian(q1)
    slack = np.abs(np.linalg.pinv(J.T)) @ np.asarray(friction, float)   # the wrench the joints' friction can hold, at the tool
    rows = []
    stiff = [i for i in range(6) if K[i] > 0]
    for idx, unit, k, what in (([i for i in stiff if i < 3], "mm", 1e3, "tool give"), ([i for i in stiff if i >= 3], "°", np.degrees(1.0), "tool turn")):
        if not idx:
            continue
        pred, meas = -W[idx] / K[idx] * k, e[idx] * k
        tol = np.maximum(0.5 if unit == "mm" else 0.5, 0.05 * np.abs(pred)) + slack[idx] / K[idx] * k
        d = np.abs(pred - meas)
        names = ["x", "y", "z", "rx", "ry", "rz"]
        rows.append(_row(G, f"{what} under the push ({lab}, {' '.join(names[i] for i in idx)})", "Disturb (simulator)", f"the {lab} spring: push / stiffness",
                         np.round(meas, 2).tolist(), np.round(pred, 2).tolist(), float(d.max()), unit, bool(np.all(d <= tol)),
                         f"stiffness {', '.join(f'{K[i]:g}' for i in idx)}; tolerance has the joints' dry friction"
                         + ("; here the friction outweighs this soft spring: it holds the tool where it stands, so this row checks little"
                            if np.max(slack[idx] / K[idx] * k) > 3 * max(float(np.max(np.abs(pred))), 0.5) else "")))
    if free:
        w = np.asarray(cp.get("wrench") or [0] * 6, float)
        if cp.get("frame") == "tool":
            w = np.concatenate([Rt @ w[:3], Rt @ w[3:]])
        names = ["x", "y", "z", "rx", "ry", "rz"]
        unbal = np.abs(w[free] + W[free])
        if np.any(unbal > 0.3 + slack[free]):
            rows.append(_row(G, "force control: the commanded force against the push", "Disturb (simulator)", "the force law", None, None, None, "N", False,
                             skip=f"the push ({', '.join(f'{W[i]:.1f}' for i in free)} N on {' '.join(names[i] for i in free)}) does not balance the asked force "
                                  f"({', '.join(f'{w[i]:.1f}' for i in free)} N): the tool keeps moving. Balance it: the force card's 'Balance with a push'"))
        else:
            d = np.abs(Fc[free] + W[free])
            rows.append(_row(G, f"force control: the commanded force holds the push ({' '.join(names[i] for i in free)})", "Disturb (simulator)", "the force law (F = -push)",
                             np.round(Fc[free], 2).tolist(), np.round(-W[free], 2).tolist(), float(d.max()), "N", bool(np.all(d <= 0.3 + slack[free])),
                             "the push balances the asked force: the tool stands, and the force the mode commands is the push's, opposite"))
    return rows


def _ik_rows(kin, q, samples: int = 50) -> list[dict]:
    """The closed-form inverse kinematics (robotnode.control.ik_closed) against the numeric one: the tool's pose at q,
    and at poses sampled over the joint ranges, solved by both from the same seed: the joints the two give (one of the
    closed form's solutions; at a singular pose, a straight wrist or elbow, where many joint vectors give it, the
    pose), and whether both find every reachable one."""
    G = "Inverse kinematics"
    lay = kin.closed.layout
    if lay is None:
        return [_row(G, "closed form against numeric", "closed form", "numeric", None, None, None, "", False,
                     skip="the arm has neither closed-form layout (joints 2-4 parallel with 5-6 meeting, or a spherical wrist): numeric only")]
    lab = {"parallel3": "joints 2-4 parallel, 5 and 6 meeting", "spherical": "a spherical wrist"}[lay]

    def compare(qt, seed):
        p, R = kin.tip_pose(qt)
        qc, _, _ = kin.ik(p, R, seed, method="closed")
        try:
            qn, _, _ = kin.ik(p, R, seed, method="numeric")
        except ValueError:
            return qc, None, None, False
        sols = kin.closed.solve(p, R)
        dj = min(float(np.max(np.abs((x - qn + np.pi) % (2 * np.pi) - np.pi))) for x in sols)
        p2, R2 = kin.tip_pose(qn)
        singular = np.linalg.svd(kin.jacobian(qn), compute_uv=False).min() < 0.02
        ok = np.linalg.norm(p2 - p) < 1e-4 and np.linalg.norm(R2 - R) < 2e-3 and (dj < 1e-2 or singular)
        return qc, qn, dj, ok

    rows = []
    qc, qn, dj, ok = compare(q, q)
    rows.append(_row(G, f"this pose's joints ({lab})", "closed form", "numeric", np.round(np.degrees(qc), 3).tolist(),
                     None if qn is None else np.round(np.degrees(qn), 3).tolist(), None if dj is None else float(np.degrees(dj)), "°", ok,
                     "both from the arm's joints"))
    rng = np.random.default_rng(0)
    worst, bad, missed = 0.0, 0, 0
    for _ in range(samples):
        qt = rng.uniform(kin.lower, kin.upper)
        _, qn, dj, ok = compare(qt, rng.uniform(kin.lower, kin.upper))
        if qn is None:
            missed += 1
        else:
            worst = max(worst, dj if dj < 1 else 0.0)
            bad += not ok
    rows.append(_row(G, f"{samples} poses over the joint ranges, from far seeds", "closed form", "numeric", None, None, float(np.degrees(worst)), "°",
                     bad == 0 and missed <= max(1, samples // 25),
                     f"{samples - missed} found by both" + (f"; {missed} by the closed form only (the numeric solver's restarts missed them)" if missed else "")
                     + (f"; {bad} differ" if bad else "")))
    return rows


def agreement(app, data: dict) -> dict:
    """data: rated, peak (N m per joint, the limits the page shows), jref, stiffness, friction, ratio, efficiency (the Drives card's), drive_mass,
    urdf_drive_mass, accel (m/s^2, the Drive study's), verify (bool: run the MuJoCo checks)."""
    from robotnode import drive_arch as da

    v = app.cur
    name = v.name
    n = len(v.cfg.robot.joints)
    tr = app.teleop.robots[name]
    if v.kin is None:
        raise ValueError("the robot has no tip frame in its config (robot.tip): the checks need it")
    st = v.actuator_state()
    act = st.get("joints") or []
    col = lambda k: np.array([float(r.get(k) or 0.0) for r in act]) if len(act) == n else np.zeros(n)  # noqa: E731
    sim = {"armature": col("armature"), "kp": col("kp"), "friction": col("friction")}
    stick = col("stick")   # the static friction: what a joint standing still can hold
    eq = {"armature": _vec(data.get("jref"), n), "kp": _vec(data.get("stiffness"), n), "friction": _vec(data.get("friction"), n)}
    rated, peak = _vec(data.get("rated"), n, np.nan), _vec(data.get("peak"), n, np.nan)
    kin_sim = v.kin               # the simulator's model (the actuator file's drive masses)
    blank = lambda x: x is None or all(y is None for y in x)  # noqa: E731
    dm, have = data.get("drive_mass"), st.get("drive_mass")
    mass_same = blank(dm) or (not blank(have) and len(dm) == len(have) and all(abs(float(x or 0) - float(y or 0)) < 1e-9 for x, y in zip(dm, have)))
    if mass_same or blank(data.get("urdf_drive_mass")):
        kin = kin_sim
    else:
        kin = v.whatif_kin(data)      # the equations' model: with the Drives card's drive masses
    rows = []

    # ---- the inputs: the Drives card's what-ifs against the actuator the simulator runs
    labels = {"armature": ("armature", "kg m²"), "kp": ("stiffness kp", "N m/rad"), "friction": ("friction", "N m")}
    same_inputs = True
    for k, (lab, unit) in labels.items():
        d = np.abs(eq[k] - sim[k])
        bad = [v.cfg.robot.joints[i] for i in range(n) if d[i] > 1e-9 * max(1.0, abs(sim[k][i]))]
        same_inputs &= not bad
        rows.append(_row("Inputs", lab, "Drives card (the equations)", "actuator (the simulator)", eq[k].tolist(), sim[k].tolist(), float(d.max()), unit, not bad,
                         "the same" if not bad else f"differ on {', '.join(bad)}: the equations and the simulator answer different arms (Save the Drives card, or Reset its what-ifs)"))
    rows.append(_row("Inputs", "drive masses", "Drives card", "the model the simulator runs", None, None, None, "", mass_same,
                     "the same" if mass_same else "the Drives card's drive masses differ from the model's: the equations use the what-if masses"))

    # the arm's state now
    q = np.asarray(tr.measured(), float) if tr.measured() is not None else np.asarray(v.q_pose, float)
    still = None
    if tr.live is not None and tr.live.states:
        still = bool(np.max(np.abs(np.asarray(tr.live.states[-1][3], float))) < 0.02)

    # ---- 1. the Load check: measured torque against gravity by the model (less a running push)
    m = app._model_tau()
    lim_t = np.where(np.isfinite(rated) & (rated > 0), rated, np.where(np.isfinite(peak), peak, 1.0))
    if m is None or m.get("robot") != name:
        rows.append(_row("Load check", "holding torque", "measured (simulator)", "gravity by the model", None, None, None, "N m", False, skip="no torque from the simulator: is the robot running?"))
    elif not m["still"]:
        rows.append(_row("Load check", "holding torque", "measured (simulator)", "gravity by the model", m["measured"], m["tau"], None, "N m", False, skip="the arm is moving: the model column holds for an arm standing still"))
    else:
        d = np.abs(np.array(m["measured"]) - np.array(m["tau"]))
        fr = np.asarray(m.get("friction") or np.zeros(n), float)
        tol = np.maximum(TOL_NM, TOL_REL * lim_t) + fr     # standing still, the joint's dry friction can carry part of the load
        rows.append(_row("Load check", "holding torque" + (" under the push" if m["push"] else ""), "measured (simulator)", "gravity" + (" less the push" if m["push"] else "") + " by the model",
                         m["measured"], m["tau"], float(d.max()), "N m", bool(np.all(d <= tol)),
                         f"largest on {v.cfg.robot.joints[int(d.argmax())]}" + ("; within the joints' dry friction, which can carry part of the load standing still" if np.any(d > np.maximum(TOL_NM, TOL_REL * lim_t)) else "")))

    # ---- 2. the last Disturb push against the balance (Tip feel's "Under" tile solves the same one)
    lp = app.tasks.last_push.get(name)
    if lp is None:
        rows.append(_row("Disturb", "joint change under the push", "Disturb (simulator)", "Tip feel's balance", None, None, None, "°", False, skip="no push yet: start one on the Disturb card, then check again"))
    elif str((lp.get("params") or {}).get("profile") or "step").startswith("sine"):
        rows.append(_row("Disturb", "joint change under the push", "Disturb (simulator)", "Tip feel's balance", None, None, None, "°", False,
                         skip="the last push was a sine: it never stands still to compare; push with a step or an S-curve"))
    elif lp.get("control") and lp["control"].get("mode") in ("cartesian_impedance", "force"):
        rows.extend(_compliance_push_rows(kin_sim, lp, stick))
    else:
        p = lp["params"]
        q0, q1 = np.asarray(lp["q0"], float), np.asarray(lp["q1"], float)
        try:
            ref = np.asarray(lp["q_cmd"], float) if lp.get("q_cmd") else q0     # the springs pull to the drives' target
            dfl = da.deflection(kin_sim, ref, sim["kp"], p.get("force") or [0, 0, 0], p.get("torque"), p.get("link") or None, p.get("point"), ff=lp.get("ff"),
                                 frame=p.get("frame") or "world")
            pred, meas = np.degrees(np.asarray(dfl["x"]) - q0), np.degrees(q1 - q0)
            d = np.abs(pred - meas)
            tol = np.maximum(TOL_DEG, 0.03 * np.abs(pred)) + np.degrees(stick / np.where(sim["kp"] > 0, sim["kp"], np.inf))   # friction stops a joint short by up to f/kp
            what = f"joint change under {np.linalg.norm(p.get('force') or [0, 0, 0]):.0f} N" + (f" and {np.linalg.norm(p.get('torque')):.1f} N m" if p.get("torque") and np.linalg.norm(p.get("torque")) else "") + f" on {p.get('link') or 'the tip'}"
            note = f"largest on {v.cfg.robot.joints[int(d.argmax())]}" + ("" if lp["settled"] else "; the arm had not settled when the push ended (a longer push settles)")
            if p.get("point") is None:
                note += "; the push had no point (the runner pushes the link's centre of mass, the balance its origin)"
            rows.append(_row("Disturb", what, "Disturb (simulator)", "Tip feel's balance", np.round(meas, 3).tolist(), np.round(pred, 3).tolist(), float(d.max()), "°",
                             bool(np.all(d <= tol)) and lp["settled"], note))
        except ValueError as e:
            rows.append(_row("Disturb", "joint change under the push", "Disturb (simulator)", "Tip feel's balance", None, None, None, "°", False, skip=str(e)))

    # ---- 3. the Load test's path: measured against the model torque, sample by sample
    run = app.loadtest.runs.get(name)
    got = [r for r in (run or {}).get("rows") or [] if r.get("tau_model") is not None and r.get("tau") is not None]
    if not got:
        rows.append(_row("Load test", "torque along the path", "measured (simulator)", "the model", None, None, None, "N m", False, skip="no finished path test: run one on the Load test card"))
    else:
        A, B = np.array([r["tau"] for r in got]), np.array([r["tau_model"] for r in got])
        d = np.abs(A - B)
        k = np.unravel_index(int(d.argmax()), d.shape)
        tol = np.maximum(TOL_NM, TOL_REL * lim_t) + (stick if run.get("mode") == "static" else 0.0)   # standing, friction carries part
        rows.append(_row("Load test", f"torque along the path ({run.get('mode')}, {len(got)} samples)", "measured (simulator)", "the model", A[k[0]].tolist(), B[k[0]].tolist(), float(d.max()), "N m",
                         bool(np.all(d <= tol[None, :])), f"largest at sample {got[k[0]]['i']} on {v.cfg.robot.joints[k[1]]}"))

    # ---- 4. two cards' equations at this pose
    z = np.zeros(n)
    g = kin.inverse_dynamics(q, z, z)
    dv = kin.jacobian(q)[:3].T @ np.array([0.0, 0.0, 9.81])

    def scan(L):     # the Load test scan's payload (loadtest.js ltCaps): the joint that runs out first
        if np.any(np.abs(g) > L):
            return 0.0
        c = [((L[j] - g[j]) / dv[j] if dv[j] > 0 else (-L[j] - g[j]) / dv[j]) for j in range(n) if abs(dv[j]) > 1e-9]
        return max(0.0, min(c)) if c else None

    for lab, L in (("rated", rated), ("peak", peak)):
        if not np.all(np.isfinite(L)):
            rows.append(_row("Payload", f"standing payload, {lab} torque", "Load test scan", "Drive study (no acceleration)", None, None, None, "kg", False, skip=f"a joint has no {lab} torque"))
            continue
        a, b = scan(L), da.dyn_payload(kin, q, eq["armature"], [0, 0, 1.0], 0.0, L, g)
        rows.append(_row("Payload", f"standing payload, {lab} torque", "Load test scan", "Drive study (no acceleration)", a, b, None if a is None else abs(a - b), "kg",
                         a is not None and abs(a - b) <= TOL_KG))
    one = da.analyse(kin, q, eq["armature"], eq["kp"], u="z")
    sw = da.sweep(kin, q[None], ["z"], eq["armature"], stiffness=eq["kp"])["rows"][0]["dirs"][0]
    for lab, a, b, unit in (("tip mass along z", one["mass"]["total"], sw["m"], "kg"), ("give along z", one["compliance"]["give_mm_per_n"], sw["give"], "mm/N")):
        if a is None or b is None:
            continue
        rows.append(_row("Tip feel", lab, "Tip feel", "Drive study sweep", a, b, abs(a - b), unit, abs(a - b) <= 1e-9 * max(1.0, abs(a))))

    # ---- 4b. inverse kinematics: the closed form against the numeric solver, at this pose and at sampled ones
    rows.extend(_ik_rows(kin_sim, q))

    # ---- 5. the Drive study's equations against MuJoCo at this pose (robotnode.drive_verify)
    if data.get("verify", True) and np.all(np.isfinite(rated)):
        from robotnode import drive_verify as dvf

        d = {"jref": eq["armature"], "friction": eq["friction"], "ratio": _vec(data.get("ratio"), n, 1.0), "efficiency": _vec(data.get("efficiency"), n, 1.0),
             "rated": rated, "peak": np.where(np.isfinite(peak), peak, rated)}
        urdf = v.cfg.robot.urdf if mass_same else None
        if urdf is None:
            rows.append(_row("Drive study", "equations against MuJoCo", "Drive study", "MuJoCo", None, None, None, "", False, skip="the what-if drive masses have no MuJoCo model here: Save the Drives card first"))
        else:
            try:
                r = dvf.verify(kin, urdf, list(v.cfg.robot.joints), d, [q], accel=float(data.get("accel") or 2.0), clamp={"speed": 0.1, "reaction": 0.01})
                for key, c in r["checks"].items():
                    rows.append(_row("Drive study", key, "Drive study", "MuJoCo", None, None, float(c["worst"]) * 100, "%", c["ok"], f"{c['n']} comparisons"))
            except Exception as e:  # noqa: BLE001  (MuJoCo not here, a model it cannot load)
                rows.append(_row("Drive study", "equations against MuJoCo", "Drive study", "MuJoCo", None, None, None, "", False, skip=f"not run: {e}"))

    checked = [r for r in rows if r["ok"] is not None]
    return {"robot": name, "q": q.tolist(), "joints": list(v.cfg.robot.joints), "still": still, "rows": rows,
            "agree": sum(1 for r in checked if r["ok"]), "checked": len(checked), "skipped": len(rows) - len(checked), "same_inputs": bool(same_inputs and mass_same)}
