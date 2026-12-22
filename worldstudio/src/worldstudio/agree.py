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
    else:
        p = lp["params"]
        q0, q1 = np.asarray(lp["q0"], float), np.asarray(lp["q1"], float)
        try:
            ref = np.asarray(lp["q_cmd"], float) if lp.get("q_cmd") else q0     # the springs pull to the drives' target
            dfl = da.deflection(kin_sim, ref, sim["kp"], p.get("force") or [0, 0, 0], p.get("torque"), p.get("link") or None, p.get("point"), ff=lp.get("ff"))
            pred, meas = np.degrees(np.asarray(dfl["x"]) - q0), np.degrees(q1 - q0)
            d = np.abs(pred - meas)
            tol = np.maximum(TOL_DEG, 0.03 * np.abs(pred)) + np.degrees(sim["friction"] / np.where(sim["kp"] > 0, sim["kp"], np.inf))   # friction stops a joint short by up to f/kp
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
        tol = np.maximum(TOL_NM, TOL_REL * lim_t) + (sim["friction"] if run.get("mode") == "static" else 0.0)   # standing, friction carries part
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
