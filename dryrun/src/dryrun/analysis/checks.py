"""The checks on a run (simulated, or on the robot through as_sim): the safety checks, and a cross-check of the simulator with Pinocchio.

Checks (kind: what it means):
  nan            the simulation blew up
  contact        two of the robot's own bodies pressed together (the simulator's contact force above
                 checks.contact_force),
                 or their shapes overlap along the simulated angles (Pinocchio + Coal)
  joint_limit    a joint at its stop (within checks.stop_margin of a real limit) or beyond it
  command_limit  a target beyond a real limit
  torque         the PD controller asked for more than the motor gives (by 0.5 N m), for longer in some 1 s window
                 than in any 1 s of the reference's replay (by checks.torque_burst_steps steps; without a reference,
                 for that many steps)
  speed          faster than the speed limit (the reference's peak x speed_factor, checks.max_speed, or the actuator's)
  range          outside the angles the real robot went through in the reference recording (+- angle_margin), in
                 the command itself (t >= 0): the way from the start pose is not compared
Placeholder limits (wider than checks.placeholder_limit both ways) are no stops and are not checked.

Cross-check: Pinocchio's RNEA on the simulated motion against the torques the simulator applied,
    RNEA(q, dq, ddq) + armature ddq  =  tau - damping dq' + friction + stop          (dq' the speed after the step)
which holds for MuJoCo's semi-implicit Euler step when both read the same masses, inertias and axes. The residual
says how far the simulator's model is from the URDF's (contacts left out). PhysX does not report the torques of joint
friction and of the stops apart (`friction_in_solver`): there they stay in the residual (about the fitted friction).
"""

from __future__ import annotations

import numpy as np

KINDS = ["nan", "contact", "collision", "joint_limit", "command_limit", "torque", "speed", "range"]


def runs(mask: np.ndarray) -> int:
    """The longest run of True."""
    best = cur = 0
    for x in mask:
        cur = cur + 1 if x else 0
        best = max(best, cur)
    return best


def saturated(sim: dict) -> np.ndarray:
    """Steps where the motor could not give the PD torque (its effort limit or its torque-speed line), by 0.5 N m."""
    return np.abs(sim["tau_pd"] - sim["tau_clip"]) > 0.5


def at_limit(sim: dict, dt: float, window: float) -> np.ndarray:
    """Time at the torque limit in the `window` s around each step (s): a burst counts as much in a short run as in
    a long one (a total over the run would let a 0.25 s burst pass after a 16 s reference)."""
    sat = saturated(sim).astype(float)
    w = max(1, round(window / dt))
    k = np.ones(w) * dt
    return np.stack([np.convolve(sat[:, j], k, mode="same") for j in range(sat.shape[1])], 1)


def joint_side(sim: dict, act: dict) -> np.ndarray:
    """What a torque sensor at the joint reads: the motor's torque less damping and Coulomb friction (the simulator's
    friction torque where it reports it, MuJoCo; else the model's friction against the speed, PhysX)."""
    if sim["info"].get("friction_in_solver"):
        return sim["tau"] - act["damping"] * sim["dq_next"] - act["friction"] * np.sign(sim["dq_next"])
    return sim["tau"] - act["damping"] * sim["dq_next"] + sim["friction"]


def envelope(ref_q: np.ndarray | None, ref_sim: dict | None, dt: float, spec_ref) -> dict:
    """What the reference allows: its angle range, the peak speed and torque-limit time of its replay."""
    out = {}
    if ref_q is not None:
        out["lo"], out["hi"] = np.nanmin(ref_q, 0), np.nanmax(ref_q, 0)
        out["angle_margin"] = spec_ref.angle_margin
    if ref_sim is not None:
        out["speed"] = np.nanmax(np.abs(ref_sim["dq"]), 0)
        out["speed_factor"] = spec_ref.speed_factor
        out["sat"] = at_limit(ref_sim, dt, spec_ref.torque_window).max(0)
        out["torque_window"] = spec_ref.torque_window
    return out


def check(cmd, sim: dict, model, act: dict, checks, env: dict, enc_offset: np.ndarray, speed_limit: np.ndarray,
          gravity, guard=None) -> dict:
    t, names = cmd.t, model.names
    dt = float(np.median(np.diff(t)))
    q = sim["q_sim"]
    real = np.array([not j.placeholder for j in model.joints])
    lo, hi = model.lower, model.upper
    findings = []

    def add(kind, joint, k, text):
        findings.append({"kind": kind, "joint": joint, "t": float(t[k]) if k is not None else None, "text": text})

    if sim["blew_up"] is not None:
        add("nan", "", sim["blew_up"], f"the simulation blew up at t = {t[sim['blew_up']]:.3f} s")
    clear = model.clearance(q, checks.clearance_stride, checks.clearance_range)
    simname = SIM_LABEL.get(sim["info"].get("simulator", "mujoco"), "the simulator")
    pairs = contact_pairs(sim, model, clear, checks)
    warn = []
    for p in pairs:
        a, b = p["bodies"]
        if p["verdict"] == "both":
            add("contact", "", p["first"], f"{a} and {b} touch for {p['steps'] * dt:.3f} s, up to {p['force']:.0f} N, "
                                           f"{p['depth'] * 1e3:.1f} mm deep ({simname}; the URDF's shapes "
                                           + (f"{p['coal'] * 1e3:.1f} mm apart at the closest)" if p["coal"] is not None
                                              else "not checked for this pair)"))
        elif p["verdict"] == "simulator":
            warn.append(f"only {simname} has {a} and {b} touching (up to {p['force']:.0f} N, from t = {t[p['first']]:.2f} s); "
                        f"the URDF's shapes stay {_apart(p)} apart: {simname}'s shapes differ (a mesh's "
                        f"convex hull), and its push is in this run (physics.self_collisions: false removes it)")
    if len(clear["min"]) and clear["min"].min() < 0:
        k = int(np.argmin(clear["min"]))
        a, b = clear["pairs"][clear["pair"][k]]
        la, lb = model.body_of(a), model.body_of(b)
        seen = any(p["verdict"] == "both" and set(p["bodies"]) == {la, lb} for p in pairs)
        add("contact", "", int(clear["index"][k]),
            f"{la} and {lb} shapes overlap by {-clear['min'][k] * 1e3:.1f} mm (Pinocchio + Coal)"
            + ("" if seen else f"; {simname} " + ("did not collide them" if sim["info"].get("self_collisions", True)
                                                 else "has self-collisions off")))

    target = cmd.targets - enc_offset
    if guard is not None:  # what the robot's collision guard would do, every tick (on the robot it stops the run)
        hit = guard.first(q, target)
        if hit:
            k, (a, b, d, mg), what = hit
            add("collision", "", k, f"the collision guard would stop the robot: {model.body_of(a)} and "
                                    f"{model.body_of(b)} {d * 1e3:.1f} mm apart {what} this tick (its margin "
                                    f"{mg * 1e3:.1f} mm)")
    m = checks.stop_margin
    at_stop = ((q < lo + m) | (q > hi - m)) & real
    beyond = ((target < lo) | (target > hi)) & real
    sat = saturated(sim)
    window = env.get("torque_window", 1.0)
    in_window = at_limit(sim, dt, window)
    allowed = env.get("sat", np.zeros(len(names))) + (checks.torque_burst_steps - 0.5) * dt
    vmax = (env["speed"] * env["speed_factor"]) if "speed" in env else speed_limit
    dq = sim["dq"]
    # the command itself: the record phase where the run loop marks it (not the way there or the finish)
    in_command = (sim["phase"] == 4) if "phase" in sim else (t >= 0)
    for i, n in enumerate(names):
        if at_stop[:, i].any():
            k = int(np.argmax(at_stop[:, i]))
            side = "upper" if q[k, i] > (lo[i] + hi[i]) / 2 else "lower"
            add("joint_limit", n, k, f"{n} at its {side} stop ({lo[i]:+.3f}..{hi[i]:+.3f} rad) for "
                                     f"{at_stop[:, i].sum() * dt:.2f} s, reached {np.nanmax(q[:, i]) if side == 'upper' else np.nanmin(q[:, i]):+.3f}")
        if beyond[:, i].any():
            k = int(np.argmax(beyond[:, i]))
            add("command_limit", n, k, f"{n} commanded to {target[k, i]:+.3f} rad, beyond {lo[i]:+.3f}..{hi[i]:+.3f}")
        if (in_window[:, i] > allowed[i] + 1e-9).any():
            k = int(np.argmax(sat[:, i]))
            add("torque", n, k, f"{n} at the torque limit for {in_window[:, i].max():.3f} s in {window:g} s (the reference: "
                                f"{allowed[i] - (checks.torque_burst_steps - 0.5) * dt:.3f} s), {sat[:, i].sum() * dt:.3f} s in "
                                f"all; the PD asked up to {np.nanmax(np.abs(sim['tau_pd'][:, i])):.0f} N m")
        fast = np.abs(dq[:, i]) > vmax[i]
        if fast.any():
            k = int(np.argmax(fast))
            add("speed", n, k, f"{n} at {np.nanmax(np.abs(dq[:, i])):.2f} rad/s, above {vmax[i]:.2f}")
        if "lo" in env:  # the command only: the way from the start pose is not part of the test
            out = ((sim["q"][:, i] < env["lo"][i] - env["angle_margin"]) |
                   (sim["q"][:, i] > env["hi"][i] + env["angle_margin"])) & in_command
            if out.any():
                k = int(np.argmax(out))
                add("range", n, k, f"{n} at {sim['q'][k, i]:+.3f} rad, outside the recorded "
                                   f"{env['lo'][i]:+.3f}..{env['hi'][i]:+.3f} (+-{env['angle_margin']})")
    if len(clear["min"]) and 0 <= clear["min"].min() < checks.clearance_warn:
        k = int(np.argmin(clear["min"]))
        a, b = clear["pairs"][clear["pair"][k]]
        warn.append(f"{model.body_of(a)} and {model.body_of(b)} come within {clear['min'][k] * 1e3:.1f} mm "
                    f"at t = {t[clear['index'][k]]:.2f} s")
    found = sorted({f["kind"] for f in findings})
    verdict = None
    if cmd.expect is not None:
        missed = [k for k in cmd.expect if k not in found]
        verdict = {"expect": cmd.expect, "missed": missed, "extra": [k for k in found if k not in cmd.expect],
                   "pass": not missed and (bool(cmd.expect) or not found)}
    return {"findings": findings, "warnings": warn, "found": found, "verdict": verdict, "clearance": clear,
            "contact_pairs": pairs,
            "saturated": sat, "speed_limit": vmax, "torque_allowed": allowed,
            "cross": cross_check(sim, model, act, dt, gravity)}


def _apart(p: dict) -> str:
    w = p.get("within")
    return f"over {w * 1e3:g} mm" if w is not None and p["coal"] >= w else f"{p['coal'] * 1e3:.1f} mm"


SIM_LABEL = {"mujoco": "MuJoCo", "isaac": "Isaac Sim (PhysX)"}


def contact_pairs(sim: dict, model, clear: dict, checks) -> list[dict]:
    """The simulator's self-contacts against the URDF's shapes (Pinocchio + Coal), per pair of links:
      both        the simulator's contact force is above checks.contact_force and the URDF's shapes come within
                  checks.contact_agree of each other (or Coal does not check the pair): a contact
      simulator   only the simulator: its shapes differ from the URDF's (a mesh's convex hull)
      urdf        only the URDF's shapes overlap: the simulator did not collide them (self-collisions off, a pair it
                  filtered)
    Each: {"bodies", "verdict", "force", "depth", "first", "steps" (the simulator's; 0 without), "coal" (m, the closest
    the URDF's shapes came; None if Coal does not check the pair)}."""
    coal: dict[tuple, float] = {}
    for (a, b), d in zip(clear.get("pairs") or [], clear.get("per_pair", [])):
        key = tuple(sorted((model.body_of(a), model.body_of(b))))
        coal[key] = min(coal.get(key, np.inf), float(d))
    out, seen = [], set()
    for c in sim.get("contacts") or []:
        if c["force"] <= checks.contact_force:
            continue
        key = tuple(sorted(c["bodies"]))
        seen.add(key)
        d = coal.get(key)
        verdict = "both" if d is None or d < checks.contact_agree else "simulator"
        out.append({"bodies": list(key), "verdict": verdict, "force": float(c["force"]), "depth": float(c["depth"]),
                    "first": int(c["first"]), "steps": int(c["steps"]), "coal": d, "within": clear.get("within")})
    for key, d in sorted(coal.items(), key=lambda x: x[1]):
        if d < 0 and key not in seen:
            out.append({"bodies": list(key), "verdict": "urdf", "force": 0.0, "depth": 0.0, "first": 0, "steps": 0,
                        "coal": d, "within": clear.get("within")})
    return out


def cross_check(sim: dict, model, act: dict, dt: float, gravity) -> dict:
    q, dq = sim["q_sim"], sim["dq"]
    ddq = (sim["dq_next"] - dq) / dt
    lhs = model.inverse(q, dq, ddq, np.asarray(gravity)) + act["armature"] * ddq
    rhs = sim["tau"] - act["damping"] * sim["dq_next"] + sim["friction"] + sim["limit"]
    ok = sim["contact"] <= 0
    res = np.where(ok[:, None], lhs - rhs, np.nan)
    rms = lambda x: np.sqrt(np.nanmean(x ** 2, 0))  # noqa: E731
    return {"residual": res, "rnea": lhs, "applied": rhs, "rms": rms(res), "rms_torque": rms(np.where(ok[:, None], rhs, np.nan)),
            "max": np.nanmax(np.abs(res), 0)}


def as_sim(out: dict, act: dict) -> dict:
    """A recording on the robot in the simulator's arrays, for check(): the PD torque from the commands and the
    measured state, the motor's limits (actuator.py), the measured torque as the torque; no friction, stop or contact
    torques (not measured); the speed after a step: the next sample's."""
    from dryrun.actuator import DCMotorPD

    q, dq = out["q"], out["dq"]
    tau_pd = out["kp"] * (out["target"] - out["q_enc"]) + out["kd"] * (out["dq_target"] - dq) + out["tau_ff"]
    motor = DCMotorPD(act["kp"], act["kd"], act["effort_limit"], act["saturation"], act["velocity_limit"])
    lo, hi = motor.limits(dq)
    tau_clip = np.clip(tau_pd, lo, hi)
    tau = out["tau"] if np.isfinite(out["tau"]).any() else tau_clip
    z = np.zeros_like(q)
    sim = dict(out)
    sim.update({"q_sim": q, "tau_pd": tau_pd, "tau_clip": tau_clip, "tau": tau, "friction": z, "limit": z,
                "contact": np.zeros(len(q)), "dq_next": np.vstack([dq[1:], dq[-1:]]) if len(dq) else dq,
                "contacts": [], "blew_up": None,
                "info": {"simulator": "hardware", "friction_in_solver": True,
                         "measured_torque": bool(np.isfinite(out["tau"]).any())}})
    return sim


# ---- risks: what to watch on the robot ------------------------------------------------------------------------------
RISK_TEXT = {
    "tracking": "the angle lags or overshoots its target by more than checks.tracking_error during the command",
    "drift": "a slow offset of the angle from its target (the error's mean over checks.drift_window s): gravity, "
             "friction or a low kp; on the robot it may add up with a calibration error",
    "settle": "at the end of the run the joint is still checks.settle_error or more from its last target",
    "torque_margin": "the motor's torque above checks.margin of its effort limit",
    "speed_margin": "the speed above checks.margin of its limit",
    "limit_margin": "within checks.limit_margin of a real joint stop",
    "clearance": "two of the robot's own shapes closer than checks.clearance_warn",
}


def _moving_mean(x: np.ndarray, w: int) -> np.ndarray:
    """Mean over the w samples around each (columns apart; NaN where any is missing)."""
    if w <= 1 or len(x) < w:
        return x.copy()
    c = np.cumsum(np.vstack([np.zeros((1, x.shape[1])), x]), 0)
    m = (c[w:] - c[:-w]) / w
    pad = w // 2
    return np.vstack([np.full((pad, x.shape[1]), np.nan), m, np.full((len(x) - len(m) - pad, x.shape[1]), np.nan)])


def risks(cmd, sim: dict, model, act: dict, checks, speed_limit: np.ndarray, enc_offset) -> dict:
    """The margins of one run and the risks they show, per joint. The angles against the targets in the controller's
    frame (the encoder angle, as on the robot): the error during the command (lag, overshoot), its slow part (drift:
    an offset that stays, e.g. gravity against a low kp), and what is left at the end of the run (after the stop and
    the finish). The torque, speed and position against their limits over the whole run."""
    names = model.names
    t = cmd.t
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 1.0
    q = sim.get("q_enc", sim["q_sim"] + np.asarray(enc_offset, float))
    err = cmd.targets - q
    rec = (sim["phase"] == 4) if "phase" in sim else (t >= 0)
    e_rec = np.where(rec[:, None], err, np.nan)
    with np.errstate(all="ignore"):
        track_max = np.nanmax(np.abs(e_rec), 0) if rec.any() else np.zeros(len(names))
        track_rms = np.sqrt(np.nanmean(e_rec ** 2, 0)) if rec.any() else np.zeros(len(names))
        slow = _moving_mean(e_rec, max(1, int(round(checks.drift_window / dt))))
        drift = np.nanmax(np.abs(slow), 0) if np.isfinite(slow).any() else np.zeros(len(names))
    drift = np.nan_to_num(drift)
    final = np.abs(err[-1]) if len(err) else np.zeros(len(names))
    tau = np.abs(sim.get("tau", np.zeros_like(q)))
    torque_frac = np.nanmax(tau, 0) / np.maximum(act["effort_limit"], 1e-9)
    speed_frac = np.nanmax(np.abs(sim["dq"]), 0) / np.maximum(np.asarray(speed_limit, float), 1e-9)
    real = np.array([not j.placeholder for j in model.joints])
    qa = sim["q_sim"]
    to_stop = np.where(real, np.minimum(np.nanmin(qa - model.lower, 0), np.nanmin(model.upper - qa, 0)), np.inf)
    items = []

    def add(kind, joint, k, text):
        items.append({"kind": kind, "level": "caution", "joint": joint,
                      "t": float(t[k]) if k is not None else None, "text": text})

    for i, n in enumerate(names):
        if track_max[i] > checks.tracking_error:
            k = int(np.nanargmax(np.abs(e_rec[:, i])))
            add("tracking", n, k, f"{n} {track_max[i]:.3f} rad from its target (rms {track_rms[i]:.3f}), above "
                                  f"{checks.tracking_error:g}")
        if drift[i] > checks.drift:
            k = int(np.nanargmax(np.abs(np.nan_to_num(slow[:, i]))))
            add("drift", n, k, f"{n} offset from its target by {slow[k, i]:+.3f} rad on average over "
                               f"{checks.drift_window:g} s, above {checks.drift:g}")
        if final[i] > checks.settle_error:
            add("settle", n, len(t) - 1, f"{n} ends {err[-1, i]:+.3f} rad from its last target")
        if torque_frac[i] > checks.margin:
            k = int(np.nanargmax(tau[:, i]))
            add("torque_margin", n, k, f"{n} at {np.nanmax(tau[:, i]):.1f} N m, {torque_frac[i] * 100:.0f} % of its "
                                       f"{act['effort_limit'][i]:g} N m")
        if speed_frac[i] > checks.margin:
            k = int(np.nanargmax(np.abs(sim["dq"][:, i])))
            add("speed_margin", n, k, f"{n} at {np.nanmax(np.abs(sim['dq'][:, i])):.2f} rad/s, "
                                      f"{speed_frac[i] * 100:.0f} % of its limit")
        if real[i] and to_stop[i] < checks.limit_margin:
            k = int(np.nanargmin(np.minimum(qa[:, i] - model.lower[i], model.upper[i] - qa[:, i])))
            add("limit_margin", n, k, f"{n} {max(to_stop[i], 0) * 1e3:.0f} mrad from its stop")
    return {"items": items, "tracking_max": track_max, "tracking_rms": track_rms, "drift": drift, "final_error": final,
            "torque_frac": torque_frac, "speed_frac": speed_frac, "to_stop": to_stop, "error": err, "slow": slow}


def readiness(error: str | None, sim: dict | None, found: list, risk_items: list, warnings: list,
              control: bool) -> dict:
    """Is this command safe to run on the robot, from its simulated run: not (it failed, the monitor would stop it,
    or a serious finding), with care (other findings, risks), or yes."""
    from dryrun.session import SERIOUS

    stop = []
    if error:
        stop.append(error)
    if sim is not None:
        if sim.get("trips"):
            stop.append(f"the safety monitor stops it: {sim['trips'][0]['text']}")
        if sim.get("completed") is False:
            stop.append(f"did not complete ({sim.get('abort')})")
    serious = sorted(SERIOUS & set(found or []))
    if serious:
        stop.append("found " + ", ".join(serious))
    care = sorted(set(found or []) - SERIOUS)
    reasons = list(stop)
    if not stop:
        reasons = ([f"found {', '.join(care)}"] if care else []) + [r["text"] for r in risk_items] + list(warnings or [])
    status = "no" if stop else ("care" if reasons else "yes")
    return {"status": status, "reasons": reasons, "control": control,
            "text": {"no": "not for the robot", "care": "can run, with care", "yes": "ready for the robot"}[status]
            + (" (a positive control: made to fail)" if control else "")}
