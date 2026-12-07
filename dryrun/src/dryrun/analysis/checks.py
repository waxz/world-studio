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

KINDS = ["nan", "contact", "joint_limit", "command_limit", "torque", "speed", "range"]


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
          gravity) -> dict:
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
    for c in sim["contacts"]:
        if c["force"] > checks.contact_force:
            add("contact", "", c["first"], f"{c['bodies'][0]} and {c['bodies'][1]} touch for {c['steps'] * dt:.3f} s, "
                                           f"up to {c['force']:.0f} N, {c['depth'] * 1e3:.1f} mm deep ({sim['info'].get('simulator', 'mujoco')})")
    clear = model.clearance(q, checks.clearance_stride)
    if len(clear["min"]) and clear["min"].min() < 0:
        k = int(np.argmin(clear["min"]))
        a, b = clear["pairs"][clear["pair"][k]]
        add("contact", "", int(clear["index"][k]),
            f"{model.body_of(a)} and {model.body_of(b)} shapes overlap by {-clear['min'][k] * 1e3:.1f} mm (Pinocchio + Coal)")

    m = checks.stop_margin
    at_stop = ((q < lo + m) | (q > hi - m)) & real
    target = cmd.targets - enc_offset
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
    warn = []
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
            "saturated": sat, "speed_limit": vmax, "torque_allowed": allowed,
            "cross": cross_check(sim, model, act, dt, gravity)}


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
