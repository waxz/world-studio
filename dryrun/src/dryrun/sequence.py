"""The run loop: one command on a robot, simulated or real, the same way. numpy only: a simulator runs it (in
robot_studio, its worker: studio/workers/dryrun_mujoco.py, dryrun_isaac.py), and so does a real robot through a driver
(backends/).

Phases, one tick (dt) each step:

  approach  from where the joints are (measured) to the pose's target: max(ramp, largest distance / max_speed) s, a
            profile (cosine, minjerk, trapezoid, linear); jump: none, the targets step there
  hold      `hold` s at the pose's target
  settle    on until the joints are still at the pose (within `position` rad of it, slower than `speed` rad/s, for
            `time` s), or `timeout` s: then the run stops on the robot and goes on in the simulator, which says so
  ready     on the robot, with confirm: holding until the operator says go
  record    the command: q*, dq*, tau_ff, kp, kd per step
  finish    a move to the finish pose and a hold there (none: no finish)
  aborted   the safety monitor stopped the run (safety.py): the damping command was sent
  stop      right after the command: each joint's speed falls to 0 along a min-jerk curve (no jump in speed), the
            feed-forward torque fades out and the gains go back to the actuator's; then a hold there (stop_path)
  release   at the very end: kp falls to 0, kd kept at least at the damping; the joints are let go gently

The order: approach, hold, settle, ready, record, stop, finish, release (the indices of PHASES are kept as they were:
the new phases come last).

Every tick: the state is read (sample k is the state before step k, as PACE's data_collection.py records), the
command for it chosen, the monitor checks both, the recorder keeps them, the backend applies the command. A backend:

    state() -> {"q": recorded angle, "q_enc": the controller's angle, "dq", "tau" (last applied or measured), ...}
    apply({"q", "dq", "tau", "kp", "kd"}) -> extras of this step ({"stop": True} ends the run, e.g. a blow-up)
    damp(kd)                                 kp = 0, kd: what the robot does when the monitor stops it

The plan (built by commands.py: plan()):

    {"dt", "joints", "start" (recorded frame: where a simulator puts the robot), "pose" (the pose's target: the
     controller's frame, for settle), "kp", "kd" (the gains outside the command),
     "approach": {"to", "ramp", "max_speed", "profile", "jump"}, "hold": s, "settle": {...} | None,
     "confirm": bool, "record": {"q", "dq", "tau", "kp", "kd"}, each (steps, joints),
     "stop": {"time", "max_accel" | None, "hold", "release"} | None,
     "finish": {"to" | None, "time", "max_speed", "profile", "hold"}, "safety": Monitor's config, "damping": kd,
     "view": {"robot", "ns", "live", "shift"} (optional: the studio's live view, view.py)}

The result: every recorded array (steps, joints), "phase" (index into PHASES), "k0" (the first record step),
"events" (what happened when), "trips" (the monitor's), "completed" (the record phase ran to its end).
"""

from __future__ import annotations

import time

import numpy as np

from dryrun.safety import Monitor
from dryrun.waves import profile as _profile

PHASES = ["approach", "hold", "settle", "ready", "record", "finish", "aborted", "stop", "release"]
CHANNELS = ("q", "dq", "tau", "kp", "kd")  # a low-level joint command
NAMES = {"q": "target", "dq": "dq_target", "tau": "tau_ff", "kp": "kp", "kd": "kd"}  # their names in the recording


def move(a: np.ndarray, b: np.ndarray, dt: float, ramp: float = 0.0, max_speed: float | None = None,
         profile: str = "cosine", jump: bool = False) -> np.ndarray:
    """Targets from a to b: (steps, joints), the last one before b. jump: none."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if jump:
        return np.empty((0, len(b)))
    T = float(ramp)
    if max_speed:
        T = max(T, float(np.max(np.abs(b - a))) / float(max_speed))
    n = int(round(T / dt))
    w = _profile(np.arange(n) / max(1, n), profile)
    return a + w[:, None] * (b - a)


def stop_path(q: np.ndarray, dt: float, time: float = 0.0, max_accel: float | None = None,
              lower=None, upper=None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """From the command's targets q (steps, joints) to rest: (targets, speeds, fade), each (n, ...), the first one the
    tick after the command's last. The speed at the end v falls as v (1 - s(u)), s the min-jerk curve 10u^3 - 15u^4 +
    6u^5, over T = max(time, 1.875 |v| / max_accel); the target is its integral, so it goes on v T / 2 and stops.
    max_accel None: the command's own peak acceleration. fade (n,): 1 - s, for the torque and the gains. The
    targets are kept within [lower, upper]."""
    q = np.atleast_2d(np.asarray(q, float))
    nj = q.shape[1]
    v = (q[-1] - q[-2]) / dt if len(q) > 1 else np.zeros(nj)
    if max_accel is None:
        acc = np.abs(np.diff(q, 2, axis=0)).max() / dt ** 2 if len(q) > 2 else 0.0
        max_accel = acc if acc > 1e-6 else 10.0
    T = max(float(time), 1.875 * float(np.max(np.abs(v))) / float(max_accel), dt)
    n = int(np.ceil(T / dt))
    T = n * dt
    u = np.arange(1, n + 1) / n
    s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
    S = 2.5 * u ** 4 - 3 * u ** 5 + u ** 6  # the integral of s from 0 to u
    targets = q[-1] + np.outer(T * (u - S), v)
    speeds = np.outer(1 - s, v)
    if lower is not None and upper is not None:
        lo, hi = np.asarray(lower, float), np.asarray(upper, float)
        lo, hi = np.where(np.isfinite(lo), lo, -np.inf), np.where(np.isfinite(hi), hi, np.inf)
        lo, hi = np.minimum(lo, q[-1]), np.maximum(hi, q[-1])  # never pulled back across: only not further out
        clipped = (targets < lo) | (targets > hi)
        targets = np.clip(targets, lo, hi)
        speeds[clipped] = 0.0
    return targets, speeds, 1 - s


class Recorder:
    """Rows of named arrays; arrays at the end (missing values: nan)."""

    def __init__(self):
        self.rows: list[dict] = []

    def add(self, **kw) -> dict:
        self.rows.append(kw)
        return kw

    def arrays(self) -> dict:
        keys = []
        for r in self.rows:
            keys += [k for k in r if k not in keys]
        out = {}
        for k in keys:
            ref = next(np.asarray(r[k]) for r in self.rows if k in r and r[k] is not None)
            if ref.dtype.kind not in "fiub":
                continue
            blank = np.full(ref.shape, np.nan)
            out[k] = np.array([np.asarray(r[k], float) if r.get(k) is not None else blank for r in self.rows])
        return out


def _schedule(plan: dict, ctx: dict, ready, log):
    """(phase, command) per tick; reads ctx["state"] (the latest state) and writes ctx["events"]."""
    dt, nj = plan["dt"], len(plan["joints"])
    zero = np.zeros(nj)
    kp, kd = np.broadcast_to(np.asarray(plan["kp"], float), (nj,)), np.broadcast_to(np.asarray(plan["kd"], float), (nj,))
    hold_cmd = lambda q: {"q": np.asarray(q, float), "dq": zero, "tau": zero, "kp": kp, "kd": kd}  # noqa: E731
    ev = ctx["events"]
    to = np.asarray(plan["approach"]["to"], float)
    ap = plan["approach"]
    for q in move(ctx["state"]["q_enc"], to, dt, ap.get("ramp", 0.0), ap.get("max_speed"), ap.get("profile", "cosine"),
                  ap.get("jump", False)):
        yield "approach", hold_cmd(q)
    ev.append({"event": "at_pose", "step": ctx["k"]})
    for _ in range(int(round(plan.get("hold", 0.0) / dt))):
        yield "hold", hold_cmd(to)
    st = plan.get("settle")
    if st:
        pose = np.asarray(plan["pose"], float)
        need, still, t0 = int(round(st["time"] / dt)), 0, ctx["k"]
        while still < need:
            if (ctx["k"] - t0) * dt > st["timeout"]:
                s = ctx["state"]
                off = np.abs(np.asarray(s["q_enc"]) - pose)
                i = int(np.argmax(off))
                ev.append({"event": "settle_timeout", "step": ctx["k"], "joint": plan["joints"][i],
                           "position": float(off[i]), "speed": float(np.max(np.abs(s["dq"]))),
                           "text": f"not still at the pose after {st['timeout']:g} s: {plan['joints'][i]} "
                                   f"{off[i]:.3f} rad from it, speeds up to {np.max(np.abs(s['dq'])):.3f} rad/s"})
                if ctx["hardware"]:
                    ctx["abort"] = "settle_timeout"
                    return
                break
            s = ctx["state"]
            ok = ((st["position"] is None or np.max(np.abs(np.asarray(s["q_enc"]) - pose)) < st["position"])
                  and np.max(np.abs(s["dq"])) < st["speed"])
            still = still + 1 if ok else 0
            yield "settle", hold_cmd(to)
        else:
            ev.append({"event": "settled", "step": ctx["k"], "after": (ctx["k"] - t0) * dt})
    if plan.get("confirm") and ready is not None:
        ev.append({"event": "waiting", "step": ctx["k"]})
        log("at the pose: waiting for the operator to start the recording")
        while not ready():
            yield "ready", hold_cmd(to)
        ev.append({"event": "confirmed", "step": ctx["k"]})
    rec = plan["record"]
    n = len(rec["q"])
    ctx["k0"] = ctx["k"]
    for i in range(n):
        yield "record", {c: np.asarray(rec[c][i], float) for c in CHANNELS}
    ctx["completed"] = True
    last = np.asarray(rec["q"][-1], float) if n else to
    stp = plan.get("stop")
    if stp and n:
        sf = plan.get("safety") or {}
        m = float(sf.get("position_margin") or 0.0)
        lo = np.asarray(sf["lower"], float) + 2 * m if sf.get("lower") is not None else None
        hi = np.asarray(sf["upper"], float) - 2 * m if sf.get("upper") is not None else None
        tail = np.asarray(rec["q"][-3:] if n > 2 else rec["q"], float)
        if stp.get("max_accel") is None:  # the command's own peak acceleration, over all of it
            qa = np.asarray(rec["q"], float)
            acc = np.abs(np.diff(qa, 2, axis=0)).max() / dt ** 2 if n > 2 else 0.0
            stp = {**stp, "max_accel": acc if acc > 1e-6 else 10.0}
        qs, vs, fade = stop_path(tail, dt, stp.get("time", 0.0), stp["max_accel"], lo, hi)
        tau_end = np.asarray(rec["tau"][-1], float)
        kp_end, kd_end = np.asarray(rec["kp"][-1], float), np.asarray(rec["kd"][-1], float)
        for q, v, f in zip(qs, vs, fade):
            yield "stop", {"q": q, "dq": v, "tau": f * tau_end, "kp": kp + f * (kp_end - kp), "kd": kd + f * (kd_end - kd)}
        last = qs[-1]
        ev.append({"event": "stopped", "step": ctx["k"], "after": len(qs) * dt,
                   "text": f"at rest {len(qs) * dt:.2f} s after the command, at most "
                           f"{np.max(np.abs(qs[-1] - rec['q'][-1])):.3f} rad on from its last target"})
        for _ in range(int(round(stp.get("hold", 0.0) / dt))):
            yield "stop", hold_cmd(last)
    fin = plan.get("finish") or {}
    if fin.get("to") is not None:
        b = np.asarray(fin["to"], float)
        for q in move(last, b, dt, fin.get("time", 0.0), fin.get("max_speed"), fin.get("profile", "cosine")):
            yield "finish", hold_cmd(q)
        for _ in range(int(round(fin.get("hold", 0.0) / dt))):
            yield "finish", hold_cmd(b)
        last = b
    r = (stp or {}).get("release") or 0.0
    if r > 0 and (n or fin.get("to") is not None):
        damping = np.maximum(kd, np.broadcast_to(np.asarray(plan.get("damping", 0.0), float), (nj,)))
        m = int(round(r / dt))
        for i in range(m):
            w = 0.5 * (1 + np.cos(np.pi * (i + 1) / m))  # 1 to 0, gently at both ends
            yield "release", {"q": last, "dq": zero, "tau": zero, "kp": w * kp, "kd": kd + (1 - w) * (damping - kd)}
        ev.append({"event": "released", "step": ctx["k"]})

def run(backend, plan: dict, ready=None, log=print, hardware: bool = False, guard=None) -> dict:
    """Run the plan on the backend. ready(): True when the operator says go (hardware, confirm). hardware: a settle
    timeout stops the run; the monitor enforces unless the plan's safety says otherwise. guard: the collision guard
    (analysis/model.py Guard) the monitor checks every tick."""
    dt = float(plan["dt"])
    names = plan["joints"]
    mon = Monitor({**(plan.get("safety") or {})}, names, dt, guard)
    damping = np.broadcast_to(np.asarray(plan.get("damping", 1.0), float), (len(names),))
    rec = Recorder()
    ctx = {"state": None, "events": [], "k": 0, "k0": None, "completed": False, "abort": None, "hardware": hardware}
    gen = None
    watch = None
    if plan.get("view"):  # the studio's live view (view.py); never stops the run
        from dryrun.view import Watch

        watch = Watch(plan["view"], names, dt, log, plan.get("name", ""), plan["view"].get("on") or
                      ("hardware" if hardware else "mujoco"))
    wall0 = time.perf_counter()
    try:
        while True:
            st = backend.state()
            ctx["state"] = st
            if gen is None:
                gen = _schedule(plan, ctx, ready, log)
            try:
                phase, cmd = next(gen)
            except StopIteration:
                if ctx["abort"]:
                    backend.damp(damping)
                break
            k = ctx["k"]
            if watch is not None:  # this tick's angles and phase to the studio (and the pace when live)
                watch.phase(phase)
                watch(k, st)
            t = (k - ctx["k0"]) * dt if ctx["k0"] is not None else None
            trips = mon.check(k, t if t is not None else np.nan, phase, st, cmd)
            if trips and watch is not None:
                watch.trip(trips[0]["text"], mon.enforce)
            row = rec.add(phase=PHASES.index(phase), **{NAMES[c]: cmd[c] for c in CHANNELS},
                          **{a: v for a, v in st.items() if a != "extra"}, **(st.get("extra") or {}))
            if trips and mon.enforce:
                row["phase"] = PHASES.index("aborted")
                ctx["abort"] = trips[0]["kind"]
                log(f"safety: {trips[0]['text']}: stopping")
                backend.damp(damping)
                break
            extra = backend.apply(cmd) or {}
            stop = extra.pop("stop", False)
            row.update(extra)
            ctx["k"] += 1
            if stop:
                ctx["abort"] = ctx["abort"] or "backend"
                break
            if ctx["abort"]:
                backend.damp(damping)
                break
    except KeyboardInterrupt:
        ctx["abort"] = "operator"
        log("stopped by the operator: damping")
        backend.damp(damping)
    if watch is not None:
        watch.close(ctx["k"], ctx["state"], ctx["abort"])
    out = rec.arrays()
    out.update({"k0": ctx["k0"], "events": ctx["events"], "trips": mon.trips, "completed": ctx["completed"],
                "abort": ctx["abort"], "safety": mon.config(), "wall_total": time.perf_counter() - wall0,
                "phases": PHASES})
    return out
