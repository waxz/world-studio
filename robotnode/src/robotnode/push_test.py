"""The push test: the arm in the simulator, holding still under its controller, pushed on the tool by a known force for a while,
then let go; how the tool answers, in each control mode. The simulation shows what the Drive study's equations predict (back-drivability,
the give), on the same arm and controller the studio runs, as a curve one can read: how far the tool gives, how fast, whether it
comes back.

  position    the controller holds the joints (the config's kp, kd and the friction compensation): the tool gives what the joints'
              springs let it, J kp^-1 J^T F, and comes back
  impedance   cartesian_impedance at the given stiffness K and damping D: the tool gives F / K along the push, with the time
              constant D / K, and comes back
  free        cartesian_impedance with K = 0 and a light damping (FREE_DAMPING; hand guiding: gravity carried, the drives' friction compensated as the arm moves):
              the push moves the arm, slowed by the joints' damping and what friction is left: the back-drivability as felt by a hand

Each mode runs in a fresh simulator (MuJoCo, as the runner builds it): the live arm is not touched."""
from __future__ import annotations

import copy

import numpy as np

MODES = ("position", "impedance", "free")
FREE_DAMPING = [5.0, 5.0, 5.0, 0.05, 0.05, 0.05]   # N s/m, N m s/rad: the free mode's (the controller wants some: the arm would run)


def _body_for(robot, kin, tip: str):
    """The simulator body that carries the tip frame (fixed links are merged into their parent) and the tip's point in it."""
    model = kin.model
    fid = model.getFrameId(tip)
    names = []
    while fid is not None and fid < len(model.frames):
        names.append(model.frames[fid].name)
        parent = model.frames[fid].parentFrame
        fid = None if parent == fid else parent
    for name in names:
        try:
            robot.link_frame(name)
            return name
        except KeyError:
            continue
    raise KeyError(f"no simulator body carries {tip}")


def _predicted_give(kin, q, kp, u, F, K=None) -> float:
    """The give (m) along u under the force F u: J kp^-1 J^T (the joints' springs) for position; 1 / K along u for impedance."""
    if K is not None:
        k = np.asarray(K[:3], float)
        return float(F * np.sum(u * u / np.maximum(k, 1e-9)))
    J = kin.jacobian(q)[:3]
    C = J @ np.diag(1.0 / np.maximum(np.asarray(kp, float), 1e-9)) @ J.T
    return float(F * u @ C @ u)


def push_test(cfg, force: float = 10.0, direction=(0.0, 0.0, -1.0), modes=MODES, push: float = 2.0, after: float = 2.0,
              ramp: float = 0.05, stiffness=None, damping=None, settle: float = 1.5, dt: float = 0.004, log=None,
              profile: str = "step", freq: float = 1.0, prepare=None) -> dict:
    """Push the tool with `force` N along `direction` (the world frame) for `push` s, then let go for `after` s, in each mode; the force over time: `profile` (the disturb task's: step, smooth, sine, sine_pos at `freq` Hz).
    Returns {"t": times, "modes": {mode: {"along": mm along the push, "side": mm square to it, "speed": mm/s, "summary": {...}}},
    "force": the applied force over time (N), "direction", "tool": the tool's place (m)}. prepare(runner, kin, tip): called on each fresh
    simulator before it runs (the benchmark's imperfections: robotnode.benchmark.imperfect); the motion is measured on the true joint angles."""
    from linkmsg import TaskStatus  # noqa: F401  (the bus' message types, loaded with the runner)

    from robotnode.control import ControllerNode
    from robotnode.control.compliance import DEFAULTS
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot
    from robotnode.runner.base import PROFILES, disturb_gain
    from robotnode.tasks import TaskClient

    if profile not in PROFILES:
        raise ValueError(f"profile {profile}: one of {', '.join(PROFILES)}")
    u = np.asarray(direction, float)
    if u.shape != (3,) or not np.linalg.norm(u) > 0:
        raise ValueError("direction: 3 numbers, not all zero")
    u = u / np.linalg.norm(u)
    force = float(force)
    K = np.asarray(stiffness if stiffness is not None else DEFAULTS["stiffness"], float)
    D = np.asarray(damping if damping is not None else DEFAULTS["damping"], float)
    quiet = log or (lambda *a: None)
    out = {"direction": u.tolist(), "force_n": force, "push_s": push, "after_s": after, "stiffness": K.tolist(), "damping": D.tolist(), "modes": {},
           "profile": profile, "freq": float(freq), "joints": list(cfg.robot.joints)}
    for mode in modes:
        if mode not in MODES:
            raise ValueError(f"mode {mode}: one of {', '.join(MODES)}")
        c = copy.deepcopy(cfg)
        c.runner.speed = 0.0
        c.runner.kind = "mujoco"   # (Isaac's or the hardware's config: the same arm and drives in MuJoCo)
        c.controller.kind = "teleop"
        c.controller.record_dir = ""
        bus = Bus()
        runner = Runner(c, make_robot(c, quiet), bus=bus, log=quiet)
        node = ControllerNode(c, bus=bus, log=quiet)
        client = TaskClient(c, bus)
        ctrl = node.ctrl
        kin = ctrl.kin(ctrl.tip)
        if prepare is not None:
            prepare(runner, kin, ctrl.tip)
        truth = getattr(runner.robot, "true_state", runner.robot.state)   # (the encoders' reading may be coarser than the arm)
        runner.run(duration=0.5, poll=node.poll)
        client.start("teleop")
        runner.run(duration=0.3, poll=node.poll)
        if mode != "position":
            k, d = (K, D) if mode == "impedance" else (np.zeros(6), np.asarray(FREE_DAMPING))
            cid = client.start("compliance", mode="cartesian_impedance", stiffness=k.tolist(), damping=d.tolist())
        runner.run(duration=settle, poll=node.poll)
        if mode != "position":
            task = ctrl.board.tasks.get(cid) if hasattr(ctrl.board, "tasks") else None
            if not ctrl.comp.active:
                why = (task or {}).get("message") or ctrl.message or "the controller refused the mode"
                out["modes"][mode] = {"refused": why}
                continue
        q0 = truth()[1].copy()
        p0, _ = kin.tip_pose(q0)
        body = _body_for(runner.robot, kin, ctrl.tip)
        o, R, _ = runner.robot.link_frame(body)
        point = (R.T @ (p0 - o)).tolist()
        T, A, S, V, Fa, Q, P = [], [], [], [], [], [], []
        t0 = truth()[0]
        client.start("disturb", link=body, force=(force * u).tolist(), point=point, duration=push, ramp=ramp,
                     profile=profile, freq=float(freq))
        n = int(round((push + after) / dt))
        last = p0
        for _ in range(n):
            runner.run(duration=dt, poll=node.poll)
            t = truth()[0] - t0
            q = truth()[1]
            p, _ = kin.tip_pose(q)
            Q.append(np.round(q, 5).tolist())
            P.append(np.round(p, 5).tolist())
            d_ = p - p0
            T.append(t)
            A.append(float(d_ @ u) * 1e3)
            S.append(float(np.linalg.norm(d_ - (d_ @ u) * u)) * 1e3)
            V.append(float(np.linalg.norm(p - last) / dt) * 1e3)
            last = p
            Fa.append(force * disturb_gain(profile, t, push, ramp, freq) if t < push else 0.0)
        T, A = np.asarray(T), np.asarray(A)
        on = T <= push
        tail = (T > push - 0.35) & (T < push - 0.1)   # the end of the push, before the release
        sine = profile.startswith("sine")
        if sine:   # no steady give: the mean over the push's second half (whole swings, more or less)
            tail = (T > push / 2) & (T < push - ramp)
        steady = float(A[tail].mean()) if np.any(tail) else float(A[on][-1])
        peak = float(A[on].max()) if np.any(on) else 0.0
        outside = np.nonzero(on & (T < push - ramp - 0.02) & (np.abs(A - steady) > max(0.05 * abs(steady), 0.05)))[0]   # last time it was more than 5 % off
        settle_s = float(T[outside[-1]]) if outside.size else 0.0
        back = float(A[-1])
        kp = ctrl._base_gains()[0]
        pred = None if mode == "free" else _predicted_give(kin, q0, kp, u, force, K if mode == "impedance" else None) * 1e3
        tau = None if mode != "impedance" else float(np.sum(u * u * D[:3]) / max(np.sum(u * u * K[:3]), 1e-9))
        moving_tail = np.asarray(V)[tail]
        summary = {
            "give_mm": round(steady, 3), "predicted_mm": None if pred is None else round(pred, 3),
            "peak_mm": round(peak, 3), "overshoot_pct": None if sine else round(100 * (peak - steady) / steady, 1) if steady > 1e-6 else 0.0,
            "settle_s": None if sine else round(settle_s, 3), "time_constant_s": None if tau is None else round(tau, 3),
            "stiffness_n_per_mm": round(force / steady, 3) if steady > 1e-6 else None,
            "speed_end_mm_s": round(float(moving_tail.mean()), 2) if moving_tail.size else None,
            "left_after_mm": round(back, 3), "side_mm": round(float(np.max(S)), 3),
            "swing_mm": round(float(np.ptp(A[(T > push / 2) & on])) / 2, 3) if np.any((T > push / 2) & on) else 0.0,
        }
        if mode == "free":
            summary["moved"] = bool(steady > 1.0)
        out["modes"][mode] = {"along": np.round(A, 4).tolist(), "side": np.round(S, 4).tolist(), "speed": np.round(V, 2).tolist(), "summary": summary,
                             "q": Q, "tool_xyz": P}
        out["t"] = np.round(T, 4).tolist()
        out["force"] = np.round(Fa, 3).tolist()
        out["tool"] = p0.tolist()
        out["body"] = body
        runner.close() if hasattr(runner, "close") else None
    return out


MARK = "@@push_test@@"


def main() -> None:
    """python -m robotnode.push_test < {"config": the robot's config file, "args": push_test's keywords}: the result as JSON on stdout.
    A process of its own: the studio runs the test there, so its own threads (the live simulation, the web server) do not starve it."""
    import json
    import sys

    from robotnode.config import load

    req = json.load(sys.stdin)
    out = push_test(load(req["config"]), **req.get("args", {}))
    sys.stdout.write("\n" + MARK + json.dumps(out) + "\n")   # (after the marker: anything a library printed before stays out of the JSON)


if __name__ == "__main__":
    main()

