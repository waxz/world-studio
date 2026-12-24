"""The benchmark: the tests that say how well the arm is controlled, each reproducible in one call, with numbers to compare run to run.

  repeatability   ISO 9283 pose repeatability: the tool sent back to one pose from 60 mm away in different directions, settled;
                  RP = mean distance from the returns' centre + 3 sigma, AP = that centre to the target
  tracking        point-to-point moves (the joint planner and straight lines): how far the tool strays from the planned path while
                  moving, and from the target once there
  push_step       the push test with a step: the tool's give under impedance against F / K, the overshoot, the settling, what is left
  push_sine       the push test with a 1 Hz sine: the swing under impedance against F / K (the damping's share shows as less swing)
  design          the arm and its drives alone, no controller (robotnode/design_tests.py): the torque budget (rated, peak), the payload over the
                  reach, the push that back-drives it, the time and path to stop
  cd_load, cd_stop, cd_speed, cd_touch, cd_price
                  the co-design metrics, a bench a module: the body and its position gains together at a job (robotnode/codesign.py): load and
                  press force over a work zone; the stop with the load; the highest speed that still stops; smallest force felt and first peak of
                  a hit; the motors' price. codesign: all in one run
  sim_load, sim_stop, sim_speed, sim_touch
                  the same questions put to a simulated arm, and how well the equations agree with it, pose by pose (robotnode/codesign_sim.py)
  ik              closed-form against numeric inverse kinematics over poses sampled in the joint ranges: the same joints, and the time

Each runs in a fresh simulator (MuJoCo) of the robot's config, fixed seeds and fixed parameters: the same config gives the same numbers,
so a change (a gain, the friction compensation, a new drive) shows as a change here. A result: {"bench", "metrics": {key: {"value", "unit",
"better": "lower" | "higher", "label"}}, "seconds", "params"}. python -m robotnode.benchmark < {"config", "bench"}: the same, as JSON.
"""
from __future__ import annotations

import copy
import time

import numpy as np

from robotnode.codesign import PARTS

BENCHES = {
    "repeatability": "Repeatability (ISO 9283): back to one pose, 12 times",
    "tracking": "Path tracking: 6 moves, joint and straight-line paths",
    "push_step": "Push test, step: give, overshoot, settling",
    "push_sine": "Push test, 1 Hz sine: swing against prediction",
    "ik": "Inverse kinematics: closed form against numeric",
    **{f"cd_{k}": f"{p['title']}: {p['asks'][0].lower()}{p['asks'][1:]}" for k, p in PARTS.items()},
    **{f"sim_{k}": f"{PARTS[k]['title']}, simulated, against the equations" for k in ("load", "stop", "speed", "touch")},
    "design": "Design tests: torque budget, payload over the reach, back-drive, safe stop",
}


def _m(value, unit, better, label, pm=None):
    """pm: one standard deviation of the value (what other poses drawn would change), where it is known."""
    out = {"value": None if value is None else float(value), "unit": unit, "better": better, "label": label}
    return out if pm is None else {**out, "pm": float(pm)}


# What a real arm has and the simulator leaves out, the same for every design: without them a design whose controller's model is the
# simulator's own (the feed-forward) and whose drives have no friction comes back to within a nanometre, and the numbers say nothing.
#   payload_kg: a mass on the tool the controller's model does not know (a gripper, a part, the cable): the feed-forward is that much off
#   delay, noise, noise_dq, encoder_bits: what the controller reads, as from a real drive (runner.sensor, runner/sensor.py): late (s),
#   noisy (rad, rad/s), rounded to 2 pi / 2^bits. They replace the design's own (its actuator's sensor:), so every design reads the
#   same. The motion is measured on the true angles, with the design's own geometry errors (its actuator's backlash and
#   microstep_error: robotnode/geometry_errors.py; they are the hardware's, so they stay the design's).
#   delay 1 ms: six drives on one CAN bus at 1 Mbit/s, MIT frames: a command and its reply ~0.26 ms a drive (8-byte frames, ~130 bits with
#   the stuffing), ~1.6 ms for the six, the replies on average about half of that old, plus a USB-CAN adapter's ~0.2-1 ms. (EtherCAT:
#   ~0.25-0.5 ms.) The state reaches the controller at runner.publish_every (250 Hz: 0-4 ms old already, as a real 250 Hz loop's): the
#   delay is the bus' on top of that.
CONDITIONS = {"payload_kg": 0.1, "delay": 0.001, "noise": 1e-4, "noise_dq": 0.01, "encoder_bits": 14}
LIMITS = {"payload_kg": (0.0, 5.0), "delay": (0.0, 0.05), "noise": (0.0, 0.01), "noise_dq": (0.0, 1.0), "encoder_bits": (0, 24)}


def conditions(over: dict | None = None) -> dict:
    """CONDITIONS with `over`'s values (checked against LIMITS)."""
    out = dict(CONDITIONS)
    for k, v in (over or {}).items():
        if k not in CONDITIONS:
            raise ValueError(f"condition {k}: one of {', '.join(CONDITIONS)}")
        x = float(v)
        lo, hi = LIMITS[k]
        if not (np.isfinite(x) and lo <= x <= hi):
            raise ValueError(f"condition {k}: {lo} to {hi}")
        out[k] = int(x) if k == "encoder_bits" else x
    if out["encoder_bits"] and out["encoder_bits"] < 4:
        raise ValueError("condition encoder_bits: 0 (exact) or 4 to 24")
    return out


def _conditioned(cfg, cond: dict):
    """A copy of cfg whose runner reads the joints as cond says (runner.sensor), in place of the config's own sensor model."""
    c = copy.deepcopy(cfg)
    # every key, the zeros too: they replace the design's own (the actuator's sensor:) key by key
    c.runner.sensor = {k: cond.get(k, 0) for k in ("delay", "noise", "noise_dq", "encoder_bits")}
    c.runner.sensor["noise_tau"] = 0
    c.runner.sensor["seed"] = 0
    return c


def imperfect(runner, kin, tip: str, payload_kg: float = CONDITIONS["payload_kg"]) -> None:
    """The unknown mass at the tool point on a fresh simulator, before it runs (its body's centre of mass moved towards the point);
    robot.true_state: the true angles, to measure with (the runner's sensor model changes only what the controller reads), the links
    where they really are (the actuator's backlash, microstep_error: robotnode/geometry_errors.py)."""
    from robotnode.geometry_errors import GeometryErrors
    from robotnode.push_test import _body_for

    robot = runner.robot
    geo = GeometryErrors(robot.act_cfg) if hasattr(robot, "act_cfg") else None
    if geo is not None and geo.active:
        runner.watchers.append(geo.observe)     # the play's side follows the arm as it moves
        robot.true_state = lambda: geo.apply(robot.state())
    else:
        robot.true_state = robot.state
    if payload_kg > 0 and hasattr(robot, "m"):
        mj = robot.mj
        body = _body_for(robot, kin, tip)
        b = mj.mj_name2id(robot.m, mj.mjtObj.mjOBJ_BODY, f"{robot.ns}/{body}")
        mj.mj_forward(robot.m, robot.d)
        o, R, _ = robot.link_frame(body)
        p_tip = R.T @ (kin.tip_pose(robot.state()[1])[0] - o)          # the tool point in the body's frame
        m0, c0 = float(robot.m.body_mass[b]), robot.m.body_ipos[b].copy()
        m1 = m0 + payload_kg
        c1 = (m0 * c0 + payload_kg * p_tip) / m1
        # the point mass's inertia about the new centre (in the body's inertial frame, close enough to diagonal for a small mass)
        Ri = np.zeros(9)
        mj.mju_quat2Mat(Ri, robot.m.body_iquat[b])
        Ri = Ri.reshape(3, 3)
        d0, d1 = Ri.T @ (c0 - c1), Ri.T @ (p_tip - c1)
        I = robot.m.body_inertia[b].copy() + m0 * (d0 @ d0 - d0 ** 2) + payload_kg * (d1 @ d1 - d1 ** 2)
        robot.m.body_mass[b], robot.m.body_ipos[b], robot.m.body_inertia[b] = m1, c1, I
        qpos, qvel, act = robot.d.qpos.copy(), robot.d.qvel.copy(), robot.d.act.copy()
        mj.mj_setConst(robot.m, robot.d)       # (it puts the model at its zero pose in d: the arm's state put back)
        robot.d.qpos[:], robot.d.qvel[:], robot.d.act[:] = qpos, qvel, act
        mj.mj_forward(robot.m, robot.d)


def _sim(cfg, cond: dict | None = None):
    """A fresh simulator, its runner, controller and task client, the CONDITIONS on it; a teleop task running, the arm settled.
    runner.robot.true_state: the true angles, to measure with."""
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot
    from robotnode.tasks import TaskClient

    cond = cond or CONDITIONS
    c = _conditioned(cfg, cond)
    c.runner.speed = 0.0
    c.runner.kind = "mujoco"
    c.controller.kind = "teleop"
    c.controller.record_dir = ""
    quiet = lambda *a: None  # noqa: E731
    bus = Bus()
    runner = Runner(c, make_robot(c, quiet), bus=bus, log=quiet)
    node = ControllerNode(c, bus=bus, log=quiet)
    client = TaskClient(c, bus)
    imperfect(runner, node.ctrl.kin(node.ctrl.tip), node.ctrl.tip, cond["payload_kg"])
    runner.run(duration=1.0, poll=node.poll)
    client.start("teleop")
    runner.run(duration=0.5, poll=node.poll)
    return runner, node


def _not_stopped(runner) -> None:
    """The arm stopped by its collision guard ignores every command: it "returns" to the same point each time, a perfect score for standing still."""
    if getattr(runner, "tripped", False):
        a, b = runner.hits[0]["pair"]
        raise ValueError(f"the arm was stopped by its self-collision guard during the test ({a} - {b}): no result")


def bench_repeatability(cfg, cond=None, n: int = 12, away: float = 0.06, seed: int = 1) -> dict:
    runner, node = _sim(cfg, cond)
    ctrl = node.ctrl
    kin = ctrl.kin(ctrl.tip)
    p0, R0 = kin.tip_pose(runner.robot.true_state()[1])
    rng = np.random.default_rng(seed)
    got, rot = [], []
    for _ in range(n):
        d = rng.normal(size=3)
        if not ctrl.set_target(p0 + away * d / np.linalg.norm(d), R0):
            continue
        runner.run(duration=2.0, poll=node.poll)
        ctrl.set_target(p0, R0)
        runner.run(duration=2.5, poll=node.poll)
        p, R = kin.tip_pose(runner.robot.true_state()[1])
        got.append(p)
        rot.append(float(np.degrees(np.linalg.norm(kin.pin.log3(R0.T @ R)))))
    _not_stopped(runner)
    got = np.array(got)
    bc = got.mean(0)
    dist = np.linalg.norm(got - bc, axis=1)
    return {"metrics": {
        "rp_mm": _m((dist.mean() + 3 * dist.std()) * 1e3, "mm", "lower", "repeatability RP"),
        "ap_mm": _m(np.linalg.norm(bc - p0) * 1e3, "mm", "lower", "accuracy AP (centre to target)"),
        "worst_mm": _m(np.linalg.norm(got - p0, axis=1).max() * 1e3, "mm", "lower", "worst return"),
        "turn_deg": _m(max(rot), "°", "lower", "worst turn"),
        "returns": _m(len(got), "", "higher", "returns reached"),
    }, "params": {"n": n, "away_m": away, "seed": seed}}


def bench_tracking(cfg, cond=None, step: float = 0.05) -> dict:
    runner, node = _sim(cfg, cond)
    ctrl = node.ctrl
    kin = ctrl.kin(ctrl.tip)
    p0, R0 = kin.tip_pose(runner.robot.true_state()[1])
    out = {}
    dt = 0.004
    for path in ("joint", "line"):
        stray, steady, rot = [], [], []
        p = p0.copy()
        for d in ([0, 0, step], [step, 0, 0], [0, -step, 0]):
            p = p + np.asarray(d, float)
            if not ctrl.set_target(p, R0, path=path):
                continue
            errs, last = [], []
            for i in range(int(3.0 / dt)):
                runner.run(duration=dt, poll=node.poll)
                q = runner.robot.true_state()[1]
                tool = kin.tip_pose(q)[0]
                errs.append(np.linalg.norm(tool - kin.tip_pose(ctrl.q)[0]) if ctrl.q is not None else 0.0)
                if i >= int(3.0 / dt) - 100:
                    last.append(tool - p)
            stray.append(max(errs))
            steady.append(np.linalg.norm(np.mean(last, axis=0)))
            rot.append(np.degrees(np.linalg.norm(kin.pin.log3(R0.T @ kin.tip_pose(runner.robot.true_state()[1])[1]))))
        ctrl.set_target(p0, R0, path=path)
        runner.run(duration=3.0, poll=node.poll)
        out[f"{path}_stray_mm"] = _m(max(stray) * 1e3, "mm", "lower", f"{path} path: largest stray from the plan")
        out[f"{path}_steady_mm"] = _m(max(steady) * 1e3, "mm", "lower", f"{path} path: error once there")
        out[f"{path}_turn_deg"] = _m(max(rot), "°", "lower", f"{path} path: turn once there")
    _not_stopped(runner)
    return {"metrics": out, "params": {"step_m": step, "moves": 3}}


def _push(cfg, profile: str, cond=None) -> dict:
    from robotnode.push_test import push_test

    force = 8.0
    cond = cond or CONDITIONS
    r = push_test(_conditioned(cfg, cond), force=force, direction=(1, 0, 0), modes=("position", "impedance"), push=2.0, after=1.5, profile=profile,
                  freq=1.0, ramp=0.05 if profile == "step" else 0.2,
                  prepare=lambda runner, kin, tip: imperfect(runner, kin, tip, cond["payload_kg"]))
    return r


def bench_push_step(cfg, cond=None) -> dict:
    r = _push(cfg, "step", cond)
    out = {}
    imp, pos = r["modes"].get("impedance", {}), r["modes"].get("position", {})
    if "summary" in imp:
        s = imp["summary"]
        out["imp_give_mm"] = _m(s["give_mm"], "mm", None, "impedance: give (8 N, 300 N/m)")
        out["imp_off_pct"] = _m(100 * abs(s["give_mm"] - s["predicted_mm"]) / abs(s["predicted_mm"]), "%", "lower", "impedance: off F ÷ K")
        out["imp_overshoot_pct"] = _m(s["overshoot_pct"], "%", "lower", "impedance: overshoot")
        out["imp_settle_s"] = _m(s["settle_s"], "s", "lower", "impedance: settles in")
        out["imp_left_mm"] = _m(abs(s["left_after_mm"]), "mm", "lower", "impedance: left after letting go")
    if "summary" in pos:
        s = pos["summary"]
        out["pos_give_mm"] = _m(s["give_mm"], "mm", "lower", "position: give (stiffer is less)")
        out["pos_overshoot_pct"] = _m(s["overshoot_pct"], "%", "lower", "position: overshoot")
        out["pos_settle_s"] = _m(s["settle_s"], "s", "lower", "position: settles in")
        out["pos_left_mm"] = _m(abs(s["left_after_mm"]), "mm", "lower", "position: left after letting go")
    refused = {m: v["refused"] for m, v in r["modes"].items() if "refused" in v}
    return {"metrics": out, "params": {"force_n": 8.0, "direction": "+x", "stiffness_n_m": 300, "damping_ns_m": 40}, "refused": refused}


def bench_push_sine(cfg, cond=None) -> dict:
    r = _push(cfg, "sine", cond)
    out = {}
    imp, pos = r["modes"].get("impedance", {}), r["modes"].get("position", {})
    if "summary" in imp:
        s = imp["summary"]
        out["imp_swing_mm"] = _m(s["swing_mm"], "mm", None, "impedance: swing ± (8 N at 1 Hz)")
        out["imp_swing_ratio"] = _m(s["swing_mm"] / s["predicted_mm"], "", None, "impedance: swing ÷ (F ÷ K)")
        out["imp_left_mm"] = _m(abs(s["left_after_mm"]), "mm", "lower", "impedance: left after")
    if "summary" in pos:
        s = pos["summary"]
        out["pos_swing_mm"] = _m(s["swing_mm"], "mm", "lower", "position: swing ±")
        out["pos_left_mm"] = _m(abs(s["left_after_mm"]), "mm", "lower", "position: left after")
    refused = {m: v["refused"] for m, v in r["modes"].items() if "refused" in v}
    return {"metrics": out, "params": {"force_n": 8.0, "freq_hz": 1.0}, "refused": refused}


def bench_ik(cfg, cond=None, n: int = 50, seed: int = 3) -> dict:
    from robotnode.control.kinematics import Kinematics

    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    lo, hi = np.maximum(np.asarray(kin.lower), -np.pi), np.minimum(np.asarray(kin.upper), np.pi)
    rng = np.random.default_rng(seed)
    layout = kin.closed.layout
    found = {"closed": 0, "numeric": 0}
    worst, t = 0.0, {"closed": 0.0, "numeric": 0.0}
    for _ in range(n):
        qt = rng.uniform(lo, hi)
        p, R = kin.tip_pose(qt)
        far = rng.uniform(lo, hi)
        pos_err = {}
        for m in ("closed", "numeric") if layout else ("numeric",):
            t0 = time.perf_counter()
            try:
                q, ep, er = kin.ik(p, R, far, method=m)
                found[m] += 1
                pos_err[m] = q
            except ValueError:
                pass
            t[m] += time.perf_counter() - t0
        if len(pos_err) == 2:   # the same pose by both: the tool's poses agree (the joints may be another of the arm's solutions)
            pa, Ra = kin.tip_pose(pos_err["closed"])
            pb, Rb = kin.tip_pose(pos_err["numeric"])
            worst = max(worst, float(np.linalg.norm(pa - pb)) * 1e3)
    # (the times depend on the machine and its load: for reference, not ranked)
    out = {"numeric_found": _m(found["numeric"], f"of {n}", "higher", "numeric: poses found"),
           "numeric_ms": _m(1e3 * t["numeric"] / n, "ms", None, "numeric: time a pose (this machine)")}
    if layout:
        out.update(closed_found=_m(found["closed"], f"of {n}", "higher", f"closed form ({layout}): poses found"),
                   closed_ms=_m(1e3 * t["closed"] / n, "ms", None, "closed form: time a pose (this machine)"),
                   gap_mm=_m(worst, "mm", "lower", "the two tools' poses apart (worst)"))
    return {"metrics": out, "params": {"n": n, "seed": seed, "layout": layout}}


def bench_design(cfg, cond=None) -> dict:
    """The design tests on cfg's URDF and drives. How far they agree with published arms: docs/design-validation/report.md."""
    from robotnode.control.kinematics import Kinematics
    from robotnode.design_tests import design_metrics
    from robotnode.drive_arch import backdrive_torque
    from robotnode.runner.mujoco import actuator

    a = actuator(cfg)
    kin = Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip)
    n = len(cfg.robot.joints)
    ratio = np.where(np.isfinite(a["ratio"]), a["ratio"], 1.0) if a.get("ratio") is not None else np.ones(n)
    eff = np.where(np.isfinite(a["efficiency"]), a["efficiency"], 1.0)
    rated = np.asarray(a["rated_torque"], float) if a.get("rated_torque") is not None else np.full(n, np.nan)
    known = bool(np.all(np.isfinite(rated)))
    d = design_metrics(kin, a["armature"], a["effort_limit"], rated if known else a["effort_limit"], backdrive_torque(a["friction"], ratio, eff, 0.02))
    m = {"payload_kg": _m(d["payload_kg"], "kg", "higher", "payload, peak torque, 90 % of poses"),
         "payload_far_kg": _m(d["payload_far_kg"], "kg", "higher", "payload at 80-100 % of the reach"),
         "own_weight_rated_pct": _m(d["own_weight_rated_pct"] if known else None, "%", "higher", "poses held within the rated torque, no load"),
         "gravity_peak_pct": _m(d["gravity_peak_pct"], "%", "lower", "own weight, share of the peak torque (worst)"),
         "push_easy_n": _m(d["push_easy_n"], "N", "lower", "back-drive push, easiest direction (unpowered)"),
         "push_hard_n": _m(d["push_hard_n"], "N", "lower", "back-drive push, hardest direction (unpowered)"),
         "tip_mass_kg": _m(d["tip_mass_kg"], "kg", "lower", "mass felt at the tool"),
         "stop_ms": _m(d["stop_ms"], "ms", "lower", "stop from 1 m/s at the tool (worst joint): time"),
         "stop_mm": _m(d["stop_mm"], "mm", "lower", "stop from 1 m/s at the tool (worst joint): path")}
    return {"metrics": m, "params": {"poses": 300, "accel": 2.0, "tool_speed": 1.0, "reach_m": round(d["reach_m"], 3)}}


def _drives(cfg, j: dict):
    """cfg's drives in the simulator (runner.mujoco.actuator), at the motors' full peak when the job says so, and cfg."""
    from robotnode.runner.mujoco import actuator

    if j["full_peak"]:
        cfg = copy.deepcopy(cfg)
        cfg.runner.actuator = {**(cfg.runner.actuator or {}), "current": 1.0}
    return cfg, actuator(cfg)


def _fill(a: dict, k: str, v: float, n: int) -> np.ndarray:
    return np.where(np.isfinite(a[k]), a[k], v) if a.get(k) is not None else np.full(n, float(v))


def design_of(cfg, j: dict) -> tuple:
    """What the co-design metrics measure of cfg at the job: (kin, urdf, joints, rotor inertia, peak torque, kp, kd, back-drive torque;
    0: its drives have no friction)."""
    from robotnode.actuator import command_kind
    from robotnode.control.kinematics import Kinematics
    from robotnode.drive_arch import backdrive_torque

    cfg, a = _drives(cfg, j)
    n = len(cfg.robot.joints)

    def gain(k):   # an MIT drive takes the controller's with every command; a joint without one there (NaN) keeps the drive's
        sent = getattr(cfg.controller, k, None) if command_kind(cfg.runner.actuator or {}) == "mit" else None
        sent = np.full(n, np.nan) if sent is None else np.broadcast_to(np.asarray(sent, float), n)
        return np.where(np.isfinite(sent), sent, np.asarray(a[k], float))

    every = lambda x: np.broadcast_to(np.asarray(x, float), n).copy()  # noqa: E731
    return (Kinematics(cfg.robot.urdf, list(cfg.robot.joints), cfg.robot.tip), cfg.robot.urdf, list(cfg.robot.joints), every(a["armature"]), every(a["effort_limit"]),
            every(gain("kp")), every(gain("kd")), np.where(np.isfinite(every(a["friction_stated"])), every(a["friction_stated"]),   # (stated at the joint, from rest: that is the back-drive torque)
                                                    every(backdrive_torque(a["friction"], _fill(a, "ratio", 1, n), _fill(a, "efficiency", 1, n), 0.02) if np.any(a["friction"]) else 0.0)))


def bench_sim(cfg, part: str, job: dict | None = None, sampling: dict | None = None) -> dict:
    """A module of the co-design metrics by simulation (robotnode/codesign_sim.py), against the equations at the same poses."""
    from robotnode import codesign as cd
    from robotnode import codesign_sim as cs

    j, s = cd.job(job), cd.sampling(sampling)
    kin, _, _, _, peak, kp, kd, B = design_of(cfg, j)
    if not np.all(np.isfinite(peak) & (peak > 0)):
        raise ValueError("co-design metrics: the drives need a torque limit on every joint (Drives card)")
    if part in ("stop", "speed") and not (np.all(np.isfinite(kp)) and np.all(np.isfinite(kd))):
        raise ValueError("co-design metrics: the design has no position gains (kp, kd)")
    r = cs.simulate(cfg, part, j, s["sim_poses"], cd.box_of(s))
    say = {"load_kg": ("kg", "higher", "load it moves"), "press_n": ("N", "higher", "force it can press with"), "reach_m": ("m", "higher", "reach, stretched out level"),
           "stop_load_mm": ("mm", "lower", f"stop with {j['load']:g} kg from {j['speed']:g} m/s"), "stop_empty_mm": ("mm", "lower", f"stop, empty hand, from {j['speed']:g} m/s"),
           "top_speed": ("m/s", "higher", f"highest speed that stops within {1e3 * j['stop_within']:g} mm, {j['load']:g} kg"),
           "push_n": ("N", "lower", "smallest force it feels, one direction a pose"), "hit_n": ("N", "lower", "first peak of a hit, one direction a pose")}
    notes = []
    if part == "touch" and not np.any(B > 0):
        notes.append("no smallest force: the drives' friction is 0 in this design, no real drive's is")
    if r["left_out"]:
        notes.append(f"{r['left_out']} of the poses left out: the arm cannot make the test's move there (near a singular pose)")
    if r["how"]["asked"] > len(r["poses"]) + r["left_out"]:
        notes.append(f"{len(r['poses']) + r['left_out']} poses, not {r['how']['asked']}: " + (f"no graphics card ({r['how']['why']}), and the processor tests them one by one" if "why" in r["how"] else "the work zone has no more"))
    uses = cd.PARTS[part]["job"]
    zone = {k: j[k] for k in ("zone_min", "zone_max")} if part == "touch" else {}   # (the simulated poses of touch are the zone's too)
    return {"metrics": {k: _m(r["check"][k]["simulation"], u, better, f"{label}, simulated") for k, (u, better, label) in say.items() if k in r["check"]},
            "check": r["check"], "poses": r["poses"], "job": {**{k: j[k] for k in uses}, **zone}, "notes": notes, "how": r["how"], "params": {"sim_poses": s["sim_poses"]}, "range": cd.tool_range(s),
            **({"feel": r["feel"]} if "feel" in r else {})}


def bench_codesign(cfg, cond=None, job: dict | None = None, parts=None, sampling: dict | None = None) -> dict:
    """The co-design metrics (robotnode/codesign.py) of cfg's URDF, drives and position gains at the job. parts: the modules (codesign.PARTS; none: all)."""
    from robotnode import actuator_library as lib
    from robotnode import codesign as cd

    j, parts, s = cd.job(job), tuple(cd.PARTS) if parts is None else tuple(parts), cd.sampling(sampling)
    kin, _, _, jref, peak, kp, kd, backdrive = design_of(cfg, j)
    cfg, a = _drives(cfg, j)
    n = len(cfg.robot.joints)
    fill = lambda k, v: _fill(a, k, v, n)  # noqa: E731
    r = cd.codesign_metrics(kin, jref, peak, fill("rated_torque", np.inf), backdrive, kp, kd, j, n=s["poses"], parts=parts, grid=s["grid"], box=cd.box_of(s))
    v, notes, price = r["values"], [], None
    if "price" in parts:
        ids = (cfg.runner.actuator or {}).get("motors")
        if ids:
            ms = lib.motors()
            miss = [i for i in ids if not ms.get(i, {}).get("price_usd")]
            if miss or len(ids) != n:
                notes.append(f"no price: {', '.join(miss) or 'one motor a joint is needed'}")
            else:
                price = sum(ms[i]["price_usd"] for i in ids)
        else:
            notes.append("no price: the actuator names no motors (motors: [ids of the actuator library])")
    extra = {k: r[k] for k in ("stops", "curve") if k in r}
    if "touch" in parts:
        rubs, guess = backdrive, not np.any(backdrive > 0)
        if guess:                                                         # (no friction given: a usual one, and the page says so)
            from robotnode.codesign_sim import usual_friction

            rubs = usual_friction(cfg)
        extra["feel"] = {**cd.feel(kin, rubs, cd.box_of(s)), "estimate": bool(guess and np.any(rubs > 0))}
        if np.any(rubs > 0):
            p = cd.push_maps(kin, rubs, s["poses"], grid=s["grid"], box=cd.box_of(s))
            m = p.pop("maps")
            for k, x in m.items():
                r["maps"][k] = {**r["maps"].get(k, {}), **x} if isinstance(x, dict) else r["maps"].get(k, x) if k in ("rmax", "zmax") else x
            extra["push"] = {**p, "estimate": bool(guess)}
    if "touch" in parts and not np.any(backdrive > 0):
        v["push_easy_n"] = v["push_hard_n"] = (None, None)
        notes.append("no smallest force: the drives' friction is 0 in this design, no real drive's is")
    if set(parts) != {"price"} and not np.any(a["armature"]):
        notes.append("the drives' rotor inertia is 0 in this design: its load, stop and hit look better than a real arm's")
    if {"load", "stop", "speed"} & set(parts):
        share = fill("current", 1)
        if not j["full_peak"] and np.any(share < 1):
            notes.append(f"torque limit: {100 * share.min():.0f} % of the motors' peak (the driver's current)")
        if j["full_peak"] and not any((cfg.runner.actuator or {}).get(k) is not None for k in ("motor_peak", "motor_torque")):
            notes.append("the full peak torque changes nothing here: this design gives its joints' torque limits, not its motors'")
    v["price_usd"] = (price, None)
    kg, sp = f"{j['load']:g} kg", f"{j['speed']:g} m/s"
    say = {"load_kg": ("kg", "higher", "goal: load it moves in the work zone (90 % of poses)"),
           "stop_load_mm": ("mm", "lower", f"goal: stop with {kg} from {sp} (90 % of poses)"),
           "price_usd": ("$", "lower", "goal: price of the motors"),
           "stop_empty_mm": ("mm", "lower", f"stop, empty hand, from {sp} (90 % of poses)"),
           "stop_typical_mm": ("mm", None, f"stop with {kg}, typical pose"),
           "top_speed": ("m/s", "higher", f"highest speed that stops within {1e3 * j['stop_within']:g} mm, {kg}"),
           "press_n": ("N", "higher", "force it can press with (90 % of poses)"),
           "push_easy_n": ("N", "lower", "smallest force it feels, easiest direction"),
           "push_hard_n": ("N", "lower", "smallest force it feels, hardest direction"),
           "hit_n": ("N", "lower", "first peak of a hit, 0.25 m/s on a hand"),
           "reach_m": ("m", "higher", "reach, stretched out level")}
    out = {k: _m(v[k][0], *say[k], v[k][1]) for k in say if any(k in cd.PARTS[p]["metrics"] for p in parts)}
    uses = {k for p in parts for k in cd.PARTS[p]["job"]}
    return {"metrics": out, "job": {k: x for k, x in r["job"].items() if k in uses}, "checks": r["checks"], "maps": r["maps"], "notes": notes, "range": cd.tool_range(s) if set(parts) != {"price"} else {}, **extra,
            "params": {**({"poses": s["poses"]} if "push" in extra else {}), **{k: r[k] for k in ("poses", "zone_poses") if k in r}, "grid": s["grid"]}}


MODULES = {f"cd_{p}": p for p in PARTS}   # a bench for each module of the co-design metrics; "codesign": all of them in one run
SIMS = {f"sim_{p}": p for p in ("load", "stop", "speed", "touch")}   # the same by simulation, against the equations
FREE = ("ik", "design", "codesign", *MODULES, *SIMS)   # benches that run under no CONDITIONS
FUNCS = {"codesign": bench_codesign, "design": bench_design, "repeatability": bench_repeatability, "tracking": bench_tracking, "push_step": bench_push_step, "push_sine": bench_push_sine, "ik": bench_ik}


def fingerprint(cfg) -> dict:
    """What decides the numbers: the drives and the controller's settings (a change here explains a change in the results)."""
    a = cfg.runner.actuator or {}
    def keep(v):   # JSON as a browser reads it: no NaN (a gain left to the drive's: None)
        if isinstance(v, (str, bool, type(None))) or isinstance(v, dict):
            return v
        if isinstance(v, (int, float)):
            return float(v) if np.isfinite(v) else None
        try:
            return [None if x is None or not np.isfinite(float(x)) else round(float(x), 4) for x in v]
        except (TypeError, ValueError):
            return str(v)
    from pathlib import Path

    out = {"robot.urdf": Path(str(cfg.robot.urdf)).name, "robot.tip": cfg.robot.tip}
    out.update({f"actuator.{k}": keep(a[k]) for k in ("kind", "kp", "kd", "friction", "friction_static", "damping", "armature", "effort_limit") if k in a})
    c = cfg.controller
    for k in ("friction_comp", "ik", "feedforward", "rate", "max_speed", "max_accel", "max_jerk"):
        if hasattr(c, k):
            out[f"controller.{k}"] = keep(getattr(c, k))
    for k in ("kp", "kd"):
        v = getattr(c, k, None)
        if v is not None:
            out[f"controller.{k}"] = keep(v)
    return out


def model_warnings(cfg) -> list[str]:
    """What makes a design's numbers ideal rather than an arm's: drives without friction and rotor inertia come back to the same point every
    time (repeatability 0) and give a push only through the gains; compare such a design with another ideal one, not with a modelled one."""
    a = cfg.runner.actuator or {}
    zero = lambda k: k not in a or (isinstance(a[k], (int, float)) and a[k] == 0) or (isinstance(a[k], list) and not any(a[k]))  # noqa: E731
    if a.get("kind") != "file" and zero("friction") and zero("armature"):
        return ["ideal drive model: no friction, no rotor inertia (actuator friction and armature 0): its numbers are an ideal arm's"]
    return []


def run(cfg, bench: str, cond: dict | None = None, job: dict | None = None, sampling: dict | None = None) -> dict:
    """One bench on cfg under the conditions (CONDITIONS, with cond's values); job: the co-design metrics' (codesign.JOB, with its values); sampling: their poses and grid (codesign.SAMPLING)."""
    if bench not in FUNCS and bench not in MODULES and bench not in SIMS:
        raise ValueError(f"bench {bench}: one of {', '.join((*FUNCS, *MODULES, *SIMS))}")
    cond = conditions(cond)
    t0 = time.perf_counter()
    out = (bench_sim(cfg, SIMS[bench], job, sampling) if bench in SIMS
           else bench_codesign(cfg, cond, job, [MODULES[bench]] if bench in MODULES else None, sampling) if bench == "codesign" or bench in MODULES
           else FUNCS[bench](cfg, cond))
    out.update(bench=bench, title=BENCHES.get(bench, "Co-design metrics"), seconds=round(time.perf_counter() - t0, 2), fingerprint=fingerprint(cfg), warnings=model_warnings(cfg),
               conditions={} if bench in FREE else cond, geometry="" if bench in FREE else _geometry(cfg))
    return out


def _geometry(cfg) -> str:
    """The design's geometry errors in words (its actuator's backlash, microstep_error), measured with: "" for none."""
    from robotnode.geometry_errors import describe
    from robotnode.runner.mujoco import actuator

    try:
        return describe(actuator(cfg))
    except Exception:  # noqa: BLE001  (a design the simulator could not build has failed its bench already)
        return ""


MARK = "@@benchmark@@"


def main() -> None:
    import json
    import sys

    from robotnode.config import load

    req = json.load(sys.stdin)
    if req.get("movie"):   # a simulated pose as frames for the 3D view
        from robotnode.codesign import job
        from robotnode.codesign_sim import movie

        p = req["movie"]
        out = movie(load(req["config"]), SIMS[req["bench"]], job(req.get("job")), int(p.get("k") or 0), p["q"], p.get("value"), str(p.get("metric") or ""))
    else:
        out = run(load(req["config"]), req["bench"], req.get("conditions"), req.get("job"), req.get("sampling"))
    sys.stdout.write("\n" + MARK + json.dumps(out, default=float) + "\n")


if __name__ == "__main__":
    main()
