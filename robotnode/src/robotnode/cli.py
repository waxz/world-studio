"""python -m robotnode sim|control|local|target CONFIG

  sim      the runner: the robot in the simulator, on the link (fastmq), paced at runner.speed
  control  the controller on the link (fastmq), until it is done (teleop: until Ctrl-C)
  local    both in one process on an in-process bus (no fastmq), as fast as it goes: a check
           (teleop: --target X Y Z [R P Y], for --duration s, then the tool's distance from the target)
  target   send a teleop target: --target X Y Z [R P Y] (m, rad, the robot's base frame) [--frame F]
           [--position-only] [--path joint|line]; it is repeated for --duration s (default 1)
"""

from __future__ import annotations

import argparse
import json
import sys

import numpy as np


def _report(ctrl, tol: float, log=print) -> int:
    r = getattr(ctrl, "reached", [])
    if not r:
        log("[report] no point reached")
        return 1
    worst = max(x["pos_error"] for x in r)
    rot = max(x["rot_error"] for x in r)
    log(f"[report] {len(r)} points reached; worst {worst * 1e3:.2f} mm, {rot:.4f} rad (tolerance {tol * 1e3:g} mm)")
    return 0 if worst <= tol else 1


def main(argv: list[str] | None = None) -> int:
    from robotnode.config import load

    try:
        return _main(argv, load)
    except Exception:
        if "isaacsim" in sys.modules:  # Isaac's app would end the process with 0
            import os
            import traceback

            traceback.print_exc()
            sys.stderr.flush()
            os._exit(1)
        raise


def _main(argv, load) -> int:
    ap = argparse.ArgumentParser(prog="robotnode", description=__doc__.split("\n\n")[0])
    ap.add_argument("mode", choices=["sim", "control", "local", "target"])
    ap.add_argument("config")
    ap.add_argument("--duration", type=float, help="sim: s of the robot's time (default: the config's, else until Ctrl-C)")
    ap.add_argument("--speed", type=float, help="sim, local: override runner.speed (0: as fast as it goes; local's default)")
    ap.add_argument("--runner", choices=["mujoco", "isaac"], help="sim, local: override runner.kind")
    ap.add_argument("--tol", type=float, default=0.002, help="control, local: the largest tool error accepted, m")
    ap.add_argument("--json", help="control, local: write the points reached here")
    ap.add_argument("--target", type=float, nargs="+", metavar="V",
                    help="target, local (teleop): X Y Z [ROLL PITCH YAW], m and rad, in the robot's base frame")
    ap.add_argument("--frame", help="target, local (teleop): the end-effector frame (default robot.tip)")
    ap.add_argument("--position-only", action="store_true", help="target, local (teleop): the orientation left free")
    ap.add_argument("--path", choices=["joint", "line"],
                    help="target, local (teleop): the planner (joint space, or the end-effector on a straight line; "
                         "default controller.path)")
    a = ap.parse_args(argv)
    cfg = load(a.config)
    if a.speed is not None:
        cfg.runner.speed = a.speed
    elif a.mode == "local":
        cfg.runner.speed = 0.0
    if a.runner:
        cfg.runner.kind = a.runner
    log = lambda *x: print(*x, flush=True)  # noqa: E731
    if a.mode == "target":
        return _send_target(cfg, a, log)
    if a.mode == "local" and cfg.controller.kind == "teleop":
        return _local_teleop(cfg, a, log)
    if a.mode == "sim":
        from robotnode.runner import Runner, make_robot

        runner = Runner(cfg, make_robot(cfg, log), log=log)
        log(f"[sim] {cfg.robot.name} in {cfg.runner.kind}: state on {runner.side.state_w.topic}, commands from "
            f"{runner.side.cmd_r.topic}, {cfg.runner.dt * 1e3:g} ms a step at {cfg.runner.speed:g}x")
        runner.run(a.duration)
        log(f"[sim] done: {runner.k} steps, {runner.commands} commands")
        return _exit(cfg, 0)
    from robotnode.control import ControllerNode

    if a.mode == "control":
        node = ControllerNode(cfg, log=log)
        log(f"[control] {cfg.controller.kind} on {node.side.state_r.topic} -> {node.side.cmd_w.topic}")
        if cfg.controller.kind == "teleop":
            log(f"[teleop] targets from {node.ctrl.target_r.topic}; the end-effector by default {cfg.robot.tip}; "
                "Ctrl-C to stop")
            try:
                return node.run(timeout=float("inf"))
            except KeyboardInterrupt:
                log(f"[teleop] stopped: {node.steps} steps, {node.ctrl.targets} targets")
                return 0
        code = node.run()
    else:
        from robotnode.link import Bus
        from robotnode.runner import Runner, make_robot

        bus = Bus()
        runner = Runner(cfg, make_robot(cfg, log), bus=bus, log=log)
        node = ControllerNode(cfg, bus=bus, log=log)
        runner.run(duration=None, poll=node.poll, stop=lambda: node.ctrl.done)
        runner.run(duration=0.5, poll=node.poll)  # settled, held
        # the simulator's own tool position against the last point: a check on the controller's kinematics
        last = cfg.controller.points[(len(node.ctrl.reached) - 1) % len(cfg.controller.points)] if node.ctrl.reached else None
        if last is not None:
            err = float(np.linalg.norm(runner.robot.body_pos(cfg.robot.tip) - np.asarray(last.pos)))
            log(f"[local] {cfg.robot.tip} in {cfg.runner.kind}: {err * 1e3:.3f} mm from the last point")
        code = 0
    if a.json:
        with open(a.json, "w") as f:
            json.dump(node.ctrl.reached, f, indent=1)
    return _exit(cfg, code or _report(node.ctrl, a.tol, log))


def _pose(a) -> tuple[np.ndarray, np.ndarray | None]:
    v = list(a.target or [])
    if len(v) not in (3, 6):
        raise SystemExit("--target: X Y Z, or X Y Z ROLL PITCH YAW")
    from robotnode.control.kinematics import rpy_matrix

    return np.array(v[:3]), (rpy_matrix(v[3:]) if len(v) == 6 else None)


def _send_target(cfg, a, log) -> int:
    """Write a PoseTarget on link.target for a while (a controller that starts or attaches meanwhile gets it)."""
    import time

    import pinocchio as pin

    from linkmsg import POSE_NAMES, PoseTarget
    from robotnode.link import _writer

    pos, R = _pose(a)
    if R is None and not a.position_only:  # the orientation of the tool now is not known here: position only
        a.position_only = True
    quat = pin.Quaternion(R) if R is not None else pin.Quaternion(1, 0, 0, 0)
    w = _writer(cfg.link.target, PoseTarget, list(POSE_NAMES),
                {"frame": a.frame or cfg.robot.tip, "orientation": "position" if a.position_only else "pose",
                 "units": "m", **({"path": a.path} if a.path else {})})
    end = time.monotonic() + (a.duration or 1.0)
    while time.monotonic() < end:
        w.write(t=time.time(), values=[*pos, quat.w, quat.x, quat.y, quat.z])
        time.sleep(0.05)
    log(f"[target] {a.frame or cfg.robot.tip} to {np.round(pos, 4).tolist()}"
        + ("" if a.position_only else " with the orientation") + f" on {w.topic}")
    w.close()
    return 0


def _local_teleop(cfg, a, log) -> int:
    """The runner and teleop in one process: the target set, --duration s (default 5) of the robot's time, then the
    simulator's own end-effector position against the target."""
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    pos, R = _pose(a)
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, log), bus=bus, log=log)
    node = ControllerNode(cfg, bus=bus, log=log)
    frame = a.frame or cfg.robot.tip
    if not node.ctrl.set_target(pos, None if a.position_only else R, frame, a.path):
        log(f"[teleop] {node.ctrl.message}")
        return 1
    runner.run(duration=a.duration or 5.0, poll=node.poll)
    # the simulator's world position, the target in the base frame (the base at robot.base_pos, not turned)
    err = float(np.linalg.norm(runner.robot.body_pos(frame) - np.asarray(cfg.robot.base_pos, float) - pos))
    log(f"[local] {frame} in {cfg.runner.kind}: {err * 1e3:.3f} mm from the target after {a.duration or 5.0:g} s "
        f"(tolerance {a.tol * 1e3:g} mm)")
    return _exit(cfg, 0 if err <= a.tol else 1)


def _exit(cfg, code: int) -> int:
    """Isaac Sim's app ends the process at exit with its own code (0): leave with ours."""
    if cfg.runner.kind == "isaac" and "isaacsim" in sys.modules:
        import os

        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)
    return code


if __name__ == "__main__":
    sys.exit(main())
