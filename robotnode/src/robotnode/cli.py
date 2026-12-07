"""python -m robotnode sim|control|local CONFIG

  sim      the runner: the robot in the simulator, on the link (fastmq), paced at runner.speed
  control  the controller on the link (fastmq), until it is done
  local    both in one process on an in-process bus (no fastmq), as fast as it goes: a check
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
    ap.add_argument("mode", choices=["sim", "control", "local"])
    ap.add_argument("config")
    ap.add_argument("--duration", type=float, help="sim: s of the robot's time (default: the config's, else until Ctrl-C)")
    ap.add_argument("--speed", type=float, help="sim, local: override runner.speed (0: as fast as it goes; local's default)")
    ap.add_argument("--runner", choices=["mujoco", "isaac"], help="sim, local: override runner.kind")
    ap.add_argument("--tol", type=float, default=0.002, help="control, local: the largest tool error accepted, m")
    ap.add_argument("--json", help="control, local: write the points reached here")
    a = ap.parse_args(argv)
    cfg = load(a.config)
    if a.speed is not None:
        cfg.runner.speed = a.speed
    elif a.mode == "local":
        cfg.runner.speed = 0.0
    if a.runner:
        cfg.runner.kind = a.runner
    log = lambda *x: print(*x, flush=True)  # noqa: E731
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
