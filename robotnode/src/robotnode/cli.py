"""python -m robotnode sim|control|local|target CONFIG

  sim      the runner: the robot in the simulator, on the link (fastmq), paced at runner.speed
  control  the controller on the link (fastmq), until it is done (teleop: until Ctrl-C)
  local    both in one process on an in-process bus (no fastmq), as fast as it goes: a check
           (teleop: --target X Y Z [R P Y], for --duration s, then the tool's distance from the target)
  task     ask for a task (robotnode/tasks.py) and follow it: --kind hold|home|teleop|record|disturb [--params JSON]
           (e.g. --kind disturb --params '{"link": "tool0", "force": [0, 0, -20], "duration": 1}'), --csv FILE (a
           replay: a header t, then the joints' names; rad, or deg with --deg), --replay NAME (the config's replays:),
           or --stop ID
  cell     a project's robots and its line in one MuJoCo (robotnode/cell.py): python -m robotnode cell PROJECT
           [--robots a,b | none] [--no-line] [--speed S] [--duration S] [--plan]
  line     a project's conveyors moving parcels (MuJoCo): python -m robotnode line PROJECT [--speed S] [--duration S]
           (robotnode/flow/line.py)
  target   send a teleop target: --target X Y Z [R P Y] (m, rad, the robot's base frame) [--frame F]
           [--position-only] [--path joint|line]; it is repeated for --duration s (default 1)

--project PROJECT.yaml (robotnode/project.py): the robot in the project's world, at the project's place for it.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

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

    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] == "line":  # a project's conveyors moving parcels: robotnode/flow/line.py
        from robotnode.flow.line import main as line_main

        return line_main(args[1:])
    if args and args[0] == "cell":  # a project's robots and line in one MuJoCo: robotnode/cell.py
        from robotnode.cell import main as cell_main

        return cell_main(args[1:])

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
    ap.add_argument("mode", choices=["sim", "control", "local", "target", "task"])
    ap.add_argument("config")
    ap.add_argument("--duration", type=float, help="sim: s of the robot's time (default: the config's, else until Ctrl-C)")
    ap.add_argument("--speed", type=float, help="sim, local: override runner.speed (0: as fast as it goes; local's default)")
    ap.add_argument("--project", help="a project file (robotnode/project.py): its world and this robot's place in it")
    ap.add_argument("--runner", choices=["mujoco", "isaac", "hardware"],
                    help="sim, local: override runner.kind (hardware: the real robot, runner.hardware)")
    ap.add_argument("--tol", type=float, default=0.002, help="control, local: the largest tool error accepted, m")
    ap.add_argument("--json", help="control, local: write the points reached here")
    ap.add_argument("--target", type=float, nargs="+", metavar="V",
                    help="target, local (teleop): X Y Z [ROLL PITCH YAW], m and rad, in the robot's base frame")
    ap.add_argument("--frame", help="target, local (teleop): the end-effector frame (default robot.tip)")
    ap.add_argument("--position-only", action="store_true", help="target, local (teleop): the orientation left free")
    ap.add_argument("--csv", help="task: the trajectory (t, then a column a joint)")
    ap.add_argument("--replay", metavar="NAME", help="task: the config's replay design NAME (replays:), run as it says")
    ap.add_argument("--deg", action="store_true", help="task: the CSV's angles in degrees")
    ap.add_argument("--id", type=int, help="task: its id (default: from the time)")
    ap.add_argument("--kind", help="task: the kind to start")
    ap.add_argument("--params", help="task: the kind's params, JSON")
    ap.add_argument("--stop", type=int, help="task: stop this task")
    ap.add_argument("--path", choices=["joint", "line"],
                    help="target, local (teleop): the planner (joint space, or the end-effector on a straight line; "
                         "default controller.path)")
    a = ap.parse_args(argv)
    cfg = load(a.config)
    if a.project:
        from robotnode.project import apply, load_project

        project = load_project(a.project)
        if project.entry(cfg) is None:
            raise SystemExit(f"{a.config} is not one of {Path(a.project).name}'s robots")
        apply(cfg, project)
    if a.speed is not None:
        cfg.runner.speed = a.speed
    elif a.mode == "local":
        cfg.runner.speed = 0.0
    if a.runner:
        cfg.runner.kind = a.runner
    log = lambda *x: print(*x, flush=True)  # noqa: E731
    if a.mode == "target":
        return _send_target(cfg, a, log)
    if a.mode == "task":
        return _send_task(cfg, a, log)
    if a.mode == "local" and cfg.controller.kind in ("task", "teleop", "replay"):
        return _local_teleop(cfg, a, log)
    if a.mode == "sim":
        from robotnode.runner import Runner, make_robot

        if cfg.runner.kind == "hardware":  # a stop (run.sh, kill) ends the loop as Ctrl-C does: the motors disabled
            import signal

            def _term(*_):
                raise KeyboardInterrupt

            signal.signal(signal.SIGTERM, _term)
        robot = make_robot(cfg, log)
        try:
            runner = Runner(cfg, robot, log=log)
            log(f"[sim] {cfg.robot.name} in {cfg.runner.kind}: state on {runner.side.state_w.topic}, commands from "
                f"{runner.side.cmd_r.topic}, {cfg.runner.dt * 1e3:g} ms a step at {cfg.runner.speed:g}x")
            runner.run(a.duration)
        finally:
            if cfg.runner.kind == "hardware":
                robot.close()
        log(f"[sim] done: {runner.k} steps, {runner.commands} commands")
        return _exit(cfg, 0)
    from robotnode.control import ControllerNode

    if a.mode == "control":
        node = ControllerNode(cfg, log=log)
        log(f"[control] {cfg.controller.kind} on {node.side.state_r.topic} -> {node.side.cmd_w.topic}")
        if cfg.controller.kind in ("task", "teleop", "replay"):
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
    from robotnode.tasks import TaskClient

    tid = TaskClient(cfg).start("teleop")  # targets are a teleop task's (it preempts the one running)
    log(f"[target] teleop task {tid} started")
    time.sleep(0.2)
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


def _follow(cfg, tid: int, log, timeout: float) -> int:
    """Both nodes' task tables, until task tid ends: 0 done, 1 otherwise."""
    import time

    from linkmsg import TaskStatus
    from robotnode.link import _reader

    readers = [_reader(f"{cfg.link.tasks}_{node}", TaskStatus) for node in ("controller", "runner")]
    last, end = None, time.monotonic() + timeout
    while time.monotonic() < end:
        for r in readers:
            f = r.latest(timeout=0.05)
            if f is None:
                continue
            for x in (f.layout.meta or {}).get("tasks", []):
                if x["id"] != tid:
                    continue
                line = (f"[task] {tid} {x['kind']} ({(f.layout.meta or {}).get('node')}): {x['state']}"
                        + (f", {x['phase']}" if x.get("phase") else "") + (f": {x['message']}" if x.get("message") else ""))
                if line != last:
                    log(line)
                    last = line
                if x["state"] in ("done", "stopped", "error"):
                    if x.get("result"):
                        log(f"[task] {tid} result: {x['result']}")
                    return 0 if x["state"] == "done" else 1
    log(f"[task] {tid}: no end within {timeout:g} s (are the runner and the controller running?)")
    return 1


def _send_task(cfg, a, log) -> int:
    """Start a task (--kind KIND --params JSON, or --csv: a replay), or stop one (--stop ID); then follow it."""
    import csv
    import json

    from robotnode.tasks import TaskClient

    client = TaskClient(cfg)
    if a.stop is not None:
        client.stop(a.stop)
        log(f"[task] stop {a.stop} sent")
        return _follow(cfg, a.stop, log, 10.0)
    if a.replay:
        from robotnode.replay import clean, design_from, generate

        design = design_from(cfg, a.replay)
        t, q, initial = generate(design, list(cfg.robot.joints), base=cfg.path.parent if cfg.path else None)
        kept = clean(design)
        kept.pop("imported", None)  # (the waypoints go on link.task; a CSV's file name stays)
        tid = client.start_replay(t, q, tid=a.id, initial=initial, settle=design.get("settle"),
                                  feedforward=bool(design.get("feedforward", True)), name=a.replay, design=kept)
        log(f"[task] {tid} replay {a.replay}: {len(t)} waypoints, {t[-1]:.2f} s")
        timeout = float(t[-1]) + 60.0
    elif a.csv:
        with open(a.csv) as f:
            rows = list(csv.reader(f))
        head, body = rows[0], [r for r in rows[1:] if r]
        names = list(cfg.robot.joints)
        missing = [n for n in ["t", *names] if n not in head]
        if missing:
            raise SystemExit(f"{a.csv}: no column {', '.join(missing)} (header: t, then {', '.join(names)})")
        data = np.array([[float(r[head.index(c)]) for c in ["t", *names]] for r in body])
        t, q = data[:, 0], data[:, 1:] * (np.pi / 180 if a.deg else 1.0)
        tid = client.start_replay(t, q, tid=a.id)
        log(f"[task] {tid} replay: {len(t)} waypoints, {t[-1] - t[0]:.2f} s")
        timeout = float(t[-1] - t[0]) + 60.0
    else:
        if not a.kind:
            raise SystemExit("task: --kind KIND [--params JSON], --csv FILE (a replay), or --stop ID")
        params = json.loads(a.params) if a.params else {}
        tid = client.start(a.kind, tid=a.id, **params)
        log(f"[task] {tid} {a.kind}: {params}")
        timeout = float(params.get("duration") or 0) + 60.0
    return _follow(cfg, tid, log, timeout)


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
    node.ctrl.start_task("teleop")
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
