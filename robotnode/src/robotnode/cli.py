"""python -m robotnode COMMAND ...: a robot's nodes, and the clients that ask them for motion.

The nodes (each a process; they meet on the link, fastmq topics named in the config's link:):

  runner      CONFIG   the robot: a simulator (MuJoCo, Isaac) or the real motors (hardware), stepping at runner.dt,
                       the state out, the newest joint command applied; its own checks (collision; on the motors a
                       safety guard a joint and their watchdog). --backend mujoco|isaac|hardware (default runner.kind)
  controller  CONFIG   the motion: tasks asked on the link (robotnode/tasks.py) turned into joint commands, every
                       control step: IK, path planning (joint and line S-curves, your planners), motion control
                       (feed-forward torque), replays, recording; or a forward task: your own joint commands checked
                       (range, speed, stale) and passed on (control/forward.py)
  cell        PROJECT  a project's robots and line in one MuJoCo (robotnode/cell.py); line PROJECT: the line alone

The clients (ask, then follow; a runner and a controller must be running):

  task    CONFIG --kind hold|home|teleop|record|disturb|forward [--params JSON] | --csv FILE | --replay NAME | --stop ID
  target  CONFIG X Y Z [ROLL PITCH YAW]   a teleop task and its end-effector target (m, rad, the robot's base frame)
  stream  CONFIG --csv FILE               a forward task, the CSV's joint angles streamed to it in real time

Checks:

  selftest  CONFIG   runner and controller in one process on an in-process bus (no fastmq), as fast as it goes, in a
                     simulator (never the motors): the reach points (tool error), or --target for a teleop config
  bringup   CONFIG   the real motors: connect, enable, each joint against its range, (--hold S,) disable

--project PROJECT.yaml (robotnode/project.py): the robot in the project's world, at the project's place for it.
The old names still work: sim (runner), control (controller), local (selftest).

    python -m robotnode runner examples/robots/ur5e_teleop.yaml           # terminal 1: the robot (MuJoCo)
    python -m robotnode controller examples/robots/ur5e_teleop.yaml       # terminal 2: the motion
    python -m robotnode target examples/robots/ur5e_teleop.yaml 0.4 0.1 0.4   # terminal 3: move the tool
    python -m robotnode stream examples/robots/ur5e_teleop.yaml --csv joints.csv  # or: your own joint commands
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

OLD_NAMES = {"sim": "runner", "control": "controller", "local": "selftest"}
BACKENDS = ("mujoco", "isaac", "steel", "hardware")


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
    if args and args[0] == "bringup":  # the real motors, no link: robotnode/runner/hardware.py
        from robotnode.runner.hardware import main as bringup

        return bringup(args[1:])
    if args and args[0] in OLD_NAMES:
        print(f"[robotnode] {args[0]} is now {OLD_NAMES[args[0]]}", file=sys.stderr)
        args[0] = OLD_NAMES[args[0]]
    try:
        return _main(args, load)
    except Exception:
        if "isaacsim" in sys.modules:  # Isaac's app would end the process with 0
            import os
            import traceback

            traceback.print_exc()
            sys.stderr.flush()
            os._exit(1)
        raise


def _parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="robotnode", description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__.split("\n\n", 1)[1])
    sub = ap.add_subparsers(dest="command", required=True, metavar="COMMAND")

    def cmd(name, text):
        p = sub.add_parser(name, help=text, description=text)
        p.add_argument("config", help="the robot's config (robotnode/config.py)")
        p.add_argument("--project", help="a project file: the robot in its world, at its place there")
        return p

    def backend(p, choices=BACKENDS):
        p.add_argument("--backend", "--runner", dest="backend", choices=choices,
                       help="override runner.kind: " + ", ".join(choices))

    def pose(p, positional: bool):
        if positional:  # (--target too: the older form)
            p.add_argument("pose", type=float, nargs="*", metavar="V", help="X Y Z [ROLL PITCH YAW], m and rad, the base frame")
            p.add_argument("--target", type=float, nargs="+", metavar="V", help=argparse.SUPPRESS)
        else:
            p.add_argument("--target", type=float, nargs="+", metavar="V",
                           help="a teleop config: X Y Z [ROLL PITCH YAW] (m, rad, the base frame), the tool's error after --duration")
        p.add_argument("--frame", help="the end-effector frame (default robot.tip)")
        p.add_argument("--position-only", action="store_true", help="the orientation left free")
        p.add_argument("--path", choices=["joint", "line"], help="the planner (default controller.path)")

    def joints_csv(p, required: bool):
        p.add_argument("--csv", required=required, help="joint angles: a header t, then the joints' names; a row a time")
        p.add_argument("--deg", action="store_true", help="the CSV's angles in degrees")

    for name, text in (("cell", "a project's robots and line in one MuJoCo (robotnode cell PROJECT --help)"),
                       ("line", "a project's conveyors moving parcels (robotnode line PROJECT --help)"),
                       ("bringup", "the real motors checked: connect, enable, ranges, --hold S, disable")):
        sub.add_parser(name, help=text, add_help=False)  # (handled before this parser: their own arguments)
    p = cmd("runner", "the robot: a simulator or the real motors, on the link")
    backend(p)
    p.add_argument("--duration", type=float, help="s of the robot's time (default: the config's, else until Ctrl-C)")
    p.add_argument("--speed", type=float, help="a simulator's pace: 1 real time, 0 as fast as it goes (runner.speed)")
    p = cmd("controller", "the motion: tasks to joint commands, on the link")
    p.add_argument("--tol", type=float, default=0.002, help="reach: the largest tool error accepted, m")
    p.add_argument("--json", help="reach: write the points reached here")
    p = cmd("selftest", "runner and controller in one process, in a simulator, as fast as it goes: a check")
    backend(p, ("mujoco", "isaac"))
    p.add_argument("--duration", type=float, help="--target: s of the robot's time (default 5)")
    p.add_argument("--speed", type=float, help="1 real time, 0 as fast as it goes (default)")
    p.add_argument("--tol", type=float, default=0.002, help="the largest tool error accepted, m")
    p.add_argument("--json", help="reach: write the points reached here")
    pose(p, positional=False)
    p = cmd("target", "a teleop task and its end-effector target")
    pose(p, positional=True)
    p.add_argument("--duration", type=float, help="s the target is sent for (default 1)")
    p = cmd("task", "ask for a task and follow it")
    p.add_argument("--kind", help="hold, home, teleop, record, disturb, forward")
    p.add_argument("--params", help="the kind's params, JSON")
    joints_csv(p, required=False)
    p.add_argument("--replay", metavar="NAME", help="the config's replay design NAME (replays:)")
    p.add_argument("--id", type=int, help="its id (default: from the time)")
    p.add_argument("--stop", type=int, help="stop this task")
    p = cmd("stream", "a forward task: the CSV's joint angles streamed to the controller in real time")
    joints_csv(p, required=True)
    p.add_argument("--timeout", type=float, default=0.1, help="s without a frame: the controller holds (default 0.1)")
    p.add_argument("--max-speed", type=float, help="rad/s, the guard's (default controller.max_speed)")
    p.add_argument("--rate", type=float, default=250.0, help="frames a second, interpolated from the CSV (default 250)")
    p.add_argument("--hold", type=float, default=0.5, help="s the last row is held before the task stops (default 0.5)")
    return ap


def _main(argv, load) -> int:
    a = _parser().parse_args(argv)
    cfg = load(a.config)
    if a.project:
        from robotnode.project import apply, load_project

        project = load_project(a.project)
        if project.entry(cfg) is None:
            raise SystemExit(f"{a.config} is not one of {Path(a.project).name}'s robots")
        apply(cfg, project)
    if getattr(a, "backend", None):
        cfg.runner.kind = a.backend
    if cfg.runner.kind == "steel" and sys.argv[1:2] in (["runner"], ["selftest"]):   # (the command itself, not a call from another program)
        from robotnode.gpu import use_wsl_driver

        use_wsl_driver()
    if getattr(a, "speed", None) is not None:
        cfg.runner.speed = a.speed
    log = lambda *x: print(*x, flush=True)  # noqa: E731
    if a.command == "runner":
        return _runner(cfg, a, log)
    if a.command == "controller":
        return _controller(cfg, a, log)
    if a.command == "selftest":
        return _selftest(cfg, a, log)
    if a.command == "target":
        a.target = a.pose or a.target
        return _send_target(cfg, a, log)
    if a.command == "task":
        return _send_task(cfg, a, log)
    if a.command == "stream":
        return _stream(cfg, a, log)
    raise SystemExit(f"no command {a.command}")


def _runner(cfg, a, log) -> int:
    from robotnode.runner import Runner, make_robot

    robot = make_robot(cfg, log)  # the real motors: SIGTERM, SIGHUP, SIGQUIT end the loop as Ctrl-C does
    try:
        runner = Runner(cfg, robot, log=log)
        log(f"[runner] {cfg.robot.name} in {cfg.runner.kind}: state on {runner.side.state_w.topic}, commands from "
            f"{runner.side.cmd_r.topic}, {cfg.runner.dt * 1e3:g} ms a step at {cfg.runner.speed:g}x")
        runner.run(a.duration)
    finally:
        if cfg.runner.kind == "hardware":
            robot.close()
    log(f"[runner] done: {runner.k} steps, {runner.commands} commands")
    return _exit(cfg, 0)


def _controller(cfg, a, log) -> int:
    from linkmsg.topic import topic_name

    from robotnode.control import ControllerNode

    node = ControllerNode(cfg, log=log)
    log(f"[controller] {cfg.controller.kind} on {node.side.state_r.topic} -> {node.side.cmd_w.topic}")
    if cfg.controller.kind in ("task", "teleop", "replay"):
        log(f"[controller] tasks from {topic_name(cfg.link.request)}; pose targets {node.ctrl.target_r.topic}, joint "
            f"commands to forward {node.ctrl.forward_r.topic}; the end-effector by default {cfg.robot.tip}; Ctrl-C to stop")
        try:
            return node.run(timeout=float("inf"))
        except KeyboardInterrupt:
            log(f"[controller] stopped: {node.steps} steps, {node.ctrl.targets} targets")
            return 0
    code = node.run()
    if a.json:
        with open(a.json, "w") as f:
            json.dump(node.ctrl.reached, f, indent=1)
    return code or _report(node.ctrl, a.tol, log)


def _selftest(cfg, a, log) -> int:
    from robotnode.control import ControllerNode
    from robotnode.link import Bus
    from robotnode.runner import Runner, make_robot

    if cfg.runner.kind == "hardware":
        log("[selftest] runner.kind hardware: the selftest simulates, in MuJoCo (--backend isaac for Isaac)")
        cfg.runner.kind = "mujoco"
    if a.speed is None:
        cfg.runner.speed = 0.0
    if cfg.controller.kind in ("task", "teleop", "replay"):
        if not a.target:
            raise SystemExit("selftest of a task controller: --target X Y Z [ROLL PITCH YAW]")
        return _local_teleop(cfg, a, log)
    bus = Bus()
    runner = Runner(cfg, make_robot(cfg, log), bus=bus, log=log)
    node = ControllerNode(cfg, bus=bus, log=log)
    runner.run(duration=None, poll=node.poll, stop=lambda: node.ctrl.done)
    runner.run(duration=0.5, poll=node.poll)  # settled, held
    # the simulator's own tool position against the last point: a check on the controller's kinematics
    last = cfg.controller.points[(len(node.ctrl.reached) - 1) % len(cfg.controller.points)] if node.ctrl.reached else None
    if last is not None:
        err = float(np.linalg.norm(runner.robot.body_pos(cfg.robot.tip) - np.asarray(last.pos)))
        log(f"[selftest] {cfg.robot.tip} in {cfg.runner.kind}: {err * 1e3:.3f} mm from the last point")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(node.ctrl.reached, f, indent=1)
    return _exit(cfg, _report(node.ctrl, a.tol, log))


def _read_csv(cfg, path: str, deg: bool) -> tuple[np.ndarray, np.ndarray]:
    """(t, q): a CSV with a header t, then the joints' names (any order, other columns ignored)."""
    import csv

    with open(path) as f:
        rows = list(csv.reader(f))
    head, body = rows[0], [r for r in rows[1:] if r]
    names = list(cfg.robot.joints)
    missing = [n for n in ["t", *names] if n not in head]
    if missing:
        raise SystemExit(f"{path}: no column {', '.join(missing)} (header: t, then {', '.join(names)})")
    data = np.array([[float(r[head.index(c)]) for c in ["t", *names]] for r in body])
    if len(data) < 1 or np.any(np.diff(data[:, 0]) <= 0):
        raise SystemExit(f"{path}: rows with t rising")
    return data[:, 0] - data[0, 0], data[:, 1:] * (np.pi / 180 if deg else 1.0)


def _stream(cfg, a, log) -> int:
    """A forward task, the CSV's angles (interpolated at --rate, with their speeds) sent in real time, the last row
    held --hold s, the task stopped. The controller's guard says what it did (its task message)."""
    import time

    from robotnode.link import JointStream

    t, q = _read_csv(cfg, a.csv, a.deg)
    params = {"timeout": a.timeout, **({"max_speed": a.max_speed} if a.max_speed else {})}
    s = JointStream(cfg, **params)
    tid = s.tid
    log(f"[stream] forward task {tid}: {len(t)} rows, {t[-1]:.2f} s, on {s.w.topic}")
    time.sleep(0.3)  # the controller takes the task
    n, t0 = 0, time.monotonic()
    try:
        while True:
            e = time.monotonic() - t0
            if e > t[-1] + a.hold:
                break
            k = min(e, t[-1])
            qe = np.array([np.interp(k, t, q[:, j]) for j in range(q.shape[1])])
            i = int(np.clip(np.searchsorted(t, k) - 1, 0, max(len(t) - 2, 0)))
            dq = (q[i + 1] - q[i]) / (t[i + 1] - t[i]) if len(t) > 1 and e < t[-1] else np.zeros(q.shape[1])
            s.send(qe, dq)
            n += 1
            time.sleep(max(0.0, t0 + n / a.rate - time.monotonic()))
    except KeyboardInterrupt:
        log("[stream] interrupted")
    finally:
        s.stop()
    log(f"[stream] {n} frames sent; task {tid} stopped")
    return 0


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

    from robotnode.tasks import TaskClient

    client = TaskClient(cfg)
    if a.stop is not None:
        client.stop(a.stop)
        log(f"[task] stop {a.stop} sent")
        return _follow(cfg, a.stop, log, 10.0)
    if a.replay:
        from robotnode.replay import clean, design_from, generate

        design = design_from(cfg, a.replay)
        t, q, initial = generate(design, list(cfg.robot.joints), base=cfg.folder)
        kept = clean(design)
        kept.pop("imported", None)  # (the waypoints go on link.task; a CSV's file name stays)
        tid = client.start_replay(t, q, tid=a.id, initial=initial, settle=design.get("settle"),
                                  feedforward=bool(design.get("feedforward", True)), name=a.replay, design=kept)
        log(f"[task] {tid} replay {a.replay}: {len(t)} waypoints, {t[-1]:.2f} s")
        timeout = float(t[-1]) + 60.0
    elif a.csv:
        t, q = _read_csv(cfg, a.csv, a.deg)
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
    log(f"[selftest] {frame} in {cfg.runner.kind}: {err * 1e3:.3f} mm from the target after {a.duration or 5.0:g} s "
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
