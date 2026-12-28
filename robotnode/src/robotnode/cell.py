"""robotnode cell: a project's robots and its line in one simulator (MuJoCo), stepped together: a robot touches the
other robots, the conveyors and the parcels; the parcels meet the robots; the world's sensors see both.

    python -m robotnode cell PROJECT.yaml [--robots ur5e,crx10ia | --robots none] [--no-line] [--speed 1]
                                          [--duration S] [--plan]

Each robot in the cell serves its own topics as its runner would (state, commands, sensors, its runner's tasks:
disturb), so its controller, its tasks and the studio do not change; the line serves the line's (robotnode line's).
What the cell leaves out runs standalone: a robot in its own runner (`robotnode runner`: MuJoCo, Isaac or the real motors), the line in
`robotnode line`. The project says which (`--robots`, `--no-line` override it):

    cell:
      simulator: mujoco            # the cell's (Isaac: not yet; a robot can be standalone in Isaac)
      robots: [ur5e, crx10ia]      # in the cell (default: every robot but those on real motors, runner.kind hardware)
      line: true                   # the line's conveyors and parcels in the cell (default: when the project has one)
      standalone: {crx10ia: isaac} # a robot left out: mujoco, isaac or hardware (default: its config's runner.kind)
      timestep: 0.002              # s (default: the first robot's runner.dt)
      speed: 1.0                   # 1: real time; 0: as fast as it goes

--plan prints what to start, a line each (worldstudio/run.sh reads it): "cell", "runner <mujoco|isaac|hardware> <config>", "line";
with the line's fieldbus: "gateway" (robotnode/fieldbus/gateway.py) and "plc <channel> <program>" (plc_mock.py) for
each channel line.fieldbus.plc names.
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np


def plan(project, robots: list[str] | None = None, line: bool | None = None) -> dict:
    """What runs where: {"simulator", "cell": [robot names], "line_in_cell", "standalone": {name: kind},
    "line_standalone", "configs": {name: config path}}."""
    c = dict(project.cell or {})
    cfgs = {cfg.robot.name: cfg for cfg in project.configs()}
    sim = str(c.get("simulator", "mujoco"))
    if sim != "mujoco":
        raise ValueError(f"cell.simulator {sim}: the cell is MuJoCo for now (the line's flow is MuJoCo's); a robot can "
                         "run standalone in Isaac (cell.standalone: {name: isaac})")
    names = ([n for n, cfg in cfgs.items() if cfg.runner.kind != "hardware"] if robots is None and c.get("robots") is None
             else list(robots if robots is not None else c["robots"]))
    bad = [n for n in names if n not in cfgs]
    if bad:
        raise ValueError(f"cell.robots: no robot {', '.join(bad)} in the project ({', '.join(cfgs)})")
    has_line = bool(project.line)
    in_cell = has_line and (bool(c.get("line", True)) if line is None else bool(line))
    alone = {}
    for n, cfg in cfgs.items():
        if n not in names:
            kind = str((c.get("standalone") or {}).get(n, cfg.runner.kind))
            if kind not in ("mujoco", "isaac", "steel", "hardware"):
                raise ValueError(f"cell.standalone.{n}: mujoco, isaac, steel or hardware")
            alone[n] = kind
    fb = (project.line or {}).get("fieldbus") if has_line else None
    fb = fb if isinstance(fb, dict) else ({} if fb else None)
    base = Path(project.path).parent if project.path else Path(".")
    plcs = {str(ch): str(base / prog) for ch, prog in ((fb or {}).get("plc") or {}).items()}
    return {"simulator": sim, "cell": names, "line_in_cell": in_cell, "standalone": alone,
            "line_standalone": has_line and not in_cell, "configs": {n: str(cfg.path) for n, cfg in cfgs.items()},
            "fieldbus": fb is not None, "plcs": plcs,
            "fieldbus_config": str(base / fb["config"]) if fb and fb.get("config") else None}


class Cell:
    def __init__(self, project, robots: list[str] | None = None, line: bool | None = None, bus=None, log=print):
        import mujoco

        from robotnode.flow.line import LineNode, add_line, make_flow
        from robotnode.runner import Runner
        from robotnode.runner.mujoco import MujocoRobot, actuator, add_world, build_model

        self.mj, self.log, self.project = mujoco, log, project
        self.plan = p = plan(project, robots, line)
        c = dict(project.cell or {})
        cfgs = {cfg.robot.name: cfg for cfg in project.configs()}
        mine = [cfgs[n] for n in p["cell"]]
        if not mine and not p["line_in_cell"]:
            raise ValueError("nothing in the cell: no robot, no line")
        self.dt = float(c.get("timestep") or (mine[0].runner.dt if mine else (project.line or {}).get("timestep", 0.002)))
        self.speed = float(c.get("speed", 1.0))
        opts = dict(project.line or {})
        base = Path(project.path).parent if project.path else None
        implicit = {}
        for cfg in mine:
            if cfg.runner.kind != "mujoco":
                log(f"[cell] {cfg.robot.name}: runner.kind {cfg.runner.kind} in its config; in the cell it is MuJoCo")
            if abs(cfg.runner.dt - self.dt) > 1e-12:
                log(f"[cell] {cfg.robot.name}: runner.dt {cfg.runner.dt * 1e3:g} ms; the cell steps every {self.dt * 1e3:g} ms")
            a = actuator(cfg)
            implicit[cfg.robot.name] = a["kind"] in ("implicit", "stepper") and not cfg.runner.joint_controller
        made = {}

        def scene(spec):
            if p["line_in_cell"]:  # the world as the line builds it: the equipment that moves, the parcels' pools
                made.update(add_line(spec, project.world, opts))
            else:  # the world fixed (the line elsewhere, or none)
                add_world(spec, mine[0] if mine else next(iter(cfgs.values())))

        self.m, built = build_model([(cfg, cfg.robot.name, implicit[cfg.robot.name]) for cfg in mine], scene, self.dt,
                                    project.name, log)
        self.d = mujoco.MjData(self.m)
        self.robots, self.runners = {}, {}
        cast: dict = {}   # the world's beams, cast once a step for all the robots
        for cfg in mine:
            n = cfg.robot.name
            r = MujocoRobot(cfg, log, shared={"m": self.m, "d": self.d, "ns": n, "built": built[n], "implicit": implicit[n], "cast": cast})
            r.dt = self.dt
            self.robots[n] = r
            self.runners[n] = Runner(cfg, r, bus=bus, log=log)
        self.line = None
        if p["line_in_cell"]:
            flow, sc = make_flow(self.m, self.d, made, opts, base)
            self.line = LineNode(project, bus=bus, log=log, built=(self.m, self.d, flow, sc))
            self.line.dt = self.dt
            self.line.scan_steps = max(1, round(float(opts.get("scan", 0.004)) / self.dt))
        mujoco.mj_forward(self.m, self.d)
        self.k = 0
        self._robots_s = 0.0  # s the robots' runners took since the pace last took it
        log(f"[cell] {project.name}: {', '.join(p['cell']) or 'no robot'}"
            + (" and the line" if self.line else "") + f" in one MuJoCo ({self.dt * 1e3:g} ms a step, "
            f"{self.m.nbody} bodies)" + (f"; standalone: {', '.join(f'{n} ({k})' for n, k in p['standalone'].items())}"
                                         if p["standalone"] else "") + ("; the line standalone" if p["line_standalone"] else ""))

    def step(self) -> None:
        """One step of everything: each robot's runner (its state out, its tasks, its command applied), the line's
        traction, MuJoCo's step; the line's scan every scan_steps."""
        clock = time.perf_counter
        c0 = clock()
        for r in self.runners.values():
            r.tick()  # (its robot's step() does nothing: the cell steps once for all)
        c1 = clock()
        self._robots_s += c1 - c0
        flow = self.line.flow if self.line else None
        parts = self.line.parts if self.line else None
        if flow is not None:
            flow.before_step(self.dt)
            flow.drives.apply(self.d)
        c2 = clock()
        self.mj.mj_step(self.m, self.d)
        c3 = clock()
        if parts is not None:
            parts["traction"] += c2 - c1
            parts["physics"] += c3 - c2
        self.k += 1
        if flow is not None and self.k % self.line.scan_steps == 0:
            flow.after_steps()
            self.mj.mj_kinematics(self.m, self.d)
            c4 = clock()
            self.line.after_scan()
            parts["scan"] += c4 - c3
            parts["publish"] += clock() - c4

    def run(self, duration: float | None = None, report=None) -> None:
        """Steps until duration s (None: until Ctrl-C), paced at self.speed (a speed request on the line's topic
        changes it: the pace starts again from there). The pace (robotnode/perf.py) goes out in the line's state and
        every robot's task table; report(snapshot) every window (--bench)."""
        from robotnode.perf import Perf

        perf = self.line.perf if self.line is not None else Perf(self.dt, self.speed)
        perf.dt, perf.speed = self.dt, self.speed
        if self.line is not None:
            self.line.on_speed = lambda s: setattr(self, "speed", s)
        speed, wall0, k0, kend = None, 0.0, self.k, None if duration is None else self.k + round(duration / self.dt)
        clock, busy, n = time.perf_counter, 0.0, 0
        # The pace is kept once a scan (the line publishes its image in the scan): a fixed 4 steps made two scans per pace
        # at a 2 ms step (a 4 ms scan): the images left in pairs, about 1 ms apart, then a gap of about 7 ms.
        pace = self.line.scan_steps if self.line is not None else 4
        try:
            while kend is None or self.k < kend:
                if self.speed != speed:
                    speed, wall0, k0 = self.speed, time.monotonic(), self.k
                    perf.speed = speed
                c0 = clock()
                self.step()
                busy += clock() - c0
                n += 1
                if n >= 25:
                    parts = {"robots": self._robots_s, **(self.line.take_parts() if self.line is not None else {})}
                    self._robots_s = 0.0
                    extra = {"contacts": int(self.d.ncon)}
                    if self.line is not None:
                        extra["parcels"] = sum(1 for x in self.line.flow.parcels if x["active"])
                    snap = perf.add(float(self.d.time), n, busy, parts, **extra)
                    busy, n = 0.0, 0
                    if snap is not None:
                        for r in self.runners.values():
                            r.board.set_perf(snap)
                        if report is not None:
                            report(snap)
                if speed > 0 and self.k % pace == 0:
                    wait = wall0 + (self.k - k0) * self.dt / speed - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
        except KeyboardInterrupt:
            self.log("[cell] stopped")

    def close(self) -> None:
        if self.line is not None:
            self.line.close()


def main(argv=None) -> int:
    import argparse

    from robotnode.project import load_project

    ap = argparse.ArgumentParser(prog="robotnode cell", description="A project's robots and line in one MuJoCo.")
    ap.add_argument("project")
    ap.add_argument("--robots", help="the robots in the cell, by name, a comma between (none: no robot); default the "
                                     "project's cell.robots, else every robot")
    ap.add_argument("--no-line", action="store_true", help="the line not in the cell (robotnode line runs it)")
    ap.add_argument("--speed", type=float, help="1: real time; 0: as fast as it goes")
    ap.add_argument("--duration", type=float, help="s of the cell's time (default: until Ctrl-C)")
    ap.add_argument("--plan", action="store_true", help="print what to start, a line each, and exit")
    ap.add_argument("--bench", action="store_true", help="print the loop's pace every second (robotnode/perf.py)")
    ap.add_argument("--fieldbus-config", action="store_true", help="with --plan: print the line's fieldbus config file")
    a = ap.parse_args(argv)
    project = load_project(a.project)
    robots = None if a.robots is None else ([] if a.robots == "none" else [x for x in a.robots.split(",") if x])
    line = False if a.no_line else None
    if a.plan:
        p = plan(project, robots, line)
        if a.fieldbus_config:
            print(p["fieldbus_config"] or "")
            return 0
        if p["cell"] or p["line_in_cell"]:
            print("cell")
        for n, kind in p["standalone"].items():
            print(f"runner {kind} {p['configs'][n]}")
        if p["line_standalone"]:
            print("line")
        if p["fieldbus"]:
            print("gateway")
            for ch, prog in p["plcs"].items():
                print(f"plc {ch} {prog}")
        return 0
    cell = Cell(project, robots, line, log=lambda *x: print(*x, flush=True))
    if a.speed is not None:
        cell.speed = a.speed
    try:
        from robotnode.perf import line as perf_line

        cell.run(a.duration, (lambda p: print(f"[bench] t {cell.d.time:6.1f} s: {perf_line(p)}", flush=True))
                 if a.bench else None)
    finally:
        cell.close()
    return 0
