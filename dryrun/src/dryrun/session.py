"""A spec run end to end, on a simulator or a robot, without robot_studio: what `dryrun run` does.

    s = Session(load("spec.yaml"))
    s.prepare()                              # the robot (URDF), the actuator, the start, the commands
    s.run_simulator("mujoco")                # or s.run_hardware(...): each command through the run loop
    s.save("runs/sim")                       # NAME.npz, NAME.log.npz, result.json per command

A run records; it does not judge. The checks on the robot model (joint stops from the dynamics, torque against the
motor, self-collisions, the Pinocchio cross-check) are the analysis (`dryrun analyze`: analysis/analyze.py), which
writes analysis.json. The safety monitor runs on every tick here as everywhere, and its trips are in result.json.

Shared with robot_studio: command_hash and gate (a robot run only after a simulator run of the same commands that
the analysis passed), the operator's go, SIGTERM handled as Ctrl-C.
"""

from __future__ import annotations

import hashlib
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

from dryrun import commands, record, sequence
from dryrun.actuator import frames
from dryrun.robot import Robot
from dryrun.spec import DryRunSpec, actuator_arrays, per_joint

SIM_NAME = {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}
SERIOUS = {"nan", "contact", "collision", "joint_limit", "command_limit", "torque"}  # findings that keep a command off the robot


def command_hash(cmd: commands.Command, spec: DryRunSpec) -> str:
    """What a robot run must match in the simulator's run: the command, its start, the stop, the finish, joints, dt."""
    key = {"command": cmd.spec, "initial": cmd.initial.model_dump(mode="json") if cmd.initial else None,
           "finish": spec.finish.model_dump(mode="json"), "joints": spec.joints, "dt": spec.dt}
    if spec.stop.model_dump() != type(spec.stop)().model_dump():  # the default stop leaves earlier hashes as they were
        key["stop"] = spec.stop.model_dump(mode="json")
    return hashlib.sha256(json.dumps(key, sort_keys=True, default=str).encode()).hexdigest()[:16]


def gate(cmds: list, spec: DryRunSpec, folder: Path) -> list[str]:
    """Why these commands may not go to the robot yet. Each needs a simulator run of the same command (same hash)
    that completed, where the safety monitor would not have stopped it, and an analysis of that run (analysis.json,
    `dryrun analyze`) of the same command that found nothing serious."""
    folder = Path(folder)
    f = folder / "result.json"
    if not f.exists():
        return [f"no simulator run in {folder} (run it first, or give its folder with --after)"]
    res = json.loads(f.read_text())
    if res.get("on", "simulator") != "simulator":
        return [f"{folder} is not a simulator run"]
    rows = {r["name"]: r for r in res["commands"]}
    fa = folder / "analysis.json"
    if fa.exists():
        judged = {r["name"]: r for r in json.loads(fa.read_text())["commands"]}
    elif res.get("analysed") is False:
        judged = None
    else:  # a studio dry-run from before analysis.json: its findings are in result.json
        judged = rows
    out = []
    for c in cmds:
        r, a = rows.get(c.name), (judged or {}).get(c.name)
        h = command_hash(c, spec)
        if r is None:
            out.append(f"{c.name}: not in the simulator run {folder}")
        elif r.get("hash") != h:
            out.append(f"{c.name}: changed since the simulator run in {folder} (run it again)")
        elif r.get("error"):
            out.append(f"{c.name}: the simulator run failed: {r['error']}")
        elif r.get("trips"):
            out.append(f"{c.name}: in the simulator the safety monitor would stop it: {r['trips'][0]['text']}")
        elif not r.get("completed", True):
            out.append(f"{c.name}: the simulator run did not complete ({r.get('abort')})")
        elif judged is None:
            out.append(f"{c.name}: the simulator run in {folder} is not analysed yet (dryrun analyze {folder})")
        elif a is None or a.get("hash", h) != h:
            out.append(f"{c.name}: not in the analysis of {folder} (dryrun analyze {folder})")
        elif a.get("error"):
            out.append(f"{c.name}: the analysis failed: {a['error']}")
        elif SERIOUS & set(a.get("found") or []):
            out.append(f"{c.name}: the analysis found {', '.join(sorted(SERIOUS & set(a['found'])))}")
    return out


class Operator:
    """The operator's go (initial.confirm): Enter on the terminal."""

    def __init__(self, log):
        self.ev = threading.Event()
        self.log, self.asked = log, False

    def __call__(self) -> bool:
        if not self.asked:
            self.asked = True
            self.ev.clear()
            self.log("[hardware] at the pose and still: press Enter to record (Ctrl-C to stop and damp)")
            threading.Thread(target=lambda: (sys.stdin.readline(), self.ev.set()), daemon=True).start()
        if self.ev.is_set():
            self.asked = False
            return True
        return False


def term_as_interrupt():
    """SIGTERM (a stop from a process manager, e.g. robot_studio's external controllers) handled as Ctrl-C: the run
    loop damps the joints before the program ends, instead of leaving them to the robot's watchdog. Returns the
    previous handler (None off the main thread, where signals cannot be set)."""
    if threading.current_thread() is not threading.main_thread():
        return None

    def interrupt(*_):
        raise KeyboardInterrupt

    return signal.signal(signal.SIGTERM, interrupt)


def start_emulator(conf: dict, folder: Path, port: int = 0, log=print, python: str | None = None,
                   script: list[str] | None = None) -> tuple[subprocess.Popen, int]:
    """The emulator (backends/emulator.py) as a process of its own; (process, port) once it listens. python: the
    interpreter with mujoco (default this one); script: how to start it there (default -m dryrun.backends.emulator)."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "emulator.json"
    path.write_text(json.dumps(conf, default=lambda x: x.tolist() if isinstance(x, np.ndarray) else float(x)))
    env = dict(os.environ)
    src = str(Path(__file__).resolve().parents[1])
    env["PYTHONPATH"] = os.pathsep.join([src, *[p for p in [env.get("PYTHONPATH")] if p]])
    cmd = [python or sys.executable, *(script or ["-m", "dryrun.backends.emulator"]), "--config", str(path),
           "--port", str(port)]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    t0 = time.time()
    line = ""
    while time.time() - t0 < 120:
        line = p.stdout.readline()
        if not line and p.poll() is not None:
            break
        if " on " in line and line.startswith("emulator:"):
            port = int(line.rsplit(":", 1)[1])
            log(f"[hardware] {line.strip()}")
            threading.Thread(target=lambda: [None for _ in p.stdout], daemon=True).start()  # keep its pipe drained
            return p, port
    p.kill()
    raise RuntimeError(f"the emulator did not start: {line.strip()}")


class Session:
    def __init__(self, spec: DryRunSpec, log=print):
        self.spec, self.log = spec, log
        self.results: list[dict] = []
        self.on = "simulator"
        self.view: dict | None = None  # {"robot", "ns", "live"}: the studio's live view of each command (view.py)

    # ---- the robot, the actuator, the start, the commands ----------------------------------------------------------
    def prepare(self, only: list[str] | None = None, frames_shift: bool = True) -> None:
        s = self.spec
        self.robot = r = Robot.load(s.path(s.robot.urdf), s.joints, [s.path(p) for p in s.robot.packages],
                                    s.checks.placeholder_limit)
        r.gravity_g = tuple(s.gravity)
        names = self.names = r.names
        self.act = actuator_arrays(s.actuator, names, r.effort, r.velocity, Path(s.folder))
        self.enc_offset, self.shift = frames(self.act["encoder_bias"], self.act["bias_convention"])
        if not frames_shift:  # on the robot: its own frame
            self.enc_offset = self.shift = np.zeros(len(names))
        self.frames = commands.Frames(r.lower, r.upper, self.shift, self.enc_offset, self.act["kp"],
                                      lambda q: r.gravity(q, s.gravity), self.act["kd"])
        self.q0 = commands.initial_pose(s, names, r.lower, r.upper)
        self.log(f"[robot] {Path(s.robot.urdf).name}: {r.mass:.2f} kg in the URDF, {len(names)} joints")
        for w in r.warnings:
            self.log(f"[robot] warning: {w}")
        ph = [n for n, p in zip(names, r.placeholder) if p]
        if ph:
            self.log(f"[robot] placeholder limits (not stops): {', '.join(ph)}")
        self.log(f"[actuator] {self.act['name']}, {self.act['kind']}: kp {self.act['kp'].mean():g}, kd "
                 f"{self.act['kd'].mean():g}, effort {self.act['effort_limit'].max():g} N m, delay "
                 f"{self.act['delay_steps']} steps")
        specs = list(s.commands)
        if s.controls and frames_shift:
            specs += self._controls()
        self.cmds = [commands.build(c, s, names, self.frames) for c in specs if not only or c.name in only]
        self.log(f"[commands] {len(self.cmds)}: " + ", ".join(f"{c.name} ({c.t[-1] + s.dt:.2f} s)" for c in self.cmds))

    def _controls(self) -> list:
        """The positive controls (spec controls: true), made from the model's limits, inertias and efforts: they need
        the analysis's model (Pinocchio)."""
        try:
            import pinocchio  # noqa: F401
        except ImportError:
            self.log("[commands] controls: true needs Pinocchio (dryrun[analysis]); the positive controls are not run")
            return []
        from dryrun.analysis.analyze import Analysis

        a = Analysis(self.spec, log=lambda *x: None)
        a.prepare(with_controls=True)
        return a.specs[len(self.spec.commands):]

    def collision_guard(self):
        """The robot's collision guard (analysis/model.py Guard: Pinocchio + Coal), or None when
        safety.collision_margin is null. Raises ImportError without Pinocchio."""
        s = self.spec
        if s.safety.collision_margin is None:
            return None
        from dryrun.analysis.model import Guard, RobotModel

        model = RobotModel.load(s.path(s.robot.urdf), self.names, [s.path(p) for p in s.robot.packages],
                                s.checks.placeholder_limit, s.checks.shapes)
        if model.geom is None:
            self.log("[hardware] no collision shapes for the guard: " + "; ".join(model.warnings))
            return None
        start = np.asarray(self.q0, float) + np.asarray(self.shift, float)
        model.allow_start_overlaps(start)
        g = Guard(model, model.near_pairs(), s.safety.collision_margin, start=start)
        self.log(f"[hardware] collision guard: {len(g.active)} pairs, margin {g.margin * 1e3:g} mm, every tick")
        return g

    def safety(self, hardware: bool = False) -> dict:
        """The monitor's settings (safety.py), in the controller's frame."""
        sf, names, r = self.spec.safety, self.names, self.robot
        off = np.broadcast_to(np.asarray(self.shift, float) + np.asarray(self.enc_offset, float), (len(names),))
        pj = lambda v, d: (per_joint(v, names) if v is not None else d)  # noqa: E731
        return {"lower": np.where(~r.placeholder, r.lower + off, -np.inf),
                "upper": np.where(~r.placeholder, r.upper + off, np.inf),
                "position_margin": sf.position_margin, "max_tracking_error": pj(sf.max_tracking_error, None),
                "max_speed": pj(sf.max_speed, self.act["velocity_limit"] * 1.2),
                "max_torque": pj(sf.max_torque, self.act["effort_limit"] * 1.2),
                "max_target_step": pj(sf.max_target_step, None), "watchdog": sf.watchdog if hardware else None,
                "enforce": sf.enforce == "always" or (hardware and sf.enforce == "hardware"),
                "urdf_offset": np.broadcast_to(np.asarray(self.enc_offset, float), (len(names),)).copy()}

    def model_message(self, filter_pairs: list | None = None) -> dict:
        """The robot as a simulator backend builds it (backends/mujoco.py, backends/isaac.py)."""
        s, a = self.spec, self.act
        p = s.physics
        lim = None if p.joint_velocity_limit is None else per_joint(p.joint_velocity_limit, self.names).tolist()
        return {"urdf": str(self.robot.urdf), "joints": self.names, "dt": s.dt, "gravity": s.gravity,
                "base_height": s.robot.base_height, "ground": s.robot.ground,
                "armature": a["armature"], "damping": a["damping"], "friction": a["friction"],
                "integrator": p.integrator,
                "physics": {"position_iterations": p.position_iterations, "velocity_iterations": p.velocity_iterations,
                            "self_collisions": p.self_collisions, "joint_velocity_limit": lim},
                "filter_pairs": self.robot.filter_pairs() if filter_pairs is None else filter_pairs}

    def actuator_message(self) -> dict:
        return {k: self.act[k] for k in ("kind", "kp", "kd", "effort_limit", "saturation", "velocity_limit",
                                         "delay_steps", "encoder_bias", "bias_convention")}

    def message(self, cmd: commands.Command, view: bool = True) -> dict:
        plan = commands.plan(cmd, self.spec, self.names, self.frames, self.safety())
        if view:
            self._view(plan)
        return {"op": "dryrun", "model": self.model_message(), "actuator": self.actuator_message(), "plan": plan}

    def show_in_studio(self, robot: str, live: float = 0.0, ns: str | None = None, topic: str | None = None) -> None:
        """Send each command's angles to the studio's robot element `robot` as it runs (view.py); live: paced to
        the wall clock at that speed (simulators). topic: this fastmq topic instead of the robot's own command
        topic (a studio link: studio:dryrun_link.py)."""
        try:
            import fastmq  # noqa: F401
        except ImportError:
            self.log("[studio] no live view: fastmq is not installed (pip install 'dryrun[studio]')")
            return
        self.view = {"robot": robot, "ns": ns, "live": float(live or 0.0), "topic": topic}
        self.log(f"[studio] showing the run on the studio's robot '{robot}'" + (f" (topic {topic})" if topic else "")
                 + (f", paced at {live:g}x" if live else ", as fast as it runs"))

    def _view(self, plan: dict, hardware: bool = False) -> None:
        if self.view:
            plan["view"] = {**self.view, "shift": np.asarray(self.frames.shift, float).tolist(),
                            "live": 0.0 if hardware else self.view["live"],
                            "on": "hardware" if hardware else self.spec.simulator}

    def reference_command(self) -> commands.Command | None:
        """The reference recording's targets (spec reference.targets_key) as a replay command, or None."""
        r = self.spec.reference
        if r is None or not r.targets_key:
            return None
        from dryrun.spec import CommandSpec

        spec = CommandSpec(name="reference", kind="replay", file=r.file, key=r.targets_key, time_key=r.time_key)
        return commands.build(spec, self.spec, self.names, self.frames)

    def emulator_config(self, extra: dict | None = None) -> dict:
        """The emulator's robot (backends/emulator.py): the model and actuator, hanging at the start pose."""
        e = {**(self.spec.hardware.emulator if self.spec.hardware else {}), **(extra or {})}
        return {"model": self.model_message(), "actuator": self.actuator_message(), "joints": self.names,
                "dt": self.spec.dt, "start": np.asarray(e.get("start", self.q0), float).tolist(),
                "noise": float(e.get("noise", 0.0)), "latency_steps": int(e.get("latency_steps", 0)),
                "watchdog": float(e.get("watchdog", 0.1))}

    # ---- running ---------------------------------------------------------------------------------------------------
    def run_simulator(self, simulator: str = "mujoco") -> None:
        """Each command in the simulator, in this process: mujoco needs mujoco installed; isaac needs Isaac Sim's
        Python (the app is started here)."""
        self.on, self.simulator = "simulator", simulator
        if simulator == "mujoco":
            from dryrun.backends.mujoco import run as simulate
        elif simulator == "isaac":
            simulate = _isaac()
        else:
            raise ValueError(f"no simulator '{simulator}' (mujoco, isaac)")
        self.reference = None
        ref = self.reference_command()
        if ref is not None:  # the reference's targets replayed: what the analysis allows (its speed, torque-limit time)
            try:
                out = simulate(self.message(ref, view=False))
                self.reference = (commands.executed(ref, out, self.spec.dt), out)
                self.log(f"[run] reference: its targets replayed, {len(out['target'])} ticks")
            except Exception as e:
                self.log(f"[run] reference: the replay failed: {e}")
        for c in self.cmds:
            t0 = time.perf_counter()
            try:
                out = simulate(self.message(c))
            except Exception as e:  # one failed command does not stop the others
                self.results.append({"cmd": c, "error": f"{type(e).__name__}: {e}"})
                self.log(f"[run] {c.name}: failed: {e}")
                continue
            self._done(c, out, time.perf_counter() - t0)

    def run_hardware(self, driver=None, yes: bool = False, after: str | None = None, force: bool = False) -> int:
        """Each command on the robot (spec `hardware`), back to back; the monitor stops the run (damping) at its
        first trip, as do Ctrl-C and SIGTERM. driver: a Driver (default: from the spec). Returns 0, or 1 if not
        started or stopped, 2 if the gate refuses."""
        from dryrun.backends import Paced, make_driver

        s, hw = self.spec, self.spec.hardware
        self.on = "hardware"
        if hw is None and driver is None:
            self.log("[hardware] the spec has no `hardware` section (driver, host/port or module/cls, joint_map)")
            return 2
        if hw is not None and hw.require_dryrun and not force:
            why = gate(self.cmds, s, Path(after or f"dryrun-{s.name}-{s.simulator}").expanduser())
            if why:
                for w in why:
                    self.log(f"[hardware] not yet: {w}")
                self.log("[hardware] (--force runs without a passing simulator run)")
                return 2
            self.log(f"[hardware] the simulator run passed for {len(self.cmds)} commands")
        safety = self.safety(hardware=True)
        try:
            guard = self.collision_guard()
        except ImportError as e:
            self.log(f"[hardware] the collision guard needs Pinocchio here ({e}): pip install 'dryrun[pinocchio]', "
                     f"or set safety.collision_margin: null to run without it")
            return 2
        self.log(f"[hardware] {len(self.cmds)} commands; safety: "
                 f"{'stops at the first trip' if safety['enforce'] else 'NOT ENFORCED'}")
        if not yes:
            self.log("[hardware] the robot will move. Type yes to start: ")
            if sys.stdin.readline().strip().lower() != "yes":
                self.log("[hardware] not started")
                return 1
        emu = None
        if driver is None and hw.driver == "emulator":
            emu, port = start_emulator(self.emulator_config(), Path(self.out or "."), 0, self.log)
            hw = hw.model_copy(update={"port": port, "host": "127.0.0.1"})
        operator = Operator(self.log)
        backend = None
        term = term_as_interrupt()
        stopped = None
        try:
            drv = driver or make_driver(hw, Path(s.folder))
            backend = Paced(drv, self.names, s.dt, hw.joint_map if hw else None, hw.sign if hw else 1.0,
                            hw.offset if hw else 0.0, hw.send_gains if hw else True, hw.rate if hw else None, self.log)
            self.log(f"[hardware] connected: {len(backend.robot_info.get('joints') or self.names)} joints")
            for c in self.cmds:
                p = commands.plan(c, s, self.names, self.frames, safety, hardware=True)
                p["damping"] = per_joint(hw.damping if hw else 1.0, self.names)
                self._view(p, hardware=True)
                self.log(f"[hardware] {c.name}: {c.mode}, {c.t[-1] + s.dt:.2f} s")
                t0 = time.perf_counter()
                res = sequence.run(backend, p, ready=operator, log=lambda m, n=c.name: self.log(f"[hardware] {n}: {m}"),
                                   hardware=True, guard=guard)
                self._done(c, res, time.perf_counter() - t0)
                if res["abort"]:
                    stopped = res["abort"]
                    self.log(f"[hardware] {c.name}: STOPPED ({stopped}): the joints were damped; no further commands")
                    break
            for c in self.cmds[len(self.results):]:
                self.results.append({"cmd": c, "error": f"not run: the run stopped ({stopped})"})
        finally:
            if term is not None:
                signal.signal(signal.SIGTERM, term)
            if backend is not None:
                backend.close()
            if emu is not None:
                emu.terminate()
        return 1 if stopped else 0

    out: str | None = None

    def _done(self, c, out: dict, wall: float) -> None:
        cmd = commands.executed(c, out, self.spec.dt)
        out["timing"] = record.timing(out, self.spec.dt)
        self.results.append({"cmd": cmd, "planned": c, "out": out})
        for e in out.get("events", []):
            if e.get("text"):
                self.log(f"[run] {c.name}: {e['text']}")
        trips = out.get("trips") or []
        tm = out["timing"]
        track = f"; tracking up to {np.max(tm['tracking_max']):.3f} rad" if tm.get("tracking_max") else ""
        self.log(f"[run] {c.name}: {len(cmd.t)} ticks in {wall:.1f} s{track}; safety monitor: "
                 + (f"would stop at {trips[0]['phase']}: {trips[0]['text']}" if trips else "nothing"))

    # ---- saving ----------------------------------------------------------------------------------------------------
    def save(self, folder: str | Path) -> Path:
        out = Path(folder).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        rows = []
        for r in self.results:
            c, o = r["cmd"], r.get("out")
            planned = r.get("planned") or c
            if o is not None:
                arrays = {"time": c.t, "target": c.targets, "freq": c.freq, "start": c.start,
                          "joints": np.array(self.names)}
                arrays.update({k: v for k, v in o.items() if isinstance(v, np.ndarray)})
                np.savez_compressed(out / f"{c.name}.log.npz", **arrays)
                np.savez_compressed(out / f"{c.name}.npz", **record.collection(arrays))
            rows.append({"name": c.name, "hash": command_hash(planned, self.spec), "expect": c.expect, "note": c.note,
                         "mode": c.mode, "error": r.get("error"),
                         **({k: o.get(k) for k in ("events", "trips", "abort", "completed", "timing", "contacts",
                                                   "info", "blew_up")} if o is not None else {})})
        if getattr(self, "reference", None) is not None:
            rc, ro = self.reference
            arrays = {"time": rc.t, "target": rc.targets, "freq": rc.freq, "start": rc.start,
                      "joints": np.array(self.names), **{k: v for k, v in ro.items() if isinstance(v, np.ndarray)}}
            np.savez_compressed(out / "reference.log.npz", **arrays)
        res = {"on": self.on, "simulator": getattr(self, "simulator", None), "analysed": False,
               "spec": record.spec_dump(self.spec), "robot": {"urdf": str(self.robot.urdf), "mass": self.robot.mass,
                                                        "joints": self.names},
               "actuator": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.act.items()},
               "commands": rows}
        if getattr(self, "reference", None) is not None:
            res["reference"] = {k: self.reference[1].get(k) for k in ("contacts", "info", "blew_up")}
        (out / "result.json").write_text(json.dumps(res, indent=1, default=_json))
        return out / "result.json"


def _json(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return str(x)


def _isaac():
    """Isaac Sim started in this process (headless), and the run function of backends/isaac.py around it."""
    from isaacsim import SimulationApp

    _isaac.app = getattr(_isaac, "app", None) or SimulationApp({"headless": True})
    from dryrun.backends.isaac import run
    from dryrun.urdf.usd import convert_urdf

    state = {"attached": False}
    return lambda msg: run(msg, convert_urdf, state)
