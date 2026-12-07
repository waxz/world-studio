"""The seven steps in order, for one spec. `studio dryrun SPEC` runs this and writes the report.

    result = DryRun(spec).run(out_dir)   # every command: precheck, simulation, checks; saved as npz + result.json
"""

from __future__ import annotations

import hashlib
import json
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from studio.dryrun import analyze, commands, hardware, precheck, sequence
from studio.dryrun.actuator import frames
from studio.dryrun.model import RobotModel
from studio.dryrun.spec import CommandSpec, DryRunSpec, actuator_arrays, per_joint

SIM_NAME = {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}
SERIOUS = {"nan", "contact", "joint_limit", "command_limit", "torque"}  # findings that keep a command off the robot


def command_hash(cmd: commands.Command, spec: DryRunSpec) -> str:
    """What a hardware run must match in the simulator's dry-run: the command, its start, the finish, joints, dt."""
    key = {"command": cmd.spec, "initial": cmd.initial.model_dump(mode="json") if cmd.initial else None,
           "finish": spec.finish.model_dump(mode="json"), "joints": spec.joints, "dt": spec.dt}
    return hashlib.sha256(json.dumps(key, sort_keys=True, default=str).encode()).hexdigest()[:16]


def _pose_text(p) -> str:
    if isinstance(p, str):
        return {"first_target": "the command's first target", "zero": "all zero", "urdf": "the URDF's zero"}[p]
    if hasattr(p, "file"):
        return f"row {p.row} of {p.key} in {Path(p.file).name}"
    return "set per joint"


def describe_start(ini) -> str:
    """Step 5 in words: where the joints are held before the command, and how they get there."""
    how = {"placed": "placed there at rest",
           "ramp": f"a {ini.ramp:g} s move there from {_pose_text(ini.from_)}",
           "jump": f"targets stepped there from {_pose_text(ini.from_)}"}[ini.start]
    held = "held against gravity (settle)" if ini.hold_target == "settle" else "targets at the pose"
    return f"pose: {_pose_text(ini.pose)}; {how}; {ini.hold:g} s still ({held}); then the command from t = 0"


@dataclass
class Outcome:
    cmd: commands.Command
    pre: dict
    sim: dict | None = None
    checks: dict | None = None
    error: str | None = None
    planned: commands.Command | None = None


@dataclass
class DryRun:
    spec: DryRunSpec
    log: callable = print
    model: RobotModel = None
    act: dict = None
    outcomes: list[Outcome] = field(default_factory=list)
    reference: dict = field(default_factory=dict)

    # ---- steps 1, 4, 5 ---------------------------------------------------------------------------------------------
    def prepare(self, with_controls: bool = False) -> None:
        s = self.spec
        self.model = RobotModel.load(s.path(s.robot.urdf), s.joints, [s.path(p) for p in s.robot.packages],
                                     s.checks.placeholder_limit, s.checks.shapes)
        names = self.model.names
        self.act = actuator_arrays(s.actuator, names, self.model.effort, self.model.velocity, Path(s.folder))
        self.enc_offset, self.shift = frames(self.act["encoder_bias"], self.act["bias_convention"])
        self.frames = commands.Frames(self.model.lower, self.model.upper, self.shift, self.enc_offset, self.act["kp"],
                                      lambda q: self.model.gravity(q, s.gravity), self.act["kd"])
        self.q0 = commands.initial_pose(s, names, self.model.lower, self.model.upper)
        self.start_overlaps = self.model.allow_start_overlaps(self.q0 + self.shift)
        self.summary = self.model.summary(self.q0 + self.shift)
        self.log(f"[1 model] {Path(s.robot.urdf).name}: {self.summary['mass']:.2f} kg, {len(names)} joints, "
                 f"{self.summary['collision_shapes']} collision shapes, {self.summary['collision_pairs']} pairs checked")
        for w in self.summary["warnings"]:
            self.log(f"[1 model] warning: {w}")
        ph = [j.name for j in self.model.joints if j.placeholder]
        if ph:
            self.log(f"[1 model] placeholder limits (not stops): {', '.join(ph)}")
        self.speed_limit = (per_joint(s.checks.max_speed, names) if s.checks.max_speed is not None
                            else self.act["velocity_limit"].copy())
        self.log(f"[4 actuator] {self.act['name']}, {self.act['kind']} in {SIM_NAME[s.simulator]}: kp {self.act['kp'].mean():g}, kd {self.act['kd'].mean():g}, effort "
                 f"{self.act['effort_limit'].max():g} N m, delay {self.act['delay_steps']} steps")
        for note in self.act.get("notes", []):
            self.log(f"[4 actuator] note: {note}")
        self.log(f"[5 start] {describe_start(s.initial)}")
        self.specs = list(s.commands)
        if with_controls:
            centre = self._centre()
            inertia = np.array([self.summary["joints"][i]["inertia_at_start"] for i in range(len(names))])
            self.specs += commands.controls(
                names, self.model.lower, self.model.upper, np.array([j.placeholder for j in self.model.joints]),
                self.act["effort_limit"], inertia + self.act["armature"], self.act["damping"], centre,
                self.act["kp"], speed_limit=per_joint(s.checks.max_speed, names) if s.checks.max_speed is not None else None)
        self.cmds = [commands.build(c, s, names, self.frames) for c in self.specs]
        for c in self.cmds:
            if c.spec.get("initial"):
                self.log(f"[5 start] {c.name}: {describe_start(c.initial)}")
        self.log(f"[2 commands] {len(self.cmds)}: " + ", ".join(f"{c.name} ({c.t[-1] + s.dt:.2f} s)" for c in self.cmds))

    def _centre(self) -> np.ndarray:
        """A pose that passes every check: the first command's mean target, else the start pose."""
        if self.spec.commands:
            c = commands.build(self.spec.commands[0], self.spec, self.model.names, self.frames)
            return c.targets[c.n_pre:].mean(0)
        return self.q0

    # ---- step 3 ----------------------------------------------------------------------------------------------------
    def precheck(self) -> None:
        g = self.spec.gravity
        self.outcomes = []
        for c in self.cmds:
            pre = precheck.precheck(c, self.model, self.act, g, self.spec.checks, self.speed_limit, self.enc_offset)
            self.outcomes.append(Outcome(c, pre))
            kinds = sorted({f["kind"] for f in pre["findings"]})
            self.log(f"[3 precheck] {c.name}: " + (", ".join(kinds) if kinds else "nothing found"))

    # ---- step 6 ----------------------------------------------------------------------------------------------------
    def safety(self, hardware: bool = False, frames: commands.Frames | None = None) -> dict:
        """The monitor's settings (safety.py), in the controller's frame."""
        sf, names = self.spec.safety, self.model.names
        fr = frames or self.frames
        real = np.array([not j.placeholder for j in self.model.joints])
        off = np.broadcast_to(np.asarray(fr.shift, float) + np.asarray(fr.enc_offset, float), (len(names),))
        pj = lambda v, d: (per_joint(v, names) if v is not None else d)  # noqa: E731
        return {"lower": np.where(real, self.model.lower + off, -np.inf), "upper": np.where(real, self.model.upper + off, np.inf),
                "position_margin": sf.position_margin, "max_tracking_error": pj(sf.max_tracking_error, None),
                "max_speed": pj(sf.max_speed, self.act["velocity_limit"] * 1.2),
                "max_torque": pj(sf.max_torque, self.act["effort_limit"] * 1.2),
                "max_target_step": pj(sf.max_target_step, None), "watchdog": sf.watchdog if hardware else None,
                "enforce": sf.enforce == "always" or (hardware and sf.enforce == "hardware")}

    def _message(self, cmd: commands.Command) -> dict:
        s, a = self.spec, self.act
        return {"op": "dryrun",
                "model": {"urdf": str(self.model.urdf), "joints": self.model.names, "dt": s.dt, "gravity": s.gravity,
                          "base_height": s.robot.base_height, "ground": s.robot.ground,
                          "armature": a["armature"], "damping": a["damping"], "friction": a["friction"],
                          "integrator": s.physics.integrator, "physics": self._physics(),
                          "filter_pairs": self._filter_pairs()},
                "actuator": {k: a[k] for k in ("kind", "kp", "kd", "effort_limit", "saturation", "velocity_limit",
                                               "delay_steps", "encoder_bias", "bias_convention")},
                "plan": commands.plan(cmd, s, self.model.names, self.frames, self.safety())}

    def _filter_pairs(self) -> list[list[str]]:
        """Pairs of links the checks leave out (Pinocchio's rule): for a simulator that would collide them."""
        out = set()
        for a, b, _ in self.model.pairs_skipped:
            la, lb = self.model.body_of(a), self.model.body_of(b)
            if la != lb:
                out.add(tuple(sorted((la, lb))))
        return [list(p) for p in sorted(out)]

    def _physics(self) -> dict:
        p = self.spec.physics
        lim = None if p.joint_velocity_limit is None else per_joint(p.joint_velocity_limit, self.model.names).tolist()
        return {"position_iterations": p.position_iterations, "velocity_iterations": p.velocity_iterations,
                "self_collisions": p.self_collisions, "joint_velocity_limit": lim}

    def simulate(self, client) -> None:
        s = self.spec
        env = {}
        if s.reference is not None:
            r = s.reference
            ref_q = commands._load_targets(s.path(r.file), r.key, r.time_key, self.model.names, "joints")[1]
            ref_cmd = ref_sim = body = None
            if r.targets_key:  # its commands replayed: the torque-limit time and peak speeds the real test had
                spec = CommandSpec(name="reference", kind="replay", file=r.file, key=r.targets_key, time_key=r.time_key)
                ref_cmd = commands.build(spec, s, self.model.names, self.frames)
                ref_sim = {k: v for k, v in client.request(self._message(ref_cmd), timeout=1800).items() if k != "ok"}
                ref_cmd = commands.executed(ref_cmd, ref_sim, s.dt)
                n = ref_cmd.n_pre
                body = {k: v[n:] for k, v in ref_sim.items()
                        if isinstance(v, np.ndarray) and v.ndim and len(v) == len(ref_cmd.t)}
            env = analyze.envelope(ref_q, body, s.dt, r)
            self.reference = {"cmd": ref_cmd, "sim": ref_sim, "q": ref_q, "env": env}
            self.log(f"[6 reference] {Path(r.file).name}: range of {len(ref_q)} recorded steps"
                     + (f"; its replay is at the torque limit for up to {env['sat'].max():.3f} s and reaches "
                        f"{env['speed'].max():.2f} rad/s" if body else ""))
        self.env = env
        for o in self.outcomes:
            t0 = time.perf_counter()
            try:
                reply = client.request(self._message(o.cmd), timeout=1800)
            except Exception as e:  # one failed command does not stop the others
                o.error = str(e)
                self.log(f"[6 simulate] {o.cmd.name}: failed: {e}")
                continue
            o.sim = {k: v for k, v in reply.items() if k != "ok"}
            o.planned = o.cmd
            o.cmd = commands.executed(o.cmd, o.sim, s.dt)
            if len(o.cmd.t) != len(o.planned.t):  # held longer (settle): the precheck on what ran
                o.pre = precheck.precheck(o.cmd, self.model, self.act, s.gravity, s.checks, self.speed_limit,
                                          self.enc_offset)
            for e in o.sim.get("events", []):
                if e.get("text"):
                    self.log(f"[6 simulate] {o.cmd.name}: {e['text']}")
            o.sim["timing"] = hardware.timing(o.sim, s.dt)
            o.checks = analyze.check(o.cmd, o.sim, self.model, self.act, s.checks, env, self.enc_offset,
                                     self.speed_limit, s.gravity)
            v = o.checks["verdict"]
            tag = "" if v is None else (" PASS" if v["pass"] else f" FAIL (missed {', '.join(v['missed']) or '-'}"
                                                                   f"{'; found ' + ', '.join(v['extra']) if not v['expect'] and v['extra'] else ''})")
            self.log(f"[6 simulate] {o.cmd.name}: {len(o.cmd.t)} steps in {time.perf_counter() - t0:.1f} s; found: "
                     f"{', '.join(o.checks['found']) or 'nothing'}{tag}; Pinocchio vs {SIM_NAME[s.simulator]} residual "
                     f"{np.nanmax(o.checks['cross']['rms']):.3f} N m rms")
            trips = o.sim.get("trips") or []
            if trips:
                tr = trips[0]
                when = f"t = {tr['t']:.3f} s" if np.isfinite(tr["t"]) else f"{tr['step'] * s.dt:.3f} s into the run"
                self.log(f"[6 safety] {o.cmd.name}: on the robot the monitor would stop at {when} "
                         f"({tr['phase']}): {tr['text']}" + (f"; {len(trips) - 1} more" if len(trips) > 1 else ""))

    # ---- saving ----------------------------------------------------------------------------------------------------
    def save(self, out: Path) -> Path:
        out.mkdir(parents=True, exist_ok=True)
        rows = []
        for o in self.outcomes:
            arrays = {"time": o.cmd.t, "target": o.cmd.targets, "freq": o.cmd.freq, "start": o.cmd.start,
                      "joints": np.array(self.model.names)}
            if o.sim:
                arrays.update({k: v for k, v in o.sim.items() if isinstance(v, np.ndarray)})
                arrays["tau_joint"] = analyze.joint_side(o.sim, self.act)
                arrays["residual"] = o.checks["cross"]["residual"]
            np.savez_compressed(out / f"{o.cmd.name}.log.npz", **arrays)
            np.savez_compressed(out / f"{o.cmd.name}.npz", **collection(arrays))
            rows.append({"name": o.cmd.name, "hash": command_hash(o.planned or o.cmd, self.spec), "expect": o.cmd.expect, "note": o.cmd.note, "error": o.error,
                         "precheck": o.pre["findings"],
                         "found": o.checks["found"] if o.checks else None,
                         "findings": o.checks["findings"] if o.checks else None,
                         "warnings": o.checks["warnings"] if o.checks else None,
                         "verdict": o.checks["verdict"] if o.checks else None,
                         "contacts": o.sim["contacts"] if o.sim else None,
                         "events": o.sim.get("events") if o.sim else None,
                         "trips": o.sim.get("trips") if o.sim else None,
                         "abort": o.sim.get("abort") if o.sim else None,
                         "mode": o.cmd.mode,
                         "timing": o.sim.get("timing") if o.sim else None,
                         "sim_info": o.sim["info"] if o.sim else None,
                         "residual_rms": o.checks["cross"]["rms"].tolist() if o.checks else None})
        res = {"on": getattr(self, "on", "simulator"), "spec": self.spec.model_dump(), "model": self.summary, "start_overlaps": self.start_overlaps,
               "actuator": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.act.items()},
               "commands": rows}
        (out / "result.json").write_text(json.dumps(res, indent=1, default=float))
        return out / "result.json"


def collection(arrays: dict) -> dict:
    """The command alone (NAME.npz): the ticks of the record phase, time from 0 at its first, sample k the state
    before command k. The way there and back (approach, hold, settle, stop, finish, release) stays in NAME.log.npz."""
    if "phase" not in arrays:
        return arrays
    rec = np.asarray(arrays["phase"]) == sequence.PHASES.index("record")
    n = len(rec)
    return {k: (v[rec] if k not in ("joints", "start") and isinstance(v, np.ndarray) and v.ndim and len(v) == n else v)
            for k, v in arrays.items()}


def main_run(spec_path: str, out: str | None, cfg=None, with_controls: bool = False, only: list[str] | None = None,
             report: bool = True, log=print, cdn: bool = False, simulator: str | None = None, gif: bool = False) -> int:
    from studio.config import load_config
    from studio.dryrun.spec import load
    from studio.worker_client import WorkerClient

    spec = load(spec_path)
    if simulator:
        spec.simulator = simulator
    dr = DryRun(spec, log=log)
    dr.prepare(with_controls or spec.controls)
    if only:
        dr.cmds = [c for c in dr.cmds if c.name in only]
    dr.precheck()
    cfg = cfg or load_config(None)[0]
    with WorkerClient.from_config(cfg, spec.simulator) as client:
        dr.simulate(client)
    folder = Path(out or f"dryrun-{spec.name}-{spec.simulator}").expanduser()
    dr.save(folder)
    if report:
        from studio.dryrun.report import write

        html = write(dr, folder / "report.html", cdn=cdn)
        log(f"[7 report] {html}")
    if gif:
        from studio.dryrun.render import render_folder

        render_folder(spec_path, folder, cfg, only, log=log)
    verdicts = [o.checks["verdict"] for o in dr.outcomes if o.checks and o.checks["verdict"] is not None]
    failed = [o.cmd.name for o in dr.outcomes if o.error or (o.checks and o.checks["verdict"] and not o.checks["verdict"]["pass"])]
    if verdicts:
        log(f"expectations: {len(verdicts) - len(failed)}/{len(verdicts)} met" + (f"; not met: {', '.join(failed)}" if failed else ""))
    return 1 if failed else 0


# ---- on the real robot ------------------------------------------------------------------------------------------
def gate(dr: DryRun, folder: Path) -> list[str]:
    """Why these commands may not go to the robot yet: each needs a simulator dry-run of the same command (same hash)
    that ran, found nothing serious and where the safety monitor would not have stopped."""
    f = folder / "result.json"
    if not f.exists():
        return [f"no simulator dry-run in {folder} (run `studio dryrun SPEC` first, or give its folder with --after)"]
    res = json.loads(f.read_text())
    if res.get("on", "simulator") != "simulator":
        return [f"{folder} is not a simulator dry-run"]
    rows = {r["name"]: r for r in res["commands"]}
    out = []
    for o in dr.outcomes:
        r = rows.get(o.cmd.name)
        h = command_hash(o.cmd, dr.spec)
        if r is None:
            out.append(f"{o.cmd.name}: not in the dry-run {folder}")
        elif r.get("hash") != h:
            out.append(f"{o.cmd.name}: changed since the dry-run in {folder} (run it again)")
        elif r.get("error"):
            out.append(f"{o.cmd.name}: the dry-run failed: {r['error']}")
        elif r.get("trips"):
            out.append(f"{o.cmd.name}: in the dry-run the safety monitor would stop it: {r['trips'][0]['text']}")
        elif SERIOUS & set(r.get("found") or []):
            out.append(f"{o.cmd.name}: the dry-run found {', '.join(sorted(SERIOUS & set(r['found'])))}")
    return out


def emulator_config(dr: DryRun, extra: dict | None = None) -> dict:
    """The emulator's robot (robot_emulator.py): the dry-run's model and actuator, hanging at the start pose."""
    msg = dr._message(dr.cmds[0]) if dr.cmds else None
    model = msg["model"] if msg else None
    act = msg["actuator"] if msg else None
    e = {**(dr.spec.hardware.emulator if dr.spec.hardware else {}), **(extra or {})}
    return {"model": model, "actuator": act, "joints": dr.model.names, "dt": dr.spec.dt,
            "start": np.asarray(e.get("start", dr.q0), float).tolist(), "noise": float(e.get("noise", 0.0)),
            "latency_steps": int(e.get("latency_steps", 0)), "watchdog": float(e.get("watchdog", 0.1))}


def start_emulator(cfg, conf: dict, folder: Path, port: int = 0, log=print) -> tuple[subprocess.Popen, int]:
    """The emulator in the MuJoCo venv; (process, port) once it listens."""
    from studio.config import load_config

    cfg = cfg or load_config(None)[0]
    py = cfg.simulators["mujoco"].python_path()
    if py is None:
        raise RuntimeError("the emulator runs in the MuJoCo venv: set python under [simulators.mujoco]")
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "emulator.json"
    path.write_text(json.dumps(conf, default=lambda x: x.tolist() if isinstance(x, np.ndarray) else float(x)))
    script = Path(__file__).resolve().parents[1] / "workers" / "robot_emulator.py"
    p = subprocess.Popen([str(py), "-I", str(script), "--config", str(path), "--port", str(port)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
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


class _Operator:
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


def _term_as_interrupt():
    """SIGTERM (a stop from a process manager, e.g. the studio's external controllers) handled as Ctrl-C: the run loop
    damps the joints before the program ends, instead of leaving them to the robot's watchdog. Returns the previous
    handler (None off the main thread, where signals cannot be set)."""
    if threading.current_thread() is not threading.main_thread():
        return None

    def interrupt(*_):
        raise KeyboardInterrupt

    return signal.signal(signal.SIGTERM, interrupt)


def main_hardware(spec_path: str, out: str | None, cfg=None, only: list[str] | None = None, yes: bool = False,
                  force: bool = False, after: str | None = None, report: bool = True, log=print, cdn: bool = False,
                  gif: bool = False) -> int:
    """The spec's commands on the real robot (spec `hardware`), each as in the dry-run: approach, hold, settle, the
    operator's go, the command, the finish; the safety monitor stops the run (damping) at its first trip."""
    from studio.dryrun.spec import load

    spec = load(spec_path)
    hw = spec.hardware
    if hw is None:
        log("the spec has no `hardware` section (driver, host/port or module/cls, joint_map): see docs/dryrun.md")
        return 2
    dr = DryRun(spec, log=log)
    dr.on = "hardware"
    dr.prepare(False)
    names = dr.model.names
    fr = commands.Frames(dr.model.lower, dr.model.upper, 0.0, 0.0, dr.act["kp"],
                         lambda q: dr.model.gravity(q, spec.gravity), dr.act["kd"])  # the robot's own frame
    emu_conf = emulator_config(dr) if hw.driver == "emulator" else None  # the simulator's model, before the frames go
    dr.cmds = [commands.build(c, spec, names, fr) for c in dr.specs if not only or c.name in only]
    dr.enc_offset = dr.shift = np.zeros(len(names))
    dr.precheck()
    folder = Path(out or f"hardware-{spec.name}").expanduser()
    if hw.require_dryrun and not force:
        why = gate(dr, Path(after or f"dryrun-{spec.name}-{spec.simulator}").expanduser())
        if why:
            for w in why:
                log(f"[hardware] not yet: {w}")
            log("[hardware] (--force runs without a passing dry-run)")
            return 2
        log(f"[hardware] the simulator's dry-run passed for {len(dr.cmds)} commands")
    safety = dr.safety(hardware=True, frames=fr)
    total = sum(c.t[-1] - c.t[0] + spec.dt for c in dr.cmds)
    log(f"[hardware] {hw.driver}" + (f" {hw.host}:{hw.port}" if hw.driver == "tcp" else "") + f": {len(dr.cmds)} commands, "
        f"about {total:.0f} s plus the moves; safety: {'stops at the first trip' if safety['enforce'] else 'NOT ENFORCED'}"
        f", tracking {spec.safety.max_tracking_error} rad, damping kd {hw.damping}")
    if not yes:
        log("[hardware] the robot will move. Type yes to start: ")
        if sys.stdin.readline().strip().lower() != "yes":
            log("[hardware] not started")
            return 1
    emu = None
    if hw.driver == "emulator":
        emu, port = start_emulator(cfg, emu_conf, folder, 0, log)
        hw = hw.model_copy(update={"port": port, "host": "127.0.0.1"})
    operator = _Operator(log)
    backend = None
    term = _term_as_interrupt()
    try:
        backend = hardware.HardwareBackend(hardware.make_driver(hw, Path(spec.folder)), names, spec.dt, hw.joint_map,
                                           hw.sign, hw.offset, hw.send_gains, hw.rate, log)
        log(f"[hardware] connected: {len(backend.robot_info.get('joints') or names)} joints"
            + (f" at {backend.robot_info['rate']:g} Hz" if backend.robot_info.get("rate") else ""))
        # the commands back to back: no pause between them (the robot's watchdog would damp it); the analysis after
        plans = []
        for o in dr.outcomes:
            p = commands.plan(o.cmd, spec, names, fr, safety, hardware=True)
            p["damping"] = per_joint(hw.damping, names)
            plans.append(p)
        results, stopped = [], None
        for o, p in zip(dr.outcomes, plans):
            log(f"[hardware] {o.cmd.name}: {o.cmd.mode}, {o.cmd.t[-1] + spec.dt:.2f} s")
            res = sequence.run(backend, p, ready=operator, log=lambda m, n=o.cmd.name: log(f"[hardware] {n}: {m}"),
                               hardware=True)
            results.append(res)
            if res["abort"]:
                stopped = res["abort"]
                log(f"[hardware] {o.cmd.name}: STOPPED ({stopped}): the joints were damped; no further commands")
                break
        for o, res in zip(dr.outcomes, results):
            o.sim = hardware.as_sim(res, dr.act)
            o.sim["timing"] = hardware.timing(res, spec.dt)
            o.planned = o.cmd
            o.cmd = commands.executed(o.cmd, res, spec.dt)
            if len(o.cmd.t) != len(o.planned.t):
                o.pre = precheck.precheck(o.cmd, dr.model, dr.act, spec.gravity, spec.checks, dr.speed_limit, dr.enc_offset)
            o.checks = analyze.check(o.cmd, o.sim, dr.model, dr.act, spec.checks, {}, dr.enc_offset, dr.speed_limit,
                                     spec.gravity)
            tm = o.sim["timing"]
            log(f"[hardware] {o.cmd.name}: {len(o.cmd.t)} ticks, period {tm.get('period_mean_ms', 0):.2f} ms "
                f"(p99 {tm.get('period_p99_ms', 0):.2f}, max {tm.get('period_max_ms', 0):.2f}), {tm.get('late_ticks', 0)} "
                f"late; tracking up to {np.max(tm.get('tracking_max', [0])):.3f} rad; found: "
                f"{', '.join(o.checks['found']) or 'nothing'}; Pinocchio vs measured torque "
                f"{np.nanmax(o.checks['cross']['rms']):.2f} N m rms")
        for o in dr.outcomes[len(results):]:
            o.error = f"not run: the run stopped ({stopped})"
    finally:
        if term is not None:
            signal.signal(signal.SIGTERM, term)
        if backend is not None:
            backend.close()
        if emu is not None:
            emu.terminate()
    dr.save(folder)
    if report:
        from studio.dryrun.report import write

        log(f"[7 report] {write(dr, folder / 'report.html', cdn=cdn)}")
    if gif:
        from studio.dryrun.render import render_folder

        render_folder(spec_path, folder, cfg, only, log=log)
    return 1 if any(o.error or (o.sim and o.sim.get("abort")) for o in dr.outcomes) else 0


def main_compare(spec_path: str, hw_folder: str, out: str | None, cfg=None, simulator: str | None = None,
                 log=print) -> int:
    """The robot's run replayed in the simulator: the commands the robot got (every tick, as recorded), from the angles
    it started at, at rest. Per joint, how far the simulated angle is from the measured one."""
    from studio.config import load_config
    from studio.dryrun.spec import load
    from studio.worker_client import WorkerClient

    spec = load(spec_path)
    if simulator:
        spec.simulator = simulator
    dr = DryRun(spec, log=log)
    dr.prepare(False)
    names = dr.model.names
    hwdir = Path(hw_folder).expanduser()
    res = json.loads((hwdir / "result.json").read_text())
    folder = Path(out or f"compare-{spec.name}-{spec.simulator}").expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    cfg = cfg or load_config(None)[0]
    rows, figs = [], []
    with WorkerClient.from_config(cfg, spec.simulator) as client:
        for r in res["commands"]:
            f = hwdir / f"{r['name']}.log.npz"  # the whole run: from the angles it started at
            if not f.exists():
                f = hwdir / f"{r['name']}.npz"  # a folder from before the logs
            if not f.exists():
                continue
            d = np.load(f)
            if "q_enc" not in d or not len(d["q_enc"]):
                continue
            q0 = d["q_enc"][0]
            n = len(d["target"])
            plan = {"dt": spec.dt, "joints": names, "start": dr.frames.recorded(q0), "pose": q0,
                    "kp": dr.act["kp"], "kd": dr.act["kd"],
                    "approach": {"to": d["target"][0], "jump": True}, "hold": 0.0, "settle": None, "confirm": False,
                    "record": {"q": d["target"], "dq": d["dq_target"], "tau": d["tau_ff"], "kp": d["kp"], "kd": d["kd"]},
                    "finish": {"to": None}, "safety": {}}
            msg = dr._message(dr.cmds[0]) if dr.cmds else None
            msg["plan"] = plan
            sim = client.request(msg, timeout=1800)
            qs = np.asarray(sim["q_enc"])[:n]
            qh = d["q_enc"][:len(qs)]
            ph = d["phase"][:len(qs)]
            err = qs - qh
            rec = ph == 4
            rms = lambda x: np.sqrt(np.nanmean(x ** 2, 0))  # noqa: E731
            row = {"name": r["name"], "steps": int(len(qs)), "rms": rms(err).tolist(),
                   "rms_record": rms(err[rec]).tolist() if rec.any() else None, "max": np.nanmax(np.abs(err), 0).tolist()}
            rows.append(row)
            np.savez_compressed(folder / f"{r['name']}.npz", time=d["time"][:len(qs)], hardware=qh, sim=qs,
                                target=d["target"][:len(qs)], phase=ph, joints=np.array(names))
            log(f"[compare] {r['name']}: {SIM_NAME[spec.simulator]} vs the robot, rms {np.degrees(np.mean(row['rms'])):.2f} deg "
                f"(worst {names[int(np.argmax(row['rms']))]} {np.degrees(np.max(row['rms'])):.2f} deg)")
            figs.append((r["name"], d["time"][:len(qs)], qh, qs, d["target"][:len(qs)]))
    (folder / "compare.json").write_text(json.dumps({"hardware": str(hwdir), "simulator": spec.simulator,
                                                     "joints": names, "commands": rows}, indent=1))
    _compare_html(folder / "compare.html", spec, names, figs, rows)
    log(f"[compare] {folder / 'compare.html'}")
    return 0


def _compare_html(path: Path, spec, names, figs, rows) -> None:
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    parts = []
    for (name, t, qh, qs, tg), row in zip(figs, rows):
        stride = max(1, len(t) // 4000)
        fig = make_subplots(rows=(len(names) + 2) // 3, cols=3, subplot_titles=[
            f"{n}: rms {np.degrees(r):.2f} deg" for n, r in zip(names, row["rms"])], shared_xaxes=True)
        for i in range(len(names)):
            rr, cc = i // 3 + 1, i % 3 + 1
            for y, label, color, dash in ((tg, "target", "#9aa0a6", "dot"), (qh, "robot", "#1a73e8", None),
                                          (qs, SIM_NAME[spec.simulator], "#e8710a", None)):
                fig.add_trace(go.Scatter(x=t[::stride], y=y[::stride, i], name=label, legendgroup=label,
                                         showlegend=i == 0, line=dict(color=color, width=1.5, dash=dash)), rr, cc)
        fig.update_layout(height=230 * ((len(names) + 2) // 3), title=f"{name}: the robot and its replay in "
                          f"{SIM_NAME[spec.simulator]} (angle, rad)", margin=dict(l=40, r=20, t=60, b=30))
        parts.append(fig.to_html(full_html=False, include_plotlyjs="cdn" if not parts else False))
    path.write_text("<!doctype html><meta charset='utf-8'><title>Robot vs simulator</title><body>" + "".join(parts))
