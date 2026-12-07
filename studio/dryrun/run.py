"""The seven steps in order, for one spec. `studio dryrun SPEC` runs this and writes the report.

    result = DryRun(spec).run(out_dir)   # every command: precheck, simulation, checks; saved as npz + result.json
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from studio.dryrun import analyze, commands, precheck
from studio.dryrun.actuator import frames
from studio.dryrun.model import RobotModel
from studio.dryrun.spec import CommandSpec, DryRunSpec, actuator_arrays, per_joint

SIM_NAME = {"mujoco": "MuJoCo", "isaac": "Isaac Sim"}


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
                                      lambda q: self.model.gravity(q, s.gravity))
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
                "start": cmd.start, "targets": cmd.targets}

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
            o.checks = analyze.check(o.cmd, o.sim, self.model, self.act, s.checks, env, self.enc_offset,
                                     self.speed_limit, s.gravity)
            v = o.checks["verdict"]
            tag = "" if v is None else (" PASS" if v["pass"] else f" FAIL (missed {', '.join(v['missed']) or '-'}"
                                                                   f"{'; found ' + ', '.join(v['extra']) if not v['expect'] and v['extra'] else ''})")
            self.log(f"[6 simulate] {o.cmd.name}: {len(o.cmd.t)} steps in {time.perf_counter() - t0:.1f} s; found: "
                     f"{', '.join(o.checks['found']) or 'nothing'}{tag}; Pinocchio vs {SIM_NAME[s.simulator]} residual "
                     f"{np.nanmax(o.checks['cross']['rms']):.3f} N m rms")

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
            np.savez_compressed(out / f"{o.cmd.name}.npz", **arrays)
            rows.append({"name": o.cmd.name, "expect": o.cmd.expect, "note": o.cmd.note, "error": o.error,
                         "precheck": o.pre["findings"],
                         "found": o.checks["found"] if o.checks else None,
                         "findings": o.checks["findings"] if o.checks else None,
                         "warnings": o.checks["warnings"] if o.checks else None,
                         "verdict": o.checks["verdict"] if o.checks else None,
                         "contacts": o.sim["contacts"] if o.sim else None,
                         "sim_info": o.sim["info"] if o.sim else None,
                         "residual_rms": o.checks["cross"]["rms"].tolist() if o.checks else None})
        res = {"spec": self.spec.model_dump(), "model": self.summary, "start_overlaps": self.start_overlaps,
               "actuator": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.act.items()},
               "commands": rows}
        (out / "result.json").write_text(json.dumps(res, indent=1, default=float))
        return out / "result.json"


def main_run(spec_path: str, out: str | None, cfg=None, with_controls: bool = False, only: list[str] | None = None,
             report: bool = True, log=print, cdn: bool = False, simulator: str | None = None) -> int:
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
    verdicts = [o.checks["verdict"] for o in dr.outcomes if o.checks and o.checks["verdict"] is not None]
    failed = [o.cmd.name for o in dr.outcomes if o.error or (o.checks and o.checks["verdict"] and not o.checks["verdict"]["pass"])]
    if verdicts:
        log(f"expectations: {len(verdicts) - len(failed)}/{len(verdicts)} met" + (f"; not met: {', '.join(failed)}" if failed else ""))
    return 1 if failed else 0
