"""The analysis of a run: what `dryrun analyze FOLDER` does with a folder `dryrun run` (or `studio dryrun`) wrote.

    a = Analysis.from_folder("runs/sim")    # the spec from result.json (or spec=...), the recordings of the folder
    a.save_analysis("runs/sim")             # analysis.json: the findings per command, the verdict, the cross-check
    a.report("runs/sim")                    # report.html

The steps, per command:
  1. the robot model (model.py: Pinocchio + Coal): mass, joints, limits, collision pairs, gravity and inertia at the
     start;
  3. the precheck (precheck.py): the targets on the model alone;
  6. the checks on the recorded run (checks.py): joint stops, commands beyond the limits, the torque limit, speed,
     self-collision, the reference's range; Pinocchio's inverse dynamics against the simulator's torques.
A robot's run (result.json `on: hardware`) goes through the same checks with the measured state (checks.as_sim).

The run decides nothing; the analysis does, and the gate for the robot (session.gate) reads analysis.json. The
analysis needs Pinocchio (`pip install 'dryrun[analysis]'`); the run does not, so a run made on the robot's computer
is analysed on a PC.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from dryrun import commands
from dryrun.actuator import frames
from dryrun.analysis import checks, precheck
from dryrun.analysis.model import Guard, RobotModel
from dryrun.record import collection, spec_dump
from dryrun.spec import CommandSpec, DryRunSpec, actuator_arrays, per_joint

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
    planned: commands.Command | None = None


@dataclass
class Analysis:
    spec: DryRunSpec
    log: callable = print
    model: RobotModel = None
    act: dict = None
    outcomes: list[Outcome] = field(default_factory=list)
    reference: dict = field(default_factory=dict)
    env: dict = field(default_factory=dict)
    on: str = "simulator"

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
        self.guard = None
        if s.safety.collision_margin is not None and self.model.geom is not None:
            self.guard = Guard(self.model, self.model.near_pairs(), s.safety.collision_margin, start=self.q0 + self.shift)
            close = int(np.sum(self.guard.margins[self.guard.active] < self.guard.margin))
            self.log(f"[1 model] collision guard: {len(self.guard.active)} of {self.summary['collision_pairs']} pairs "
                     f"can come close, margin {self.guard.margin * 1e3:g} mm"
                     + (f" ({close} pairs closer at the start: half their distance)" if close else ""))
        self.log(f"[1 model] {Path(s.robot.urdf).name}: {self.summary['mass']:.2f} kg, {len(names)} joints, "
                 f"{self.summary['collision_shapes']} collision shapes, {self.summary['collision_pairs']} pairs checked")
        for w in self.summary["warnings"]:
            self.log(f"[1 model] warning: {w}")
        ph = [j.name for j in self.model.joints if j.placeholder]
        if ph:
            self.log(f"[1 model] placeholder limits (not stops): {', '.join(ph)}")
        self.speed_limit = (per_joint(s.checks.max_speed, names) if s.checks.max_speed is not None
                            else self.act["velocity_limit"].copy())
        self.log(f"[4 actuator] {self.act['name']}, {self.act['kind']} in {SIM_NAME[s.simulator]}: kp "
                 f"{self.act['kp'].mean():g}, kd {self.act['kd'].mean():g}, effort "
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
                self.act["kp"], speed_limit=per_joint(s.checks.max_speed, names) if s.checks.max_speed is not None else None,
                collision=self._collision(centre))
        self.cmds = [commands.build(c, s, names, self.frames) for c in self.specs]
        for c in self.cmds:
            if c.spec.get("initial"):
                self.log(f"[5 start] {c.name}: {describe_start(c.initial)}")
        self.log(f"[2 commands] {len(self.cmds)}: " + ", ".join(f"{c.name} ({c.t[-1] + s.dt:.2f} s)" for c in self.cmds))

    def robot_frame(self) -> commands.Frames:
        """On the robot: its own frame (no encoder bias, no shift); the commands rebuilt in it."""
        s = self.spec
        fr = commands.Frames(self.model.lower, self.model.upper, 0.0, 0.0, self.act["kp"],
                             lambda q: self.model.gravity(q, s.gravity), self.act["kd"])
        self.cmds = [commands.build(c, s, self.model.names, fr) for c in self.specs if c.name in
                     {x.name for x in self.cmds}]
        self.enc_offset = self.shift = np.zeros(len(self.model.names))
        return fr

    def _collision(self, centre: np.ndarray):
        """The collision control's pose (model.collision_pose), with its bodies' names; None without one."""
        if self.guard is None:
            return None
        found = self.model.collision_pose(centre)
        if found is None:
            self.log("[2 commands] no pose near the centre where the robot's own shapes overlap: no collision control")
            return None
        pose, moved, a, b = found
        return pose, moved, self.model.body_of(a), self.model.body_of(b)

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
        return {"lower": np.where(real, self.model.lower + off, -np.inf),
                "upper": np.where(real, self.model.upper + off, np.inf),
                "position_margin": sf.position_margin, "max_tracking_error": pj(sf.max_tracking_error, None),
                "max_speed": pj(sf.max_speed, self.act["velocity_limit"] * 1.2),
                "max_torque": pj(sf.max_torque, self.act["effort_limit"] * 1.2),
                "max_target_step": pj(sf.max_target_step, None), "watchdog": sf.watchdog if hardware else None,
                "enforce": sf.enforce == "always" or (hardware and sf.enforce == "hardware"),
                "urdf_offset": np.broadcast_to(np.asarray(fr.enc_offset, float), (len(names),)).copy()}

    def set_reference(self, replay: tuple[commands.Command, dict] | None = None) -> dict:
        """The reference's envelope (checks.envelope): its recorded range, and from its replay in the simulator
        (replay: the replay command and what the simulator returned) the peak speed and torque-limit time."""
        s = self.spec
        if s.reference is None:
            self.env = {}
            return self.env
        r = s.reference
        ref_q = commands._load_targets(s.path(r.file), r.key, r.time_key, self.model.names, "joints")[1]
        ref_cmd = ref_sim = body = None
        if replay is not None:
            ref_cmd, ref_sim = replay
            n = ref_cmd.n_pre
            body = {k: v[n:] for k, v in ref_sim.items() if isinstance(v, np.ndarray) and v.ndim and len(v) == len(ref_cmd.t)}
        elif r.targets_key:
            self.log("[6 reference] the run has no replay of the reference's targets: its range only")
        self.env = checks.envelope(ref_q, body, s.dt, r)
        self.reference = {"cmd": ref_cmd, "sim": ref_sim, "q": ref_q, "env": self.env}
        self.log(f"[6 reference] {Path(r.file).name}: range of {len(ref_q)} recorded steps"
                 + (f"; its replay is at the torque limit for up to {self.env['sat'].max():.3f} s and reaches "
                    f"{self.env['speed'].max():.2f} rad/s" if body else ""))
        return self.env

    def reference_command(self) -> commands.Command | None:
        """The reference's targets replayed (spec reference.targets_key), as the run records it next to the commands."""
        r = self.spec.reference
        if r is None or not r.targets_key:
            return None
        spec = CommandSpec(name="reference", kind="replay", file=r.file, key=r.targets_key, time_key=r.time_key)
        return commands.build(spec, self.spec, self.model.names, self.frames)

    def check(self, o: Outcome) -> dict:
        """The checks on one outcome whose o.sim is set (o.cmd: the command as it ran)."""
        s = self.spec
        if o.planned is not None and len(o.cmd.t) != len(o.planned.t):  # held longer (settle): the precheck on what ran
            o.pre = precheck.precheck(o.cmd, self.model, self.act, s.gravity, s.checks, self.speed_limit, self.enc_offset)
        o.checks = checks.check(o.cmd, o.sim, self.model, self.act, s.checks, self.env, self.enc_offset,
                                self.speed_limit, s.gravity, getattr(self, "guard", None))
        o.checks["risks"] = checks.risks(o.cmd, o.sim, self.model, self.act, s.checks, o.checks["speed_limit"],
                                         self.enc_offset)
        return o.checks

    def readiness(self, o: Outcome) -> dict:
        c = o.checks
        return checks.readiness(o.error, o.sim, c["found"] if c else [], c["risks"]["items"] if c else [],
                                c["warnings"] if c else [], o.cmd.name.startswith("control_") or bool(o.cmd.expect))

    def overall(self) -> dict:
        """The commands meant for the robot (not the positive controls) together: the worst of them."""
        rs = [self.readiness(o) for o in self.outcomes]
        mine = [r for r in rs if not r["control"]] or rs
        order = {"no": 0, "care": 1, "yes": 2}
        worst = min((r["status"] for r in mine), key=order.get, default="no")
        return {"status": worst, "commands": len(mine), "controls": len(rs) - len(mine),
                "counts": {k: sum(r["status"] == k for r in mine) for k in order}}

    def log_check(self, o: Outcome, tag: str = "[6 simulate]", wall: float | None = None) -> None:
        v = o.checks["verdict"]
        res = (" PASS" if v["pass"] else f" FAIL (missed {', '.join(v['missed']) or '-'}"
               f"{'; found ' + ', '.join(v['extra']) if not v['expect'] and v['extra'] else ''})") if v else ""
        against = "the measured torque" if self.on == "hardware" else SIM_NAME[self.spec.simulator]
        self.log(f"{tag} {o.cmd.name}: {len(o.cmd.t)} steps" + (f" in {wall:.1f} s" if wall is not None else "")
                 + f"; found: {', '.join(o.checks['found']) or 'nothing'}{res}; Pinocchio vs {against} residual "
                 f"{np.nanmax(o.checks['cross']['rms']):.3f} N m rms")

    def failed(self) -> list[str]:
        return [o.cmd.name for o in self.outcomes
                if o.error or (o.checks and o.checks["verdict"] and not o.checks["verdict"]["pass"])]

    def log_verdicts(self) -> int:
        ov = self.overall()
        n = ov["counts"]
        self.log(f"for the robot: {n['yes']} ready, {n['care']} with care, {n['no']} not"
                 + (f" ({ov['controls']} positive controls apart)" if ov["controls"] else ""))
        for o in self.outcomes:
            r = self.readiness(o)
            if r["status"] != "yes" and not r["control"]:
                self.log(f"  {r['status'].upper():4s} {o.cmd.name}: " + "; ".join(r["reasons"][:4])
                         + (f"; {len(r['reasons']) - 4} more" if len(r["reasons"]) > 4 else ""))
        verdicts = [o.checks["verdict"] for o in self.outcomes if o.checks and o.checks["verdict"] is not None]
        failed = self.failed()
        if verdicts:
            self.log(f"expectations: {len(verdicts) - len(failed)}/{len(verdicts)} met"
                     + (f"; not met: {', '.join(failed)}" if failed else ""))
        return 1 if failed else 0

    # ---- a recorded run ----------------------------------------------------------------------------------------------
    @classmethod
    def from_folder(cls, folder: str | Path, spec: DryRunSpec | str | Path | None = None, log=print) -> "Analysis":
        """A run's folder (result.json, NAME.log.npz) analysed: the spec from result.json unless given."""
        from dryrun.spec import load

        folder = Path(folder).expanduser()
        res = json.loads((folder / "result.json").read_text())
        if spec is None:
            spec = DryRunSpec.model_validate(res["spec"])
        elif not isinstance(spec, DryRunSpec):
            spec = load(spec)
        if res.get("simulator"):
            spec.simulator = res["simulator"]
        a = cls(spec, log=log)
        a.on = res.get("on", "simulator")
        rows = res["commands"]
        names = [r["name"] for r in rows]
        a.prepare(spec.controls or any(n.startswith("control_") for n in names))
        built = {c.name: c for c in a.cmds}
        a.cmds = [built[n] for n in names if n in built]
        if a.on == "hardware":
            a.robot_frame()
        a.precheck()
        by = {o.cmd.name: o for o in a.outcomes}
        if a.on == "hardware":
            a.env = {}
        else:
            replay = None
            if (folder / "reference.log.npz").exists() and a.reference_command() is not None:
                rc = a.reference_command()
                d = dict(np.load(folder / "reference.log.npz"))
                ref_row = res.get("reference") or {}
                sim = {**d, **{k: ref_row.get(k) for k in ("contacts", "info", "blew_up") if k in ref_row}}
                replay = (_executed(rc, d), sim)
            a.set_reference(replay)
        from dryrun.session import command_hash

        for r in rows:
            o = by.get(r["name"])
            if o is None:
                log(f"[analyze] {r['name']}: not in the spec; left out")
                continue
            o.planned = o.cmd
            if r.get("hash") and r["hash"] != command_hash(o.cmd, spec):
                o.error = "the spec's command changed since this run (run it again)"
                log(f"[analyze] {r['name']}: {o.error}")
                continue
            f = folder / f"{r['name']}.log.npz"
            if r.get("error") or not f.exists():
                o.error = r.get("error") or f"no recording {f.name}"
                continue
            d = dict(np.load(f))
            o.cmd = _executed(o.cmd, d)
            extra = {k: r.get(k) for k in ("events", "trips", "abort", "completed", "timing", "contacts", "blew_up")}
            extra["info"] = r.get("info") or r.get("sim_info") or {}
            if a.on == "hardware":
                o.sim = {**checks.as_sim(d, a.act), **{k: v for k, v in extra.items() if k not in ("contacts", "info",
                                                                                                   "blew_up")}}
            else:
                o.sim = {**d, **extra, "contacts": extra["contacts"] or []}
            a.check(o)
            a.log_check(o, "[6 analyze]")
        a.run_result = res
        return a

    # ---- saving ----------------------------------------------------------------------------------------------------
    def rows(self) -> list[dict]:
        from dryrun.session import command_hash

        out = []
        for o in self.outcomes:
            c = o.checks
            out.append({"name": o.cmd.name, "hash": command_hash(o.planned or o.cmd, self.spec), "expect": o.cmd.expect,
                        "note": o.cmd.note, "error": o.error, "precheck": o.pre["findings"],
                        "found": c["found"] if c else None, "findings": c["findings"] if c else None,
                        "warnings": c["warnings"] if c else None, "verdict": c["verdict"] if c else None,
                        "contact_pairs": c.get("contact_pairs") if c else None,
                        "residual_rms": c["cross"]["rms"].tolist() if c else None,
                        "risks": c["risks"]["items"] if c else None,
                        "margins": {k: _finite(c["risks"][k]) for k in ("tracking_max", "tracking_rms", "drift",
                                                                       "final_error", "torque_frac", "speed_frac",
                                                                       "to_stop")} if c else None,
                        "readiness": self.readiness(o)})
        return out

    def save_analysis(self, out: str | Path) -> Path:
        """analysis.json: the model's summary and, per command, the findings and the verdict."""
        out = Path(out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        try:
            import pinocchio
            version = pinocchio.__version__
        except Exception:  # pragma: no cover
            version = None
        res = {"on": self.on, "simulator": self.spec.simulator, "name": self.spec.name, "pinocchio": version,
               "model": self.summary, "start_overlaps": self.start_overlaps,
               "reference": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.env.items()},
               "readiness": self.overall(), "commands": self.rows()}
        (out / "analysis.json").write_text(json.dumps(res, indent=1, default=_json))
        return out / "analysis.json"

    def save(self, out: str | Path) -> Path:
        """The run and its analysis at once (robot_studio's `studio dryrun`): NAME.npz, NAME.log.npz (with the joint
        torque and the cross-check's residual), the reference's replay, result.json (the findings in it too) and
        analysis.json."""
        out = Path(out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        ref = self.reference or {}
        if ref.get("sim") is not None:
            rc, rs = ref["cmd"], ref["sim"]
            np.savez_compressed(out / "reference.log.npz", **_arrays(rc, rs, self.model.names))
        rows = []
        for o, a in zip(self.outcomes, self.rows()):
            arrays = {"time": o.cmd.t, "target": o.cmd.targets, "freq": o.cmd.freq, "start": o.cmd.start,
                      "joints": np.array(self.model.names)}
            if o.sim:
                arrays = _arrays(o.cmd, o.sim, self.model.names)
                arrays["tau_joint"] = checks.joint_side(o.sim, self.act)
                arrays["residual"] = o.checks["cross"]["residual"]
            np.savez_compressed(out / f"{o.cmd.name}.log.npz", **arrays)
            np.savez_compressed(out / f"{o.cmd.name}.npz", **collection(arrays))
            sim = o.sim or {}
            rows.append({**a, "mode": o.cmd.mode, "contacts": sim.get("contacts") if o.sim else None,
                         **{k: sim.get(k) for k in ("events", "trips", "abort", "completed", "timing", "blew_up")},
                         "sim_info": sim.get("info")})
        res = {"on": self.on, "simulator": self.spec.simulator, "analysed": True, "spec": spec_dump(self.spec),
               "model": self.summary, "start_overlaps": self.start_overlaps,
               "actuator": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in self.act.items()},
               "commands": rows}
        if ref.get("sim") is not None:
            res["reference"] = {k: ref["sim"].get(k) for k in ("contacts", "info", "blew_up")}
        (out / "result.json").write_text(json.dumps(res, indent=1, default=_json))
        self.save_analysis(out)
        return out / "result.json"

    def report(self, folder: str | Path, cdn: bool = False) -> Path:
        from dryrun.analysis.report import write

        return write(self, Path(folder).expanduser() / "report.html", cdn=cdn)


def _finite(a) -> list:
    """An array for JSON: inf and NaN as null."""
    return [float(x) if np.isfinite(x) else None for x in np.asarray(a, float)]


def _executed(cmd: commands.Command, d: dict) -> commands.Command:
    """The command as the run recorded it (NAME.log.npz): its time, targets and gains."""
    return replace(cmd, t=d["time"], targets=d["target"], freq=d["freq"], dq_targets=d["dq_target"],
                   tau_ff=d["tau_ff"], kp=d["kp"], kd=d["kd"])


def _arrays(cmd: commands.Command, sim: dict, names: list[str]) -> dict:
    out = {"time": cmd.t, "target": cmd.targets, "freq": cmd.freq, "start": cmd.start, "joints": np.array(names)}
    out.update({k: v for k, v in sim.items() if isinstance(v, np.ndarray)})
    return out


def _json(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return str(x)


def main(folder: str, spec: str | None = None, report: bool = True, cdn: bool = False, media: bool = True,
         views=None, draw=None, log=print) -> int:
    """`dryrun analyze FOLDER`: 0 if every command ran and met its expectations, 1 otherwise. media: the report's
    pictures (render.media_folder: MuJoCo in this process, or draw); skipped when MuJoCo or Pillow is missing."""
    a = Analysis.from_folder(folder, spec, log=log)
    path = a.save_analysis(folder)
    log(f"[analyze] {path}")
    if report:
        if media:
            write_media(folder, spec, views, draw, log)
        log(f"[7 report] {a.report(folder, cdn=cdn)}")
    return a.log_verdicts()


def write_media(folder, spec=None, views=None, draw=None, log=print):
    """The report's pictures, or a line saying why not."""
    from dryrun.analysis import render

    try:
        return render.media_folder(folder, spec, views=views or render.REPORT_VIEWS, draw=draw, log=log)
    except ImportError as e:
        log(f"[media] no pictures in the report: {e.name} is not installed (pip install 'dryrun[mujoco]')")
    except Exception as e:  # the pictures are a help, not the analysis
        log(f"[media] no pictures in the report: {type(e).__name__}: {e}")
    return None
