"""`studio dryrun SPEC`: the package's run and analysis at once, with the simulator in a studio worker.

    dr = DryRun(spec); dr.prepare(); dr.precheck(); dr.simulate(client); dr.save(folder); dr.report(folder)

The analysis (model, precheck, checks, report) is the package's (dryrun/analysis/); this adds the worker, the robot
run with the studio's config (the emulator in the MuJoCo venv) and the replay of a robot run in the simulator.
"""

from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from dryrun import commands, sequence
from dryrun.analysis import checks
from dryrun.analysis.analyze import SIM_NAME, Analysis, Outcome, describe_start  # noqa: F401
from dryrun.backends import Paced, make_driver
from dryrun.record import timing
from dryrun.session import SERIOUS, Operator, command_hash, term_as_interrupt  # noqa: F401
from dryrun import session as _session
from dryrun.spec import per_joint


@dataclass
class DryRun(Analysis):
    """The package's analysis (dryrun/analysis/analyze.py) with the simulation in a studio worker: the run and its
    analysis at once."""

    view: dict | None = None  # {"robot", "live"}: the run shown live on a studio robot (dryrun/view.py)

    def _view(self, plan: dict, hardware: bool = False) -> dict:
        if self.view:
            shift = np.zeros(len(self.model.names)) if hardware else np.asarray(self.frames.shift, float)
            plan["view"] = {**self.view, "shift": np.broadcast_to(shift, (len(self.model.names),)).tolist(),
                            "live": 0.0 if hardware else float(self.view.get("live") or 0.0),
                            "on": "hardware" if hardware else self.spec.simulator}
        return plan

    def _message(self, cmd: commands.Command, view: bool = True) -> dict:
        s, a = self.spec, self.act
        plan = commands.plan(cmd, s, self.model.names, self.frames, self.safety())
        return {"op": "dryrun",
                "model": {"urdf": str(self.model.urdf), "joints": self.model.names, "dt": s.dt, "gravity": s.gravity,
                          "base_height": s.robot.base_height, "ground": s.robot.ground,
                          "armature": a["armature"], "damping": a["damping"], "friction": a["friction"],
                          "integrator": s.physics.integrator, "physics": self._physics(),
                          "filter_pairs": self._filter_pairs()},
                "actuator": {k: a[k] for k in ("kind", "kp", "kd", "effort_limit", "saturation", "velocity_limit",
                                               "delay_steps", "encoder_bias", "bias_convention")},
                "plan": self._view(plan) if view else plan}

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
        replay = None
        ref_cmd = self.reference_command()
        if ref_cmd is not None:  # its commands replayed: the torque-limit time and peak speeds the real test had
            ref_sim = {k: v for k, v in client.request(self._message(ref_cmd, view=False), timeout=1800).items()
                       if k != "ok"}
            replay = (commands.executed(ref_cmd, ref_sim, s.dt), ref_sim)
        self.set_reference(replay)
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
            for e in o.sim.get("events", []):
                if e.get("text"):
                    self.log(f"[6 simulate] {o.cmd.name}: {e['text']}")
            o.sim["timing"] = timing(o.sim, s.dt)
            self.check(o)
            self.log_check(o, wall=time.perf_counter() - t0)
            trips = o.sim.get("trips") or []
            if trips:
                tr = trips[0]
                when = f"t = {tr['t']:.3f} s" if np.isfinite(tr["t"]) else f"{tr['step'] * s.dt:.3f} s into the run"
                self.log(f"[6 safety] {o.cmd.name}: on the robot the monitor would stop at {when} "
                         f"({tr['phase']}): {tr['text']}" + (f"; {len(trips) - 1} more" if len(trips) > 1 else ""))


def main_run(spec_path: str, out: str | None, cfg=None, with_controls: bool = False, only: list[str] | None = None,
             report: bool = True, log=print, cdn: bool = False, simulator: str | None = None, gif: bool = False,
             media: bool = True, view: dict | None = None) -> int:
    """view: {"robot", "live"}: each command shown live on that studio robot (control: external) as it runs."""
    from studio.config import load_config
    from dryrun.spec import load
    from studio.worker_client import WorkerClient

    spec = load(spec_path)
    if simulator:
        spec.simulator = simulator
    dr = DryRun(spec, log=log)
    dr.view = view
    dr.prepare(with_controls or spec.controls)
    if only:
        dr.cmds = [c for c in dr.cmds if c.name in only]
    dr.precheck()
    cfg = cfg or load_config(None)[0]
    with WorkerClient.from_config(cfg, spec.simulator) as client:
        dr.simulate(client)
    folder = Path(out or f"dryrun-{spec.name}-{spec.simulator}").expanduser()
    dr.save(folder)
    _report(dr, spec_path, folder, cfg, report, media, cdn, log)
    if gif:
        from studio.dryrun.render import render_folder

        render_folder(spec_path, folder, cfg, only, log=log)
    return dr.log_verdicts()


def _report(dr, spec_path, folder, cfg, report, media, cdn, log) -> None:
    if not report:
        return
    if media:
        from studio.dryrun.render import media_folder

        media_folder(spec_path, folder, cfg, log=log)
    log(f"[7 report] {dr.report(folder, cdn=cdn)}")


# ---- on the real robot ------------------------------------------------------------------------------------------
def gate(dr: DryRun, folder: Path) -> list[str]:
    """Why these commands may not go to the robot yet (dryrun/session.py: gate)."""
    return _session.gate([o.cmd for o in dr.outcomes], dr.spec, folder)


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
    """The emulator in the MuJoCo venv (dryrun/session.py: start_emulator, through studio/workers/robot_emulator.py,
    which puts the packages on that venv's path); (process, port) once it listens."""
    from studio.config import load_config

    cfg = cfg or load_config(None)[0]
    py = cfg.simulators["mujoco"].python_path()
    if py is None:
        raise RuntimeError("the emulator runs in the MuJoCo venv: set python under [simulators.mujoco]")
    script = Path(__file__).resolve().parents[1] / "workers" / "robot_emulator.py"  # the package on that venv's path
    return _session.start_emulator(conf, folder, port, log, python=str(py), script=["-I", str(script)])


def main_hardware(spec_path: str, out: str | None, cfg=None, only: list[str] | None = None, yes: bool = False,
                  force: bool = False, after: str | None = None, report: bool = True, log=print, cdn: bool = False,
                  gif: bool = False, media: bool = True, view: dict | None = None) -> int:
    """The spec's commands on the real robot (spec `hardware`), each as in the dry-run: approach, hold, settle, the
    operator's go, the command, the finish; the safety monitor stops the run (damping) at its first trip."""
    from dryrun.spec import load

    spec = load(spec_path)
    hw = spec.hardware
    if hw is None:
        log("the spec has no `hardware` section (driver, host/port or module/cls, joint_map): see docs/dryrun.md")
        return 2
    dr = DryRun(spec, log=log)
    dr.on = "hardware"
    dr.view = view
    dr.prepare(False)
    names = dr.model.names
    emu_conf = emulator_config(dr) if hw.driver == "emulator" else None  # the simulator's model, before the frames go
    dr.cmds = [c for c in dr.cmds if not only or c.name in only]
    fr = dr.robot_frame()  # the robot's own frame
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
    guard = getattr(dr, "guard", None)  # built in prepare (the start pose's pairs): every tick on the robot
    if guard is None and spec.safety.collision_margin is not None:
        log("[hardware] no collision guard: the model has no collision shapes")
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
    operator = Operator(log)
    backend = None
    term = term_as_interrupt()
    try:
        backend = Paced(make_driver(hw, Path(spec.folder)), names, spec.dt, hw.joint_map,
                                           hw.sign, hw.offset, hw.send_gains, hw.rate, log)
        log(f"[hardware] connected: {len(backend.robot_info.get('joints') or names)} joints"
            + (f" at {backend.robot_info['rate']:g} Hz" if backend.robot_info.get("rate") else ""))
        # the commands back to back: no pause between them (the robot's watchdog would damp it); the analysis after
        plans = []
        for o in dr.outcomes:
            p = commands.plan(o.cmd, spec, names, fr, safety, hardware=True)
            p["damping"] = per_joint(hw.damping, names)
            plans.append(dr._view(p, hardware=True))
        results, stopped = [], None
        for o, p in zip(dr.outcomes, plans):
            log(f"[hardware] {o.cmd.name}: {o.cmd.mode}, {o.cmd.t[-1] + spec.dt:.2f} s")
            res = sequence.run(backend, p, ready=operator, log=lambda m, n=o.cmd.name: log(f"[hardware] {n}: {m}"),
                               hardware=True, guard=guard)
            results.append(res)
            if res["abort"]:
                stopped = res["abort"]
                log(f"[hardware] {o.cmd.name}: STOPPED ({stopped}): the joints were damped; no further commands")
                break
        for o, res in zip(dr.outcomes, results):
            o.sim = checks.as_sim(res, dr.act)
            o.sim["timing"] = timing(res, spec.dt)
            o.planned = o.cmd
            o.cmd = commands.executed(o.cmd, res, spec.dt)
            dr.check(o)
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
    _report(dr, spec_path, folder, cfg, report, media, cdn, log)
    if gif:
        from studio.dryrun.render import render_folder

        render_folder(spec_path, folder, cfg, only, log=log)
    return 1 if any(o.error or (o.sim and o.sim.get("abort")) for o in dr.outcomes) else 0


def main_compare(spec_path: str, hw_folder: str, out: str | None, cfg=None, simulator: str | None = None,
                 log=print) -> int:
    """The robot's run replayed in the simulator: the commands the robot got (every tick, as recorded), from the angles
    it started at, at rest. Per joint, how far the simulated angle is from the measured one."""
    from studio.config import load_config
    from dryrun.spec import load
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
