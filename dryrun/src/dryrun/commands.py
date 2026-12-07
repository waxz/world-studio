"""Step 2 and step 5, the commands and the start: joint targets at every time step, and the way to the pose each
joint is held at before the command.

    fr = Frames(lower, upper, shift, enc_offset, kp, gravity, kd)   # what step 5 needs from the model and actuator
    cmd = build(spec.commands[0], spec, names, fr)              # Command: t, targets, dq_targets, tau_ff, kp, kd
    p = plan(cmd, spec, names, fr)                              # what the run loop (sequence.py) runs
    done = executed(cmd, result, dt)                            # the command as it ran (the loop's recording)
    controls(spec, model, centre)                               # commands that must trip one check each

A command's mode says what its values are: position targets (default; feedforward: their speed as dq* too), speeds
(velocity: dq*, and q* their integral from the pose) or torques (torque: tau_ff, kp = kd = 0 unless gains say
otherwise). Every command is a full low-level joint command per step: q*, dq*, tau_ff, kp, kd.

Targets are joint angles in the encoder's frame (what a controller sends), shape (steps, joints), one row per time
step dt. Time 0 is the start of the command; the way to the pose and the hold there have negative times, as PACE's
data_collection.py records from the first command step. The pose (InitialSpec) can differ from the command's first
target: the command then starts with a step. The planned way there (build) is what a simulator does without settle;
the run loop does it from the joints' measured angles and may hold longer (settle, the operator's go).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from dryrun import sequence, waves
from dryrun.spec import CommandSpec, DryRunSpec, InitialSpec, PoseFile, per_joint

# PACE's data_collection.py (ANYmal, 12 joints in PACE's order): (sin(phase) + bias) * direction * scale
PACE_SCRIPT = dict(f0=0.1, f1=10.0, duration=20.0, bias=[0.0, 0.4, 0.8] * 4, scale=[0.25, 0.5, -2.0] * 4,
                   directions=[1.0, 1.0, 1.0, -1.0, 1.0, 1.0, 1.0, -1.0, -1.0, -1.0, -1.0, -1.0])


@dataclass
class Command:
    name: str
    t: np.ndarray  # s, 0 at the start of the command
    targets: np.ndarray  # (steps, joints), encoder frame
    start: np.ndarray  # the joint angles the simulation starts from (recorded frame)
    freq: np.ndarray  # Hz, the command's frequency where it has one (nan elsewhere)
    expect: list[str] | None = None
    note: str = ""
    spec: dict = field(default_factory=dict)
    pose: np.ndarray | None = None  # the angles held before the command (recorded frame)
    initial: InitialSpec | None = None  # the start settings used (the spec's, with the command's own over them)
    dq_targets: np.ndarray | None = None  # (steps, joints) rad/s
    tau_ff: np.ndarray | None = None  # (steps, joints) N m
    kp: np.ndarray | None = None  # (steps, joints)
    kd: np.ndarray | None = None
    hold_target: np.ndarray | None = None  # the target the pose is held with (encoder frame)
    mode: str = "position"

    @property
    def n_pre(self) -> int:
        return int(np.sum(self.t < 0))


@dataclass
class Frames:
    """What step 5 needs: joint limits, the frames (recorded angle = q - shift, encoder angle = q + enc_offset, q the
    simulated angle), kp, and gravity(q): the torques that hold the simulated pose q (for hold_target: settle)."""
    lower: np.ndarray
    upper: np.ndarray
    shift: np.ndarray | float = 0.0
    enc_offset: np.ndarray | float = 0.0
    kp: np.ndarray | float = 1.0
    gravity: object = None
    kd: np.ndarray | float = 0.0

    def target(self, recorded: np.ndarray) -> np.ndarray:
        """The target that puts a joint at this recorded angle, without load."""
        return recorded + self.shift + self.enc_offset

    def recorded(self, target: np.ndarray) -> np.ndarray:
        return target - self.shift - self.enc_offset


def pose(p, spec: DryRunSpec, names: list[str], lower: np.ndarray, upper: np.ndarray, what: str = "pose") -> np.ndarray:
    """A pose (recorded frame): zero, the URDF's zero clipped into the limits, set per joint, or a row of a file."""
    if isinstance(p, str):
        if p == "zero":
            return np.zeros(len(names))
        if p == "urdf":
            return np.clip(np.zeros(len(names)), lower, upper)
        raise ValueError(f"initial.{what}: {p!r} is not a pose here")
    if isinstance(p, PoseFile):
        x = _load_targets(spec.path(p.file), p.key, None, names, p.joint_names)[1]
        if not -len(x) <= p.row < len(x):
            raise IndexError(f"initial.{what}: {p.file} has {len(x)} rows, not row {p.row}")
        return x[p.row].astype(float)
    unknown = [k for k in p if k != "*" and k not in names and not any(c in k for c in "*?[")]
    if unknown:
        raise KeyError(f"initial.{what}: no joint {', '.join(unknown)}")
    return per_joint(p, names)


def initial_pose(spec: DryRunSpec, names: list[str], lower: np.ndarray, upper: np.ndarray) -> np.ndarray:
    """Where the simulation starts by default (the spec's start settings, before any command's own): the pose if it is
    placed there and given, else `from`."""
    ini = spec.initial
    if ini.start == "placed" and ini.pose != "first_target":
        return pose(ini.pose, spec, names, lower, upper)
    return pose(ini.from_, spec, names, lower, upper, "from")


def _f(c: CommandSpec, key: str, default=None):
    v = getattr(c, key, None)
    if v is None:
        v = (c.model_extra or {}).get(key, default)
    if v is None:
        raise ValueError(f"command '{c.name}' ({c.kind}) needs '{key}'")
    return v


def _load_targets(path: Path, key: str, time_key: str | None, names: list[str], file_names_key: str | None):
    """Targets recorded in a file: .npz/.npy/.csv/.json, or .pt with torch. Returns (t or None, (steps, joints))."""
    suffix = path.suffix.lower()
    if suffix == ".pt":
        try:
            import torch
        except ImportError as e:
            raise RuntimeError(f"{path.name}: reading .pt needs torch; save it as .npz first, e.g. "
                               f"np.savez(out, **{{k: v.numpy() for k, v in torch.load(f).items()}})") from e
        d = {k: (v.numpy() if hasattr(v, "numpy") else v) for k, v in torch.load(path, weights_only=False).items()}
    elif suffix == ".npz":
        d = dict(np.load(path, allow_pickle=False))
    elif suffix == ".npy":
        d = {key: np.load(path, allow_pickle=False)}
    elif suffix == ".json":
        import json

        d = {k: np.asarray(v) for k, v in json.loads(path.read_text()).items()}
    elif suffix == ".csv":
        import csv

        with path.open() as f:
            rows = list(csv.reader(f))
        head, body = rows[0], np.array(rows[1:], float)
        d = {h: body[:, i] for i, h in enumerate(head)}
        if key not in d:  # one column per joint
            d[key] = np.stack([d[n] for n in names], axis=1)
    else:
        raise ValueError(f"{path.name}: replay reads .npz, .npy, .csv, .json or .pt")
    if key not in d:
        raise KeyError(f"{path.name} has no '{key}' (it has {', '.join(d)})")
    x = np.asarray(d[key], float)
    if file_names_key and file_names_key in d:  # reorder the file's joints into ours
        order = [str(n) for n in d[file_names_key]]
        missing = [n for n in names if n not in order]
        if missing:
            raise KeyError(f"{path.name} has no targets for {', '.join(missing)}")
        x = x[:, [order.index(n) for n in names]]
    elif x.shape[1] != len(names):
        raise ValueError(f"{path.name}: {x.shape[1]} columns for {len(names)} joints (give joint_names)")
    t = np.asarray(d[time_key], float) if time_key and time_key in d else None
    return t, x


def _body(c: CommandSpec, spec: DryRunSpec, names: list[str]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(t from 0, targets, frequency) of the command itself."""
    dt = spec.dt
    if c.kind == "replay":
        t, x = _load_targets(spec.path(_f(c, "file")), _f(c, "key", "des_dof_pos"),
                             (c.model_extra or {}).get("time_key", "time"),
                             names, (c.model_extra or {}).get("joint_names", "joints"))
        if t is not None:
            step = np.median(np.diff(t))
            if abs(step - dt) > 0.01 * dt:
                raise ValueError(f"command '{c.name}': the file's time step {step * 1e3:.3f} ms is not dt "
                                 f"{dt * 1e3:.3f} ms; resampling is not done")
        return np.arange(len(x)) * dt if t is None else t - t[0], x, np.full(len(x), np.nan)
    if c.kind == "wave":
        sh = waves.build(_f(c, "shape"), dt)
        centre = per_joint(_f(c, "centre", 0.0), names)
        amplitude = per_joint(_f(c, "amplitude", 1.0), names)
        sign = per_joint((c.model_extra or {}).get("sign", 1.0), names)
        return sh.t, centre + (sign * amplitude) * sh.w[:, None], sh.freq
    duration = float(_f(c, "duration"))
    if c.kind == "pace_chirp":
        p = {**PACE_SCRIPT, **{k: v for k, v in (c.model_extra or {}).items() if k in PACE_SCRIPT}}
        n = int(duration / dt)
        t = np.linspace(0.0, duration, n)  # torch.linspace in the script: these points
        k = (p["f1"] - p["f0"]) / (2 * duration)
        s = np.sin(2 * np.pi * (p["f0"] * t + k * t ** 2))
        x = (s[:, None] + per_joint(p["bias"], names)) * per_joint(p["directions"], names) * per_joint(p["scale"], names)
        return t, x, p["f0"] + 2 * k * t
    n = int(round(duration / dt))
    t = np.arange(n) * dt
    offset = per_joint(_f(c, "offset", 0.0), names)
    if c.kind == "hold":
        return t, np.repeat(offset[None], n, 0), np.full(n, np.nan)
    if c.kind == "step":
        to, at = per_joint(_f(c, "to"), names), float(_f(c, "at", 0.0))
        return t, np.where(t[:, None] < at, offset, to), np.full(n, np.nan)
    amplitude = per_joint(_f(c, "amplitude", 0.0), names)
    phase0 = per_joint((c.model_extra or {}).get("phase", 0.0), names)
    if c.kind == "sine":
        f = float(_f(c, "frequency"))
        return t, offset + amplitude * np.sin(2 * np.pi * f * t[:, None] + phase0), np.full(n, f)
    if c.kind == "chirp":
        f0, f1 = float(_f(c, "f0")), float(_f(c, "f1", _f(c, "f0")))
        k = (f1 - f0) / (2 * duration)
        s = np.sin(2 * np.pi * (f0 * t + k * t ** 2)[:, None] + phase0)
        return t, offset + amplitude * s, f0 + 2 * k * t
    raise ValueError(f"unknown command kind {c.kind!r}")


def _gains(c: CommandSpec, names: list[str], kp: np.ndarray, kd: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    g = c.gains or {}
    if c.mode == "torque" and not g:
        return np.zeros_like(kp), np.zeros_like(kd)
    return (per_joint(g["kp"], names) if "kp" in g else kp), (per_joint(g["kd"], names) if "kd" in g else kd)


def build(c: CommandSpec, spec: DryRunSpec, names: list[str], fr: Frames) -> Command:
    """The command with the way to the start pose and the hold there in front (negative times)."""
    t, x, freq = _body(c, spec, names)
    if x.shape[1] != len(names):
        raise ValueError(f"command '{c.name}': {x.shape[1]} joints, the spec has {len(names)}")
    dt = spec.dt
    nj = len(names)
    ini = spec.initial.merged(c.initial)
    if ini.pose == "first_target" and c.mode != "position":  # speeds or torques are no pose: `from` instead
        ini = ini.model_copy(update={"pose": ini.from_})
    if ini.pose == "first_target":
        held = fr.recorded(x[0])
        hold_target = x[0].copy()
    else:
        held = pose(ini.pose, spec, names, fr.lower, fr.upper)
        hold_target = fr.target(held)
    if ini.hold_target == "settle":  # the PD's offset that carries the pose's weight: still at the pose
        if fr.gravity is None:
            raise ValueError(f"command '{c.name}': hold_target settle needs the model's gravity")
        hold_target = hold_target + np.asarray(fr.gravity(held + fr.shift), float) / fr.kp
    n_hold = int(round(ini.hold / dt))
    if ini.start == "placed":  # the simulation starts at the pose, at rest
        start = held.copy()
        pre = np.repeat(hold_target[None], n_hold, 0)
    else:
        start = pose(ini.from_, spec, names, fr.lower, fr.upper, "from")
        way = sequence.move(fr.target(start), hold_target, dt, ini.ramp, ini.max_speed, ini.profile,
                            jump=ini.start == "jump")  # ramp: a move to the pose, then still; jump: a step
        pre = np.vstack([way, np.repeat(hold_target[None], n_hold, 0)])
    # the command's channels
    kp0 = np.broadcast_to(np.asarray(fr.kp, float), (nj,)).astype(float)
    kd0 = np.broadcast_to(np.asarray(fr.kd, float), (nj,)).astype(float)
    n = len(x)
    if c.mode == "velocity":  # q* the integral of the speeds from the pose held
        dq, tau = x, np.zeros_like(x)
        x = hold_target + np.vstack([np.zeros((1, nj)), np.cumsum(dq[:-1] * dt, 0)])
    elif c.mode == "torque":
        dq, tau = np.zeros_like(x), x
        x = np.repeat(hold_target[None], n, 0)
    else:
        dq = np.gradient(x, dt, axis=0) if c.feedforward and n > 1 else np.zeros_like(x)
        tau = np.zeros_like(x)
    kp, kd = _gains(c, names, kp0, kd0)
    m = len(pre)
    t = np.concatenate([(np.arange(m) - m) * dt, t])
    cat = lambda a, b: np.vstack([a, b]) if m else b  # noqa: E731
    return Command(c.name, t, cat(pre, x), start, np.concatenate([np.full(m, np.nan), freq]), c.expect, c.note,
                   c.model_dump(), held, ini, dq_targets=cat(np.zeros((m, nj)), dq), tau_ff=cat(np.zeros((m, nj)), tau),
                   kp=cat(np.repeat(kp0[None], m, 0), np.repeat(kp[None], n, 0)),
                   kd=cat(np.repeat(kd0[None], m, 0), np.repeat(kd[None], n, 0)), hold_target=hold_target, mode=c.mode)


def plan(cmd: Command, spec: DryRunSpec, names: list[str], fr: Frames, safety: dict | None = None,
         hardware: bool = False) -> dict:
    """What the run loop (sequence.py) runs for this command. On the robot the joints are where they are: the way to
    the pose is a move from there (placed and jump become one: initial.ramp, at least 2 s, and max_speed, 0.5 rad/s
    unless given)."""
    ini, n = cmd.initial, cmd.n_pre
    nj = len(names)
    if hardware:
        ap = {"ramp": max(ini.ramp, 2.0), "max_speed": ini.max_speed or 0.5, "profile": ini.profile, "jump": False}
    else:
        ap = {"ramp": ini.ramp, "max_speed": ini.max_speed, "profile": ini.profile, "jump": ini.start != "ramp"}
    fin = spec.finish
    to = None
    if fin.pose == "initial":
        to = cmd.hold_target
    elif fin.pose != "none":
        to = fr.target(pose(fin.pose, spec, names, fr.lower, fr.upper, "finish"))
    st = ini.settle
    return {"name": cmd.name, "dt": spec.dt, "joints": list(names), "start": cmd.start, "pose": fr.target(cmd.pose),
            "kp": np.broadcast_to(np.asarray(fr.kp, float), (nj,)), "kd": np.broadcast_to(np.asarray(fr.kd, float), (nj,)),
            "approach": {"to": cmd.hold_target, **ap}, "hold": ini.hold,
            "settle": st.model_dump() if st is not None else None, "confirm": ini.confirm and hardware,
            "record": {"q": cmd.targets[n:], "dq": cmd.dq_targets[n:], "tau": cmd.tau_ff[n:], "kp": cmd.kp[n:],
                       "kd": cmd.kd[n:]},
            "stop": spec.stop.model_dump(exclude={"enabled"}) if spec.stop.enabled else None,
            "finish": {"to": to, "time": fin.time, "max_speed": fin.max_speed, "profile": fin.profile, "hold": fin.hold},
            "safety": safety or {},
            "damping": per_joint(spec.hardware.damping, names) if spec.hardware else 0.0}


def executed(cmd: Command, out: dict, dt: float) -> Command:
    """The command as the loop ran it: its recorded targets and gains, time 0 at the first record step."""
    from dataclasses import replace

    n = len(out["target"])
    k0 = out.get("k0")
    k0 = n if k0 is None else int(k0)
    rec = np.where(out["phase"] == sequence.PHASES.index("record"))[0]
    freq = np.full(n, np.nan)
    body = cmd.freq[cmd.n_pre:]
    freq[rec] = body[:len(rec)]
    return replace(cmd, t=(np.arange(n) - k0) * dt, targets=out["target"], freq=freq, dq_targets=out["dq_target"],
                   tau_ff=out["tau_ff"], kp=out["kp"], kd=out["kd"])


# ---- positive controls -------------------------------------------------------------------------------------------
def controls(names: list[str], lower: np.ndarray, upper: np.ndarray, placeholder: np.ndarray, effort: np.ndarray,
             inertia: np.ndarray, damping: np.ndarray, centre: np.ndarray, kp, speed_limit: np.ndarray | None = None,
             duration: float = 4.0, collision: tuple | None = None) -> list[CommandSpec]:
    """Commands that break one check each, from the model's own numbers, around a centre pose that passes them all.
    Each says what the checks must find (`expect`); extra findings are allowed (a stalled joint at its stop also
    commands beyond the limit). inertia: the joint's own inertia + armature (kg m^2), damping: N m s/rad.
    collision: (pose, moved joint indices, body, body) where two of the robot's own bodies overlap
    (analysis/model.py RobotModel.collision_pose): a command held there must trip the collision guard."""
    out = []

    def cmd(name, kind, expect, note, **kw):
        out.append(CommandSpec(name=name, kind=kind, expect=expect, note=note, duration=duration, **kw))

    centre = np.asarray(centre, float)
    cmd("control_negative", "sine", [], "every joint +-0.1 rad at 1 Hz around the centre: nothing may be found",
        frequency=1.0, offset=centre.tolist(), amplitude=0.1)
    real = np.where(~placeholder & np.isfinite(upper))[0]
    if len(real):
        i = int(real[0])
        room = upper[i] - centre[i]
        off = centre.copy()
        off[i] = upper[i] + 0.15
        cmd(f"control_beyond_limit_{names[i]}", "hold", ["joint_limit", "command_limit"],
            f"{names[i]} held 0.15 rad beyond its upper limit {upper[i]:.3f} rad", offset=off.tolist())
        off = centre.copy()
        off[i] = upper[i] + max(1.2, 1.5 * effort[i] / 85.0)
        cmd(f"control_stall_{names[i]}", "hold", ["joint_limit", "command_limit", "torque"],
            f"{names[i]} held {off[i] - upper[i]:.2f} rad beyond its limit: the stop holds it, the PD torque "
            f"reaches the motor's limit", offset=off.tolist())
        del room
    # a swing the motor cannot follow. A PD controller asks kp |error|: it reaches the effort limit only when the
    # joint lags by effort/kp (ANYmal: 89/85 = 1 rad), so the swing is effort/kp each way (the lag reaches twice
    # that), on a joint with room for it around the centre, at the lowest frequency where following it would need
    # twice the effort (the lightest joint, usually a knee)
    A = effort / np.asarray(kp, float)
    room = (centre - A > lower + 0.05) & (centre + A < upper - 0.05)
    need = lambda f: A * np.hypot(inertia * (2 * np.pi * f) ** 2, damping * 2 * np.pi * f)  # noqa: E731
    freqs = np.arange(1.0, 20.01, 0.5)
    f_at = np.array([next((f for f in freqs if need(f)[i] > 2.0 * effort[i]), np.inf) if room[i] else np.inf
                     for i in range(len(names))])
    if np.isfinite(f_at).any():
        i = int(np.argmin(f_at))
        f = float(f_at[i])
        amp = np.zeros(len(names))
        amp[i] = A[i]
        cmd(f"control_torque_{names[i]}", "sine", ["torque"],
            f"{names[i]} +-{A[i]:.2f} rad at {f:g} Hz: about {need(f)[i]:.0f} N m needed, {effort[i]:.0f} N m available",
            frequency=f, offset=centre.tolist(), amplitude=amp.tolist())
        out.append(CommandSpec(name=f"control_torque_brief_{names[i]}", kind="sine", expect=["torque"],
                               note="the same for 0.25 s: a short burst at the torque limit", duration=0.25,
                               frequency=f, offset=centre.tolist(), amplitude=amp.tolist()))
    if collision is not None:
        pose, moved, a, b = collision
        cmd("control_collision", "hold", ["collision"],
            f"{', '.join(f'{names[i]} {pose[i]:+.2f}' for i in moved)} rad: {a} and {b} overlap; the collision guard "
            f"must stop it", offset=np.asarray(pose, float).tolist())
    if speed_limit is not None:  # faster than allowed, where the motor still can
        a = 0.3
        w = 1.25 * speed_limit / a
        torque = a * np.hypot(inertia * w ** 2, damping * w)
        ok = np.where(torque < 0.7 * effort)[0]
        if len(ok):
            i = int(ok[np.argmin(torque[ok] / effort[ok])])
            amp = np.zeros(len(names))
            amp[i] = a
            cmd(f"control_speed_{names[i]}", "sine", ["speed"],
                f"{names[i]} +-{a} rad at {w / 2 / np.pi:.2f} Hz: {a * w:.1f} rad/s commanded, "
                f"{speed_limit[i]:.1f} allowed", frequency=w / 2 / np.pi, offset=centre.tolist(), amplitude=amp.tolist())
    return out
