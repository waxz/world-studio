"""Replay designs: a joint trajectory described by a few numbers (an initial state and, per joint, a generator or
keyframes; or a CSV's waypoints), so it can be kept in a config (`replays:`) and run again the same way
(`python -m robotnode task CONFIG --replay NAME`, worldstudio's Replay editor).

A design (rad, s):

    {"duration": s, "rate": Hz (the waypoints sent; the controller interpolates between them),
     "taper": s (each generator faded in and out: the motion starts and ends at rest),
     "initial": [rad per joint] (none: where the robot is),
     "joints": {name: {"kind": "hold" | "sine" | "chirp" | "square" | "triangle" | "keyframes",
                       "amp": rad, "freq": Hz, "f0": Hz, "f1": Hz, "phase": rad, "offset": rad, "rise": s,
                       "keys": [[t, rad], ...]}},
     "csv": file (relative to the config; a header t, then the joints' names) and "degrees": bool, or
     "imported": {"t": [...], "q": [[rad per joint], ...]}: waypoints used instead of the generators,
     "settle": {"tol_q", "tol_dq", "hold", "timeout"}, "feedforward": bool}

Each joint: initial + offset + the generator (times the taper); keyframes are absolute angles, joined by smooth steps
(at rest at each key) from the initial state.
"""

from __future__ import annotations

import io
from pathlib import Path

import numpy as np

KINDS = ("hold", "sine", "chirp", "square", "triangle", "keyframes")
MAX_WAYPOINTS = 200_000


def _smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (10 - 15 * x + 6 * x * x)  # quintic: zero speed and acceleration at both ends


def _taper(t, T, taper):
    if taper <= 0:
        return np.ones_like(t)
    return _smoothstep(t / taper) * _smoothstep((T - t) / taper)


def joint_signal(g: dict, t: np.ndarray, T: float, q0: float) -> np.ndarray:
    """One joint's angle over t from its generator g, starting from q0."""
    kind = g.get("kind", "hold")
    if kind not in KINDS:
        raise ValueError(f"generator {kind}: {', '.join(KINDS)}")
    amp, off, ph = float(g.get("amp", 0.0)), float(g.get("offset", 0.0)), float(g.get("phase", 0.0))
    if kind == "hold":
        return np.full_like(t, q0 + off)
    if kind == "keyframes":
        keys = sorted((float(a), float(b)) for a, b in (g.get("keys") or []))
        if not keys or keys[0][0] > 0:
            keys = [(0.0, q0)] + keys
        out = np.full_like(t, keys[-1][1])
        for (ta, va), (tb, vb) in zip(keys[:-1], keys[1:]):
            m = (t >= ta) & (t <= tb)
            out[m] = va + (vb - va) * _smoothstep((t[m] - ta) / max(tb - ta, 1e-9))
        out[t < keys[0][0]] = keys[0][1]
        return out
    if kind == "sine":
        s = np.sin(2 * np.pi * float(g.get("freq", 0.5)) * t + ph)
    elif kind == "chirp":  # the frequency from f0 to f1, linearly over the duration
        f0, f1 = float(g.get("f0", 0.1)), float(g.get("f1", 2.0))
        s = np.sin(2 * np.pi * (f0 * t + (f1 - f0) * t * t / (2 * max(T, 1e-9))) + ph)
    elif kind == "square":  # smoothed edges: `rise` s each
        f, rise = float(g.get("freq", 0.25)), max(float(g.get("rise", 0.2)), 1e-3)
        period = 1.0 / max(f, 1e-6)
        x = np.mod(t + ph / (2 * np.pi) * period, period)
        half = period / 2
        up = _smoothstep(x / rise) - _smoothstep((x - half) / rise)
        s = 2 * up - 1
    else:  # triangle
        f = float(g.get("freq", 0.25))
        s = 2 / np.pi * np.arcsin(np.sin(2 * np.pi * f * t + ph))
    return q0 + off + amp * s  # (faded in and out by generate)


def generate(design: dict, joints: list[str], q_now=None, base: Path | None = None):
    """(t, q (n, joints), initial) from a design: generators, or its waypoints (imported, or a CSV file relative to
    base)."""
    n = len(joints)
    if design.get("csv") and not design.get("imported"):
        f = Path(design["csv"]).expanduser()
        f = f if f.is_absolute() or base is None else base / f
        design = {**design, "imported": parse_csv(f.read_text(), joints, bool(design.get("degrees", False)))}
    initial = np.asarray(design.get("initial") if design.get("initial") is not None
                         else (q_now if q_now is not None else np.zeros(n)), float)
    if initial.shape != (n,):
        raise ValueError(f"initial: {n} angles")
    imp = design.get("imported")
    if imp:
        t = np.asarray(imp["t"], float)
        q = np.asarray(imp["q"], float)
        if q.shape != (len(t), n) or len(t) < 2:
            raise ValueError(f"imported: {len(t)} times and {q.shape} angles; {n} joints")
        if np.any(np.diff(t) <= 0):
            raise ValueError("imported: the times must increase")
        return t - t[0], q, initial
    T = float(design.get("duration", 5.0))
    rate = float(design.get("rate", 100.0))
    if not (0 < T <= 3600 and 1 <= rate <= 1000):
        raise ValueError("duration: 0 to 3600 s; rate: 1 to 1000 Hz")
    if T * rate > MAX_WAYPOINTS:
        raise ValueError(f"{T * rate:.0f} waypoints: at most {MAX_WAYPOINTS} (a lower rate: the controller "
                         "interpolates)")
    t = np.linspace(0.0, T, int(round(T * rate)) + 1)
    taper = float(design.get("taper", 0.5))
    gens = design.get("joints") or {}
    q = np.empty((len(t), n))
    for k, name in enumerate(joints):
        g = dict(gens.get(name) or {"kind": "hold"})
        s = joint_signal(g, t, T, initial[k])
        if g.get("kind", "hold") not in ("hold", "keyframes") and taper > 0:  # the motion part faded in and out
            base = initial[k] + float(g.get("offset", 0.0))
            s = base + (s - base) * _taper(t, T, taper)
        q[:, k] = s
    return t, q, initial


def check(t, q, initial, limits: dict, joints: list[str]) -> list[dict]:
    """What would go wrong: outside a joint's range, over its speed or acceleration limit, a jump from the initial
    state. [{"level": "error" | "warn", "joint", "message"}]."""
    out = []
    dq = np.gradient(q, t, axis=0)
    ddq = np.gradient(dq, t, axis=0)
    lo, hi = np.asarray(limits["lower"], float), np.asarray(limits["upper"], float)
    for k, name in enumerate(joints):
        if q[:, k].min() < lo[k] - 1e-9 or q[:, k].max() > hi[k] + 1e-9:
            out.append({"level": "error", "joint": name, "message": f"outside its range: {np.degrees(q[:, k].min()):.1f}"
                        f" … {np.degrees(q[:, k].max()):.1f}° (range {np.degrees(lo[k]):.1f} … {np.degrees(hi[k]):.1f}°)"})
        v = float(np.max(np.abs(dq[:, k])))
        if v > limits["max_speed"] * 1.0001:
            out.append({"level": "warn", "joint": name, "message": f"speed up to {v:.2f} rad/s: over max_speed "
                        f"{limits['max_speed']:g} (the robot is commanded so: the drives may not follow)"})
        acc = float(np.max(np.abs(ddq[:, k])))
        if acc > limits["max_acc"] * 1.0001:
            out.append({"level": "warn", "joint": name, "message": f"acceleration up to {acc:.1f} rad/s²: over max_acc "
                        f"{limits['max_acc']:g}"})
    jump = np.abs(q[0] - initial)
    for k in np.where(jump > 1e-6)[0]:
        out.append({"level": "warn", "joint": joints[k], "message": f"starts {np.degrees(jump[k]):.2f}° away from the "
                    "initial state: a jump when the replay begins"})
    return out


def parse_csv(text: str, joints: list[str], degrees: bool) -> dict:
    """A CSV's waypoints: a header t, then the joints' names (the robot's order taken from the names)."""
    import csv

    rows = [r for r in csv.reader(io.StringIO(text)) if r and any(x.strip() for x in r)]
    if len(rows) < 3:
        raise ValueError("a header and at least two rows")
    head = [h.strip() for h in rows[0]]
    missing = [n for n in ["t", *joints] if n not in head]
    if missing:
        raise ValueError(f"no column {', '.join(missing)} (header: t, then {', '.join(joints)})")
    cols = [head.index(c) for c in ["t", *joints]]
    data = np.array([[float(r[c]) for c in cols] for r in rows[1:]], float)
    q = data[:, 1:] * (np.pi / 180 if degrees else 1.0)
    return {"t": data[:, 0].tolist(), "q": q.tolist()}


def design_from(cfg, name: str) -> dict:
    """The config's replay design of that name."""
    if name not in cfg.replays:
        raise KeyError(f"no replay {name} in the config (replays: {', '.join(cfg.replays) or 'none'})")
    return dict(cfg.replays[name])


DESIGN_KEYS = ("duration", "rate", "taper", "initial", "joints", "csv", "degrees", "imported", "settle", "feedforward", "gains")


def clean(design: dict) -> dict:
    """A design as a config keeps it: its own keys only, numbers as plain floats."""
    def plain(x):
        if isinstance(x, dict):
            return {str(k): plain(v) for k, v in x.items()}
        if isinstance(x, (list, tuple, np.ndarray)):
            return [plain(v) for v in x]
        if isinstance(x, (bool, str)) or x is None:
            return x
        return round(float(x), 9)

    return {k: plain(design[k]) for k in DESIGN_KEYS if design.get(k) is not None}


def save_design(path: Path, name: str, design: dict | None) -> dict:
    """The config's replays: block with this design (None: removed), the rest of the file as it is. The replays."""
    import yaml

    from robotnode.config import from_dict
    from robotnode.project import replace_block

    path = Path(path)
    name = str(name).strip()
    if not name or not name.replace("_", "").replace("-", "").isalnum():
        raise ValueError("a design's name: letters, digits, - and _")
    d = yaml.safe_load(path.read_text()) or {}
    replays = dict(d.get("replays") or {})
    if design is None:
        replays.pop(name, None)
    else:
        replays[name] = clean(design)
        if len(replays[name].get("imported", {}).get("t", [])) > 5000:
            raise ValueError("over 5000 imported waypoints: keep the CSV beside the config and name it (csv: file)")
    body = yaml.safe_dump(replays, default_flow_style=None, sort_keys=False, width=110) if replays else "{}\n"
    block = "replays:                    # replay designs by name (robotnode/replay.py; written by worldstudio)\n" + \
        "".join("  " + ln + "\n" for ln in body.splitlines()) if replays else "replays: {}\n"
    out = replace_block(path.read_text(), "replays", block)
    from_dict(yaml.safe_load(out) or {}, path.parent, path)  # it still reads
    path.write_text(out)
    return replays
