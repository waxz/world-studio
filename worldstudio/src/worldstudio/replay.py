"""The replay task's editor (the Tasks tab): a joint trajectory designed (an initial state and, per joint, a generator
or imported waypoints), checked, previewed; sent by tasks.py (robotnode: to the initial state, steady, replay, every
step recorded); a recording exported (export, for the Monitor tab).

A design (JSON, from the Replay tab):

    {"robot": name, "duration": s, "rate": Hz (the waypoints sent; the controller interpolates between them),
     "taper": s (each generator faded in and out: the motion starts and ends at rest),
     "initial": [rad per joint],
     "joints": {name: {"kind": "hold" | "sine" | "chirp" | "square" | "triangle" | "keyframes",
                       "amp": rad, "freq": Hz, "f0": Hz, "f1": Hz, "phase": rad, "offset": rad, "rise": s,
                       "keys": [[t, rad], ...]}},
     "imported": {"t": [...], "q": [[rad per joint], ...]} or null (a CSV's waypoints, used instead of the generators),
     "settle": {"tol_q", "tol_dq", "hold", "timeout"}, "feedforward": bool}

Each joint: initial + offset + the generator (times the taper); keyframes are absolute angles, joined by smooth steps
(at rest at each key) from the initial state.
"""

from __future__ import annotations

import io
import json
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


def generate(design: dict, joints: list[str], q_now=None):
    """(t, q (n, joints), initial) from a design: generators, or its imported waypoints."""
    n = len(joints)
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


def preview(t, q, limit: int = 600):
    """At most `limit` samples, for the plots."""
    k = max(1, int(np.ceil(len(t) / limit)))
    idx = np.r_[np.arange(0, len(t), k), len(t) - 1] if (len(t) - 1) % k else np.arange(0, len(t), k)
    return t[idx], q[idx]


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


def export(d: dict, fmt: str) -> tuple[bytes, str, str]:
    """(bytes, content type, file name) of a recording: csv, json or npz."""
    stem = f"{d['robot']}_{d.get('recording', d['task'])}"
    names = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")
    if fmt == "csv":
        head = ["x", "t", "tr", "phase"] + [f"{n}.{j}" for n in names for j in d["joints"]]
        buf = io.StringIO()
        buf.write(",".join(head) + "\n")
        for i in range(len(d["t"])):
            row = [f"{d['x'][i]:.6f}", f"{d['t'][i]:.6f}", f"{d['tr'][i]:.6f}", d["phase"][i]]
            row += [f"{x:.9g}" for n in names for x in d[n][i]]
            buf.write(",".join(row) + "\n")
        return buf.getvalue().encode(), "text/csv", stem + ".csv"
    if fmt == "json":
        doc = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in d.items()}
        doc["units"] = {"x": "s from the recording's start", "t": "s (the robot's)", "q": "rad (m)", "dq": "rad/s",
                        "tau": "N m (N); NaN: no torque sensor"}
        return json.dumps(doc, allow_nan=True).encode(), "application/json", stem + ".json"
    if fmt == "npz":
        buf = io.BytesIO()
        np.savez(buf, **{k: (np.asarray(v) if not isinstance(v, str) else np.array(v)) for k, v in d.items()})
        return buf.getvalue(), "application/octet-stream", stem + ".npz"
    raise ValueError("format: csv, json or npz")
