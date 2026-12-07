"""Normalized command shapes for the `wave` command: one curve w(t), mostly between -1 and 1, built from segments,
that every joint follows with its own centre, amplitude and sign (target = centre + sign * amplitude * w).

    shape:
      start: 0.0                                   # w at t = 0
      segments:
        - {ramp: 2.27, to: 1.0}                    # s; straight to `to` (ease: cosine for a smooth start and end)
        - {hold: 0.5}                              # s; still
        - {step: -1.0}                             # jump to the value, no time
        - {sine: 4.0, frequency: 2.0}              # s; a sine wave
        - {chirp: 10.0, f0: 0.1, f1: 2.0}          # s; frequency from f0 to f1 (law: linear or exponential)
        - {sweep: [[0, 0.5], [3.0, 1.0], [5.0, 2.0]]}   # (s from the segment's start, Hz): frequency piecewise
                                                   # linear between the points; it lasts until the last point

Oscillating segments (sine, chirp, sweep) take `amplitude` (1) and `centre` (0), in w's units, and `phase`: "auto"
(default) carries on from where the curve is: the phase of the oscillation before it, or else the phase whose sine is
the current value, in the direction the curve was moving. So a ramp to 1 followed by a sine starts the sine at its
crest, with no jump. A number sets the phase in radians.

numpy only; shared by the dry-run (studio/dryrun/commands.py) and `studio curve` (studio/dryrun/curve.py).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

OSC = ("sine", "chirp", "sweep")
KINDS = ("ramp", "hold", "step", *OSC)


@dataclass
class Shape:
    t: np.ndarray  # s, k * dt
    w: np.ndarray  # the curve
    freq: np.ndarray  # Hz where it oscillates, nan elsewhere
    bounds: list[tuple[str, float, float]]  # (kind, start s, end s) of every segment


def _kind(seg: dict) -> str:
    kinds = [k for k in KINDS if k in seg]
    if len(kinds) != 1:
        raise ValueError(f"shape segment {seg}: give exactly one of {', '.join(KINDS)}")
    return kinds[0]


def _profile_phase(times: np.ndarray, freqs: np.ndarray, tau: np.ndarray) -> np.ndarray:
    """2 pi * integral of a piecewise-linear frequency (times, freqs) from 0 to tau (tau within [0, times[-1]])."""
    dt = np.diff(times)
    cum = np.concatenate([[0.0], np.cumsum(dt * (freqs[:-1] + freqs[1:]) / 2)])
    i = np.clip(np.searchsorted(times, tau, side="right") - 1, 0, len(dt) - 1)
    s = tau - times[i]
    slope = (freqs[i + 1] - freqs[i]) / dt[i]
    return 2 * np.pi * (cum[i] + freqs[i] * s + 0.5 * slope * s ** 2)


def _oscillation(kind: str, seg: dict) -> tuple[float, callable, callable]:
    """(duration, phase(tau) from 0, frequency(tau))."""
    if kind == "sine":
        T, f = float(seg["sine"]), float(seg["frequency"])
        return T, lambda tau: 2 * np.pi * f * tau, lambda tau: np.full_like(tau, f)
    if kind == "chirp":
        T, f0, f1 = float(seg["chirp"]), float(seg["f0"]), float(seg["f1"])
        if seg.get("law", "linear") == "exponential":
            if f0 <= 0 or f1 <= 0:
                raise ValueError("an exponential chirp needs f0, f1 > 0")
            r = np.log(f1 / f0) / T
            if abs(r) < 1e-12:
                return T, lambda tau: 2 * np.pi * f0 * tau, lambda tau: np.full_like(tau, f0)
            return T, lambda tau: 2 * np.pi * f0 * np.expm1(r * tau) / r, lambda tau: f0 * np.exp(r * tau)
        k = (f1 - f0) / T
        return T, lambda tau: 2 * np.pi * (f0 * tau + 0.5 * k * tau ** 2), lambda tau: f0 + k * tau
    pts = np.asarray(seg["sweep"], float)
    if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2 or pts[0, 0] != 0 or np.any(np.diff(pts[:, 0]) <= 0):
        raise ValueError("sweep: [[0, f], [t1, f1], ...] with rising times from 0")
    times, freqs = pts[:, 0], pts[:, 1]
    return float(times[-1]), lambda tau: _profile_phase(times, freqs, tau), lambda tau: np.interp(tau, times, freqs)


def build(shape: dict, dt: float) -> Shape:
    """The curve on the grid t = k dt, k = 0 .. round(total / dt) - 1."""
    segs = shape.get("segments") or []
    if not segs:
        raise ValueError("shape: no segments")
    total = 0.0
    for seg in segs:
        k = _kind(seg)
        total += 0.0 if k == "step" else (_oscillation(k, seg)[0] if k in OSC else float(seg[k]))
    n = int(round(total / dt))
    t = np.arange(n) * dt
    w, freq = np.full(n, np.nan), np.full(n, np.nan)
    value, direction, phase = float(shape.get("start", 0.0)), 0.0, None  # the curve's state at the segment's start
    t0, bounds = 0.0, []
    for seg in segs:
        kind = _kind(seg)
        if kind == "step":
            direction = np.sign(float(seg["step"]) - value) or direction
            value, phase = float(seg["step"]), None
            bounds.append((kind, t0, t0))
            continue
        if kind in OSC:
            T, ph, fr = _oscillation(kind, seg)
        else:
            T = float(seg[kind])
        t1 = t0 + T
        idx = np.where((t >= t0 - 1e-9) & (t < t1 - 1e-9))[0]
        tau = t[idx] - t0
        if kind == "hold":
            w[idx] = value
            phase = None
        elif kind == "ramp":
            to = float(seg["to"])
            u = tau / T if T > 0 else np.ones_like(tau)
            if seg.get("ease", "linear") == "cosine":
                u = 0.5 - 0.5 * np.cos(np.pi * u)
            w[idx] = value + (to - value) * u
            direction = np.sign(to - value) or direction
            value, phase = to, None
        else:
            amp, centre = float(seg.get("amplitude", 1.0)), float(seg.get("centre", 0.0))
            p0 = seg.get("phase", "auto")
            if p0 == "auto":
                if phase is not None:
                    p0 = phase
                else:  # the phase whose sine is the current value, moving the way the curve moved
                    s = float(np.clip((value - centre) / amp, -1.0, 1.0)) if amp else 0.0
                    p0 = float(np.arcsin(s))
                    if direction < 0:
                        p0 = np.pi - p0
            p0 = float(p0)
            w[idx] = centre + amp * np.sin(p0 + ph(tau))
            freq[idx] = fr(tau)
            phase = p0 + float(ph(np.array([T]))[0])
            value = centre + amp * np.sin(phase)
            direction = np.sign(np.cos(phase)) * np.sign(amp)
        bounds.append((kind, t0, t1))
        t0 = t1
    return Shape(t, w, freq, bounds)
