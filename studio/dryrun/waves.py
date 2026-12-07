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
        - {triangle: 4.0, frequency: 1.0}          # s; a triangle wave (constant speed up and down)
        - {square: 4.0, frequency: 0.5, duty: 0.5, rise: 0.05}   # s; between +-1, each edge a ramp of `rise` s
        - {prbs: 5.0, bit: 0.1, seed: 1, rise: 0.02}   # s; a random +-1 every `bit` s (system identification)
        - {move: 1.5, to: -0.5, profile: minjerk}  # s; point to point: minjerk, trapezoid (accel: the fraction
                                                   # of the time spent speeding up, 0.25), cosine or linear

Oscillating segments (sine, chirp, sweep) take `amplitude` (1) and `centre` (0), in w's units, and `phase`: "auto"
(default) carries on from where the curve is: the phase of the oscillation before it, or else the phase whose sine is
the current value, in the direction the curve was moving. So a ramp to 1 followed by a sine starts the sine at its
crest, with no jump. A number sets the phase in radians.

numpy only; shared by the dry-run (studio/dryrun/commands.py) and `studio curve` (studio/dryrun/curve.py).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

OSC = ("sine", "chirp", "sweep", "triangle")
EDGES = ("square", "prbs")  # between -1 and 1 with ramps of `rise` s
KINDS = ("ramp", "hold", "step", "move", *OSC, *EDGES)


def _tri(theta):
    """A triangle wave with the sine's phase: +1 at pi/2, -1 at 3 pi/2, straight between."""
    return 2 / np.pi * np.arcsin(np.sin(theta))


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


def profile(u: np.ndarray, kind: str = "linear", accel: float = 0.25) -> np.ndarray:
    """0 -> 1 as u goes 0 -> 1: linear, cosine, minjerk (10u^3 - 15u^4 + 6u^5: zero speed and acceleration at both
    ends), trapezoid (constant acceleration for `accel` of the time, cruise, constant deceleration)."""
    u = np.clip(u, 0.0, 1.0)
    if kind == "linear":
        return u
    if kind == "cosine":
        return 0.5 - 0.5 * np.cos(np.pi * u)
    if kind == "minjerk":
        return u ** 3 * (10 - 15 * u + 6 * u ** 2)
    if kind == "trapezoid":
        a = float(np.clip(accel, 1e-6, 0.5))
        v = 1.0 / (1.0 - a)  # cruise speed so that the area is 1
        return np.where(u < a, 0.5 * v / a * u ** 2,
                        np.where(u <= 1 - a, 0.5 * v * a + v * (u - a), 1.0 - 0.5 * v / a * (1 - u) ** 2))
    raise ValueError(f"unknown profile {kind!r} (linear, cosine, minjerk, trapezoid)")


def _slew(x: np.ndarray, start: float, rate: float, dt: float) -> np.ndarray:
    """x with its change per step limited to rate * dt, from `start` (rate inf: x itself)."""
    if not np.isfinite(rate):
        return x
    out, v, d = np.empty_like(x), start, rate * dt
    for i, xi in enumerate(x):
        v += np.clip(xi - v, -d, d)
        out[i] = v
    return out


def _oscillation(kind: str, seg: dict) -> tuple[float, callable, callable]:
    """(duration, phase(tau) from 0, frequency(tau))."""
    if kind in ("sine", "triangle"):
        T, f = float(seg[kind]), float(seg["frequency"])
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
        elif kind in ("ramp", "move"):
            to = float(seg["to"])
            u = tau / T if T > 0 else np.ones_like(tau)
            how = seg.get("ease", "linear") if kind == "ramp" else seg.get("profile", "minjerk")
            w[idx] = value + (to - value) * profile(u, how, float(seg.get("accel", 0.25)))
            direction = np.sign(to - value) or direction
            value, phase = to, None
        elif kind in EDGES:
            amp, centre = float(seg.get("amplitude", 1.0)), float(seg.get("centre", 0.0))
            if kind == "square":
                f, duty = float(seg["frequency"]), float(seg.get("duty", 0.5))
                cyc = (tau * f + float(seg.get("phase", 0.0))) % 1.0
                raw = np.where(cyc < duty, 1.0, -1.0)
                freq[idx] = f
            else:
                bit = float(seg.get("bit", 0.1))
                rng = np.random.default_rng(int(seg.get("seed", 0)))
                bits = rng.choice([-1.0, 1.0], size=int(np.ceil(T / bit)) + 1)
                raw = bits[np.minimum((tau / bit).astype(int), len(bits) - 1)]
            rise = float(seg.get("rise", 0.0))
            rate = 2.0 / rise if rise > 0 else np.inf  # a full swing (-1 to 1) in `rise` s
            y = _slew(raw, (value - centre) / amp if amp else 0.0, rate, dt)
            w[idx] = centre + amp * y
            value = float(w[idx[-1]]) if len(idx) else value
            direction, phase = (np.sign(w[idx[-1]] - w[idx[-2]]) if len(idx) > 1 else direction), None
        else:
            amp, centre = float(seg.get("amplitude", 1.0)), float(seg.get("centre", 0.0))
            wave = _tri if kind == "triangle" else np.sin
            p0 = seg.get("phase", "auto")
            if p0 == "auto":
                if phase is not None:
                    p0 = phase
                else:  # the phase whose wave value is the current value, moving the way the curve moved
                    s = float(np.clip((value - centre) / amp, -1.0, 1.0)) if amp else 0.0
                    p0 = float(s * np.pi / 2 if kind == "triangle" else np.arcsin(s))
                    if direction < 0:
                        p0 = np.pi - p0
            p0 = float(p0)
            w[idx] = centre + amp * wave(p0 + ph(tau))
            freq[idx] = fr(tau)
            phase = p0 + float(ph(np.array([T]))[0])
            value = centre + amp * float(wave(np.array([phase]))[0])
            direction = np.sign(np.cos(phase)) * np.sign(amp)
        bounds.append((kind, t0, t1))
        t0 = t1
    return Shape(t, w, freq, bounds)
