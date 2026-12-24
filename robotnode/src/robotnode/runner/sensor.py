"""What the controller reads from a simulated arm, as a real drive reports it (runner.sensor in the config).

A simulator hands the controller the exact joint angles of this very step; a real one reads them through an encoder of a few thousand
counts a turn, with noise on the line, and over a bus that takes a millisecond or two (CAN, EtherCAT, a USB bridge). Each is a reason a
controller that is perfect in the simulator is not on the bench:

  delay          s: the reading the controller gets is this old (the bus' round trip, the drive's own filter); 0: none
  noise          rad: the angle's noise, a normal spread of this standard deviation, fresh each reading
  noise_dq       rad/s: the speed's (a speed from differences of a coarse encoder is noisy: a drive filters it)
  noise_tau      N m: the measured torque's (the current sensing's)
  encoder_bits   the encoder's counts a turn, 2^bits: the angle read is rounded to 2 pi / 2^bits (after the noise); 0: exact
  seed           the noise's seed: the same config, the same noise (a test is reproducible)

The physics is untouched: only what is published to the controller changes (the tasks, the collision guard and the recordings see the
true state). A hardware runner reads the real drives and takes none of it.
"""
from __future__ import annotations

from collections import deque

import numpy as np

KEYS = ("delay", "noise", "noise_dq", "noise_tau", "encoder_bits", "seed")


def parse(d, where: str = "runner.sensor") -> dict:
    """runner.sensor checked: {} (none) or the KEYS, each a number >= 0 (encoder_bits an integer, 0 or 4..32; delay at most 0.5 s)."""
    if not d:
        return {}
    if not isinstance(d, dict):
        raise ValueError(f"{where}: a mapping of {', '.join(KEYS)}")
    bad = [k for k in d if k not in KEYS]
    if bad:
        raise ValueError(f"{where}: unknown {', '.join(bad)} (known: {', '.join(KEYS)})")
    out = {}
    for k, v in d.items():
        try:
            x = float(v)
        except (TypeError, ValueError):
            raise ValueError(f"{where}.{k}: a number") from None
        if not np.isfinite(x) or x < 0:
            raise ValueError(f"{where}.{k}: a number, 0 or more")
        out[k] = x
    if "delay" in out and out["delay"] > 0.5:
        raise ValueError(f"{where}.delay: at most 0.5 s")
    if "encoder_bits" in out:
        b = out["encoder_bits"]
        if b != int(b) or (b and not 4 <= b <= 32):
            raise ValueError(f"{where}.encoder_bits: 0 (exact) or a whole number 4 to 32")
        out["encoder_bits"] = int(b)
    if "seed" in out:
        out["seed"] = int(out["seed"])
    return out


def describe(s: dict) -> str:
    """The sensor model in words ("" when there is none)."""
    parts = []
    if s.get("delay"):
        parts.append(f"{s['delay'] * 1e3:g} ms late")
    if s.get("noise"):
        parts.append(f"angle noise {s['noise']:g} rad")
    if s.get("noise_dq"):
        parts.append(f"speed noise {s['noise_dq']:g} rad/s")
    if s.get("noise_tau"):
        parts.append(f"torque noise {s['noise_tau']:g} N m")
    if s.get("encoder_bits"):
        parts.append(f"{s['encoder_bits']}-bit encoders")
    return ", ".join(parts)


class SensorModel:
    """push(t, q, dq, tau) every physics step; read(t): the reading the controller gets now: the state at t - delay (interpolated between
    the steps on either side, so a delay shorter than a step counts too), with the noise and the encoder's rounding (the first reading
    until one is that old)."""

    def __init__(self, spec: dict):
        self.spec = dict(spec)
        self.delay = float(spec.get("delay", 0.0))
        self.noise = float(spec.get("noise", 0.0))
        self.noise_dq = float(spec.get("noise_dq", 0.0))
        self.noise_tau = float(spec.get("noise_tau", 0.0))
        bits = int(spec.get("encoder_bits", 0))
        self.step = 2 * np.pi / 2 ** bits if bits else 0.0
        self.rng = np.random.default_rng(int(spec.get("seed", 0)))
        self.buf: deque = deque()

    @property
    def active(self) -> bool:
        return bool(self.delay or self.noise or self.noise_dq or self.noise_tau or self.step)

    def reset(self) -> None:
        """The joints were put somewhere else: the old readings go (no reading from before the jump)."""
        self.buf.clear()

    def push(self, t, q, dq, tau) -> None:
        self.buf.append((float(t), np.array(q, float), np.array(dq, float), np.array(tau, float)))
        # keep the newest reading at or before t - delay and everything after it
        while len(self.buf) > 1 and self.buf[1][0] <= t - self.delay + 1e-12:
            self.buf.popleft()

    def _at(self, when):
        """The state at time `when`: between the two readings around it, in proportion (the first reading before any)."""
        a = self.buf[0]
        if len(self.buf) == 1 or when <= a[0]:
            return a[1:]
        b = self.buf[1]
        w = min(max((when - a[0]) / (b[0] - a[0]), 0.0), 1.0) if b[0] > a[0] else 1.0
        return tuple(x + w * (y - x) for x, y in zip(a[1:], b[1:]))

    def read(self, t, q, dq, tau):
        """(t, q, dq, tau) as published: the time is now (the controller does not know how old the reading is)."""
        if not self.buf:
            self.push(t, q, dq, tau)
        q, dq, tau = (np.array(x, float) for x in self._at(t - self.delay))
        if self.noise:
            q += self.rng.normal(0.0, self.noise, q.shape)
        if self.noise_dq:
            dq += self.rng.normal(0.0, self.noise_dq, dq.shape)
        if self.noise_tau:
            tau += self.rng.normal(0.0, self.noise_tau, tau.shape)
        if self.step:
            q = np.round(q / self.step) * self.step
        return t, q, dq, tau
