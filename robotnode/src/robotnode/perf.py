"""A simulation loop's pace, measured: what the studio's simbar shows and `robotnode line --bench` prints.

Every step the loop says how long its work took (busy: the wall time computing, not the time it slept to keep pace)
and, where it measures them, the parts of it (physics, flow, publishing ...). Over a window of wall time (1 s):

  speed       the real-time scale asked for (runner.speed, line.speed): 1 real time, 0 as fast as it goes
  actual      the real-time scale it ran at: simulated seconds per wall second
  steps_s     steps a wall second
  step_ms     the wall time a step's work takes (its parts: parts_ms, each a step)
  budget      the share of the time a step may take that its work took: step_ms / (dt / speed) (as fast as it goes:
              against real time). Under 1 it keeps up; over 1 it falls behind (actual < speed)
  max_speed   the fastest it could run: dt / step_ms (the real-time scale with no sleeping)
"""

from __future__ import annotations

import time


class Perf:
    def __init__(self, dt: float, speed: float, window: float = 1.0):
        self.dt, self.speed, self.window = float(dt), float(speed), float(window)
        self.snapshot: dict | None = None  # the last window's numbers
        self._reset(None, None)

    def _reset(self, wall: float | None, sim: float | None) -> None:
        self.w0, self.s0 = wall, sim
        self.steps, self.busy = 0, 0.0
        self.parts: dict[str, float] = {}

    def add(self, sim_t: float, steps: int, busy: float, parts: dict | None = None, **extra) -> dict | None:
        """steps more done, busy s of wall time computing them; the simulation now at sim_t. The window's numbers
        when one ends (also in .snapshot), else None. extra: more to report (parcels ...)."""
        now = time.monotonic()
        if self.w0 is None:
            self._reset(now, sim_t)
            return None
        self.steps += steps
        self.busy += busy
        for k, v in (parts or {}).items():
            self.parts[k] = self.parts.get(k, 0.0) + v
        wall = now - self.w0
        if wall < self.window or self.steps == 0:
            return None
        step = self.busy / self.steps
        target = self.dt / self.speed if self.speed > 0 else self.dt
        self.snapshot = {
            "speed": self.speed, "actual": round((sim_t - self.s0) / wall, 3),
            "steps_s": round(self.steps / wall, 1), "step_ms": round(step * 1e3, 4), "dt_ms": round(self.dt * 1e3, 4),
            "budget": round(step / target, 3), "max_speed": round(self.dt / step, 2) if step > 0 else None,
            "parts_ms": {k: round(v / self.steps * 1e3, 4) for k, v in self.parts.items()}, "window_s": round(wall, 2),
            **extra}
        self._reset(now, sim_t)
        return self.snapshot


def line(p: dict) -> str:
    """One line of a snapshot (logs, --bench)."""
    parts = " ".join(f"{k} {v:.3f}" for k, v in p.get("parts_ms", {}).items())
    extra = "".join(f" {k} {p[k]}" for k in ("parcels", "contacts") if k in p)
    asked = "max" if not p["speed"] else f"x{p['speed']:g}"
    return (f"x{p['actual']:.2f} (asked {asked}), {p['steps_s']:.0f} steps/s, "
            f"{p['step_ms']:.3f} ms a step of {p['dt_ms']:g}, budget {100 * p['budget']:.0f}%, could run x{p['max_speed']}"
            + (f" [{parts}]" if parts else "") + extra)
