"""What a run leaves: the whole run (NAME.log.npz), the command alone (NAME.npz), and the loop's timing.

NAME.log.npz has every tick from the start, `phase` an index into sequence.PHASES. NAME.npz has the ticks of the
record phase only: time from 0 at the first, sample k the state before command k (as PACE's data_collection.py).
"""

from __future__ import annotations

import numpy as np

from dryrun import sequence


def collection(arrays: dict) -> dict:
    """The command alone (NAME.npz): the ticks of the record phase, time from 0 at its first, sample k the state
    before command k. The way there and back (approach, hold, settle, stop, finish, release) stays in NAME.log.npz."""
    if "phase" not in arrays:
        return arrays
    rec = np.asarray(arrays["phase"]) == sequence.PHASES.index("record")
    n = len(rec)
    return {k: (v[rec] if k not in ("joints", "start") and isinstance(v, np.ndarray) and v.ndim and len(v) == n else v)
            for k, v in arrays.items()}


def timing(out: dict, dt: float) -> dict:
    """How well the loop kept its rate, and how far the joints were from their targets (record phase)."""
    wall = out.get("wall")
    res = {}
    if wall is not None and len(wall) > 1:
        d = np.diff(wall)
        res.update({"period_mean_ms": float(np.mean(d) * 1e3), "period_p99_ms": float(np.percentile(d, 99) * 1e3),
                    "period_max_ms": float(np.max(d) * 1e3), "late_ticks": int(np.sum(out.get("late", np.zeros(1)) > 0.2 * dt)),
                    "read_latency_p99_ms": float(np.percentile(out["read_latency"], 99) * 1e3) if "read_latency" in out else None,
                    "send_latency_p99_ms": float(np.percentile(out["send_latency"], 99) * 1e3) if "send_latency" in out else None})
    rec = out["phase"] == 4
    if rec.any():
        err = out["target"][rec] - out["q_enc"][rec]
        res["tracking_rms"] = np.sqrt(np.mean(err ** 2, 0)).tolist()
        res["tracking_max"] = np.max(np.abs(err), 0).tolist()
    return res


def spec_dump(spec) -> dict:
    """The spec as result.json keeps it: its folder absolute, so the analysis finds its files from anywhere."""
    from pathlib import Path

    d = spec.model_dump(by_alias=True)
    d["folder"] = str(Path(spec.folder).resolve())
    return d
