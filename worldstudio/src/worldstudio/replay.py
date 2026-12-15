"""The replay task's editor (the Tasks tab): a joint trajectory designed (robotnode/replay.py: an initial state and,
per joint, a generator or imported waypoints), checked, previewed, kept in the robot's config (replays:); sent by
tasks.py (robotnode: to the initial state, steady, replay, every step recorded); a recording exported (export, for the
Monitor tab).

A design: robotnode/replay.py ("robot" too, from the page).
"""

from __future__ import annotations

import io
import json

import numpy as np

from robotnode.replay import KINDS, MAX_WAYPOINTS, check, generate, joint_signal, parse_csv  # noqa: F401


def preview(t, q, limit: int = 600):
    """At most `limit` samples, for the plots."""
    k = max(1, int(np.ceil(len(t) / limit)))
    idx = np.r_[np.arange(0, len(t), k), len(t) - 1] if (len(t) - 1) % k else np.arange(0, len(t), k)
    return t[idx], q[idx]


def export(d: dict, fmt: str, names: tuple = ("q", "dq", "tau", "q_cmd", "dq_cmd", "tau_ff")) -> tuple[bytes, str, str]:
    """(bytes, content type, file name) of a recording: csv, json or npz; csv with the columns `names` (per joint)."""
    stem = f"{d['robot']}_{d.get('recording', d['task'])}"
    if fmt == "csv":
        sn = d.get("signal_names") or []
        head = ["x", "t", "tr", "phase"] + [f"{n}.{j}" for n in names for j in d["joints"]] + list(sn)
        buf = io.StringIO()
        buf.write(",".join(head) + "\n")
        for i in range(len(d["t"])):
            row = [f"{d['x'][i]:.6f}", f"{d['t'][i]:.6f}", f"{d['tr'][i]:.6f}", d["phase"][i]]
            row += [f"{x:.9g}" for n in names for x in d[n][i]]
            if sn:
                row += [f"{x:.9g}" for x in d["signals"][i]]
            buf.write(",".join(row) + "\n")
        return buf.getvalue().encode(), "text/csv", stem + ".csv"
    if fmt == "json":
        doc = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in d.items()}
        doc["units"] = {"x": "s from the recording's start", "t": "s (the robot's)", "q": "rad (m)", "dq": "rad/s",
                        "tau": "N m (N); NaN: no torque sensor, or not recorded",
                        "signals": "target.*: m and a quaternion (the base frame); goal.*: rad; sensors: N, N m, m/s^2, "
                                   "rad/s"}
        return json.dumps(doc, allow_nan=True).encode(), "application/json", stem + ".json"
    if fmt == "npz":
        buf = io.BytesIO()
        np.savez(buf, **{k: (np.asarray(v) if not isinstance(v, str) else np.array(v)) for k, v in d.items()})
        return buf.getvalue(), "application/octet-stream", stem + ".npz"
    raise ValueError("format: csv, json or npz")
