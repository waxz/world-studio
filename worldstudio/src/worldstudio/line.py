"""The studio's side of robotnode line (robotnode/flow/line.py: a project's conveyors moving parcels): its topics read
(the parcels' and moving parts' poses, the sensors, the state), its commands sent (TaskRequest: "command" with
flow.py's Flow.command fields, "reset").

    line_command {params: {element, speed | run | push | stroke | steer | level | on | interval | empty | reset_count}
                  or {clear: true} or {sources: bool}}
    line_reset
"""

from __future__ import annotations

import time

import numpy as np


class LineClient:
    def __init__(self, opts: dict, bus=None):
        from linkmsg import NodeState, Signals

        from robotnode.flow.line import STATE_MAX
        from robotnode.link import _reader

        self.name = str((opts or {}).get("name", "line"))
        self.bus = bus
        kw = lambda n: {} if bus is not None else {"max_size": n}  # noqa: E731  (fastmq: both ends the same)
        self.bodies_r = _reader(f"{self.name}_bodies", Signals, bus, **kw(1 << 16))
        self.sensors_r = _reader(f"{self.name}_sensors", Signals, bus)
        self.state_r = _reader(f"{self.name}_state", NodeState, bus, **kw(STATE_MAX))
        self.w = None
        self.state: dict | None = None
        self.seen = 0.0  # wall time the state last came
        self.bodies: dict[str, tuple] = {}  # body name -> (on, pos, wxyz)
        self.sensor_values: dict[str, float] = {}
        self.t = None

    def poll(self) -> bool:
        """Read what came; True when the bodies moved."""
        f = self.state_r.latest()
        if f is not None:
            self.state = (f.layout.meta or {}).get("state")
            self.seen = time.time()
        f = self.sensors_r.latest()
        if f is not None:
            self.sensor_values = dict(zip(f.layout.names, (float(x) for x in np.asarray(f["values"]).ravel())))
        f = self.bodies_r.latest()
        if f is None:
            return False
        self.t = float(f.t)
        v = dict(zip(f.layout.names, np.asarray(f["values"], float).ravel()))
        out = {}
        for key in v:
            if key.endswith(".x"):
                b = key[:-2]
                on = v.get(f"{b}.on", 1.0) > 0.5
                out[b] = (on, [v[f"{b}.x"], v[f"{b}.y"], v[f"{b}.z"]], [v[f"{b}.qw"], v[f"{b}.qx"], v[f"{b}.qy"], v[f"{b}.qz"]])
        self.bodies = out
        return True

    @property
    def up(self) -> bool:
        return time.time() - self.seen < 2.0

    def send(self, kind: str, params: dict) -> None:
        from robotnode.tasks import START, new_id

        from linkmsg import TaskRequest
        from robotnode.link import _writer

        if self.w is None:
            self.w = _writer(f"{self.name}_request", TaskRequest, [], {"kind": kind, "params": {}}, self.bus)
        self.w.set_layout(meta={"kind": kind, "params": dict(params)})
        self.w.write(t=time.time(), task=new_id(), action=START)

    def snapshot(self) -> dict:
        st = self.state or {}
        return {"name": self.name, "up": self.up, "time": st.get("time"), "parcels": st.get("parcels"),
                "units": st.get("units") or {}, "controllers": st.get("controllers") or [], "log": st.get("log") or [],
                "warnings": (st.get("scene") or {}).get("warnings") or [], "commands": st.get("commands", 0)}

    def close(self) -> None:
        if self.w is not None:
            self.w.close()
