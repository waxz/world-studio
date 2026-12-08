"""The studio on the data link (linkmsg): it follows the robot's state and the run's status, and can drive the robot.

    live = Live(cfg); live.start()
    s = live.snapshot()            # q (robot order), t, rate, connected, the run's status, notes
    live.history(since)            # every state and command read since a count: for plots and the tool's path
    drv = Driver(cfg)              # the command topic, only while no controller writes it (one writer a topic)
    drv.step(target_q, live)       # toward the target at most controller.max_speed rad/s, from the measured pose

Reading `state` beside the controller needs fastmq's broadcast mode (every reader gets every frame); on a queue topic
(a fastmq without it) a second reader takes frames from the controller, so the studio does not read it then: it reads
the first of link.state_copies if there is one, else it says why it is not following.
"""

from __future__ import annotations

import threading
import time
from collections import deque

import numpy as np

from linkmsg import JointCommand, JointState, RunStatus

from robotnode.config import Config
from robotnode.link import Bus, _Order, _reader, _writer


def _scalar(x) -> int:
    return int(np.asarray(x).ravel()[0])


HISTORY = 15000  # states and commands kept: a minute at 250 Hz


class Live:
    def __init__(self, cfg: Config, bus: Bus | None = None, period: float = 0.002):
        self.cfg, self.bus, self.period = cfg, bus, period
        self.names = cfg.link.link_names(cfg.robot.joints)
        self._order = _Order(self.names)
        self.topic = cfg.link.state
        self.state_r = _reader(self.topic, JointState, bus)
        self.status_r = _reader(cfg.link.status, RunStatus, bus)
        self.cmd_r = _reader(cfg.link.command, JointCommand, bus)  # read only on a broadcast topic (see _cmd_ok)
        self._cmd_ok = bus is not None
        self.states: deque = deque(maxlen=HISTORY)  # (count, t, q, dq, tau) of every state read
        self.cmds: deque = deque(maxlen=HISTORY)    # (count, t, q, dq, tau_ff) of every command read
        self.n_states = self.n_cmds = 0
        self.lock = threading.Lock()
        self.q = self.dq = self.tau = None
        self.t = self.wall = None
        self.frames = 0
        self._arrivals: deque[float] = deque()
        self.status: dict | None = None
        self.note = ""
        self._queue_checked = bus is not None  # the in-process bus: every reader gets every message
        self._stop = threading.Event()
        self._thread = None

    # ---- the topic's mode ----
    def _check_queue(self) -> bool:
        """True when the state topic may be read here. Decided once, when the writer is first seen."""
        sub = self.state_r.sub
        if not getattr(sub, "attached", True):
            return False  # no writer yet: nothing to read either way
        if hasattr(sub, "broadcast") and sub.broadcast:
            self._queue_checked = True
            return True
        copies = self.cfg.link.state_copies
        if copies:
            self.topic = copies[0]
            self.state_r = _reader(self.topic, JointState, self.bus)
            self.note = f"{self.cfg.link.state} is a queue (one reader): following {self.topic}, the studio's copy"
        else:
            self.state_r = None
            self.note = (f"{self.cfg.link.state} is a queue (fastmq without broadcast mode): reading it would take "
                         "states from the controller. Not following; install fastmq with broadcast mode (or set "
                         "link.state_copies)")
        self._queue_checked = True
        return self.state_r is not None

    # ---- reading ----
    def poll(self) -> int:
        """Takes in what is waiting; the number of states."""
        n = 0
        if not self._queue_checked and not self._check_queue():
            pass
        elif self.state_r is not None:
            frames = self.state_r.read()
            if frames:
                f = frames[-1]
                o = self._order
                now = time.monotonic()
                with self.lock:
                    for g in frames:
                        self.n_states += 1
                        self.states.append((self.n_states, float(g.t), o.take(g, "q"), o.take(g, "dq"), o.take(g, "tau")))
                    self.q, self.dq, self.tau = o.take(f, "q"), o.take(f, "dq"), o.take(f, "tau")
                    self.t, self.wall = f.t, f.wall
                    self.frames += len(frames)
                    self._arrivals.extend([now] * len(frames))
                n = len(frames)
        self._poll_commands()
        f = self.status_r.latest()
        if f is not None:
            lay = f.layout
            meta = lay.meta
            phases, states = meta.get("phases") or [], meta.get("states") or []
            c, p, s = _scalar(f["command"]), _scalar(f["phase"]), _scalar(f["state"])
            with self.lock:
                self.status = {"t": f.t, "command": lay.names[c] if c < len(lay.names) else str(c),
                               "command_index": c, "commands": len(lay.names),
                               "phase": phases[p] if p < len(phases) else str(p),
                               "state": states[s] if s < len(states) else str(s),
                               "where": meta.get("where", ""), "message": meta.get("message", ""), "wall": f.wall}
        return n

    def _poll_commands(self) -> None:
        """The commands the runner gets (the controller's, or the studio's drive), when reading them takes none from
        the runner: an in-process bus, or a broadcast topic (decided when its writer is first seen)."""
        if not self._cmd_ok:
            sub = self.cmd_r.sub
            if not getattr(sub, "attached", True):
                return
            if not getattr(sub, "broadcast", False):
                return  # a queue: the runner's own; never read here
            self._cmd_ok = True
        frames = self.cmd_r.read()
        if not frames:
            return
        o = self._order
        with self.lock:
            for g in frames:
                self.n_cmds += 1
                self.cmds.append((self.n_cmds, float(g.t), o.take(g, "q"), o.take(g, "dq"), o.take(g, "tau_ff")))

    def history(self, since_state: int = 0, since_cmd: int = 0):
        """(states, commands) read after these counts: lists of (count, t, q, dq, tau or tau_ff), oldest first."""
        with self.lock:
            st = [x for x in self.states if x[0] > since_state] if since_state < self.n_states else []
            cm = [x for x in self.cmds if x[0] > since_cmd] if since_cmd < self.n_cmds else []
        return st, cm

    def rate(self) -> float:
        """States a second, over the last second."""
        now = time.monotonic()
        with self.lock:
            while self._arrivals and now - self._arrivals[0] > 1.0:
                self._arrivals.popleft()
            return float(len(self._arrivals))

    @property
    def connected(self) -> bool:
        return self.state_r is not None and self.state_r.connected

    @property
    def missed(self) -> int:
        return self.state_r.missed if self.state_r is not None and hasattr(self.state_r, "missed") else 0

    def snapshot(self) -> dict:
        rate = self.rate()
        with self.lock:
            return {"q": None if self.q is None else self.q.copy(), "t": self.t, "wall": self.wall,
                    "frames": self.frames, "rate": rate, "connected": self.connected, "topic": self.topic,
                    "missed": self.missed, "status": None if self.status is None else dict(self.status),
                    "note": self.note}

    # ---- the thread ----
    def start(self) -> Live:
        self._thread = threading.Thread(target=self._run, name="worldstudio-live", daemon=True)
        self._thread.start()
        return self

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                n = self.poll()
            except Exception as e:  # keep following: a bad frame is not the end
                self.note = f"link: {e}"
                n = 0
            if n == 0:
                time.sleep(self.period)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)


class DriverRefused(RuntimeError):
    pass


class Driver:
    """The studio as the controller: writes JointCommand on the command topic. fastmq has one writer a topic, so this
    is refused while a controller runs (and a controller started later is refused while this is open: close() it).

    step(target, live): the command moves from the measured pose toward the target at most `max_speed` rad/s (config
    controller.max_speed), so a slider dragged far does not become a jump; the runner's gains (the actuator's) hold."""

    def __init__(self, cfg: Config, bus: Bus | None = None, max_speed: float | None = None):
        self.cfg = cfg
        names = cfg.link.link_names(cfg.robot.joints)
        try:
            self.w = _writer(cfg.link.command, JointCommand, names, {"units": "rad", "from": "worldstudio"}, bus)
        except RuntimeError as e:
            raise DriverRefused(f"{cfg.link.command} has a writer already (a controller running?): {e}") from None
        self.max_speed = float(cfg.controller.max_speed if max_speed is None else max_speed)
        self.q = None  # the command sent last
        self._at = None

    def step(self, target, live: Live) -> np.ndarray | None:
        s = live.snapshot()
        if s["q"] is None:
            return None
        now = time.monotonic()
        target = np.asarray(target, float)
        if self.q is None:
            self.q = s["q"].copy()
        dt = 0.0 if self._at is None else min(now - self._at, 0.1)
        self._at = now
        step = self.max_speed * dt
        self.q = self.q + np.clip(target - self.q, -step, step)
        self.w.write(t=s["t"], q=self.q)
        return self.q

    def close(self) -> None:
        if self.w is not None:
            self.w.close()
            self.w = None
