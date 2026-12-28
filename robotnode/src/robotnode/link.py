"""The data link of one robot, on linkmsg: the robot side and the controller side of three topics.

    topic (config link:)  type          written by       read by
    state                 JointState    the robot side   the controller side
    state_copies          JointState    the robot side   one other reader each (an older fastmq only)
    command               JointCommand  the controller   the robot side
    status                RunStatus     the controller   the studio, a log

Arrays are in the robot's joint order (config robot.joints) on both sides; on the topics the joints carry the link's
names (config link.joints maps the robot's name to the link's; the same name otherwise), so a robot and a controller
that name their joints differently meet on the link. A frame's joints are matched by name: a joint missing from a
command is NaN (not commanded).

Every topic is a broadcast one (linkmsg's Writer, fastmq's broadcast mode): any number of readers, so the studio reads
`state` beside the controller. A fastmq before broadcast mode gives queues, one reader a topic (a second one takes some
of the frames); there the robot side can write its state again on each of `state_copies`, one per other reader.

transport: fastmq (default), or a Bus: an in-process stand-in with the same calls, for one process (tests, `local`).
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass

import numpy as np

from linkmsg import JointCommand, JointState, Reader, RunStatus, Writer

from robotnode.config import Config


# ---- an in-process transport ----------------------------------------------------------------------------------------
class _Msg:
    __slots__ = ("data",)

    def __init__(self, data):
        self.data = data


class Bus:
    """Topics in memory: every reader gets every message from when it attached (a list and a cursor each)."""

    def __init__(self):
        self.msgs: dict[str, list[bytes]] = defaultdict(list)
        self.alive: dict[str, bool] = defaultdict(bool)

    def publisher(self, topic: str):
        bus = self

        class Pub:
            def publish(self, data, timeout=0.0):
                bus.msgs[topic].append(bytes(data))
                return True

        self.alive[topic] = True
        return Pub()

    def subscriber(self, topic: str):
        bus = self

        class Sub:
            k = len(bus.msgs[topic])

            @property
            def publisher_alive(self):
                return bus.alive[topic]

            def receive(self, timeout=0.0):
                msgs = bus.msgs[topic]
                if self.k >= len(msgs):
                    return None
                self.k += 1
                return _Msg(msgs[self.k - 1])

        return Sub()

    def close(self, topic: str) -> None:
        self.alive[topic] = False


def _writer(name, mtype, names, meta=None, bus: Bus | None = None, **kw) -> Writer:
    """kw: Writer's (capacity, max_size): both ends of a topic the same."""
    if bus is None:
        return Writer(name, mtype, names, meta, **kw)
    from linkmsg.topic import topic_name

    return Writer(name, mtype, names, meta, pub=bus.publisher(topic_name(name)),
                  **({"max_size": kw["max_size"]} if "max_size" in kw else {}))  # (its size check, as fastmq's)


def _reader(name, mtype, bus: Bus | None = None, **kw) -> Reader:
    if bus is None:
        return Reader(name, mtype, **kw)
    from linkmsg.topic import topic_name

    return Reader(name, mtype, sub=bus.subscriber(topic_name(name)))


class _Order:
    """A frame's per-joint arrays in the robot's order: indices cached per layout."""

    def __init__(self, link_names: list[str]):
        self.names = link_names
        self._cache: dict[int, tuple[np.ndarray, np.ndarray]] = {}

    def take(self, frame, field: str) -> np.ndarray:
        lay = frame.layout
        idx = self._cache.get(lay.id)
        if idx is None:
            pos = {n: k for k, n in enumerate(lay.names)}
            have = np.array([n in pos for n in self.names])
            idx = (have, np.array([pos.get(n, 0) for n in self.names], int))
            self._cache[lay.id] = idx
        have, src = idx
        out = np.full(len(self.names), np.nan)
        vals = frame[field]
        out[have] = vals[src[have]]
        return out


@dataclass
class State:
    t: float
    q: np.ndarray
    dq: np.ndarray
    tau: np.ndarray
    wall: float


@dataclass
class Command:
    t: float
    q: np.ndarray
    dq: np.ndarray
    tau_ff: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    wall: float


# ---- the two sides ---------------------------------------------------------------------------------------------------
class RobotSide:
    """What a runner uses: write the state, read the newest command."""

    def __init__(self, cfg: Config, bus: Bus | None = None):
        names = cfg.link.link_names(cfg.robot.joints)
        self.state_w = _writer(cfg.link.state, JointState, names, {"units": "rad"}, bus)
        self.copies = [_writer(t, JointState, names, {"units": "rad", "copy_of": cfg.link.state}, bus)
                       for t in cfg.link.state_copies]
        self.cmd_r = _reader(cfg.link.command, JointCommand, bus)
        self._order = _Order(names)

    def publish(self, t: float, q, dq, tau) -> bool:
        for w in self.copies:
            w.write(t=t, q=q, dq=dq, tau=tau)
        return self.state_w.write(t=t, q=q, dq=dq, tau=tau)

    def command(self) -> Command | None:
        f = self.cmd_r.latest()
        if f is None:
            return None
        o = self._order
        if not any(n in f.layout.names for n in o.names):   # another robot's, or misnamed: no command (else: fresh, with no angle in it, and
            return None                                     # the arm limp instead of held)
        return Command(t=f.t, q=o.take(f, "q"), dq=o.take(f, "dq"), tau_ff=o.take(f, "tau_ff"), kp=o.take(f, "kp"),
                       kd=o.take(f, "kd"), wall=f.wall)

    @property
    def controller_connected(self) -> bool:
        return self.cmd_r.connected


class ControllerSide:
    """What a controller uses: read the newest state, write commands and the run's status."""

    def __init__(self, cfg: Config, bus: Bus | None = None, commands: list[str] = (), phases: list[str] = ()):
        names = cfg.link.link_names(cfg.robot.joints)
        self.state_r = _reader(cfg.link.state, JointState, bus)
        self.cmd_w = _writer(cfg.link.command, JointCommand, names, {"units": "rad"}, bus)
        self.status_w = _writer(cfg.link.status, RunStatus, list(commands),
                                {"phases": list(phases), "states": ["idle", "running", "done", "error"],
                                 "where": cfg.runner.kind, "message": ""}, bus)
        self._order = _Order(names)
        self.phases = list(phases)

    def state(self) -> State | None:
        f = self.state_r.latest()
        if f is None:
            return None
        o = self._order
        return State(t=f.t, q=o.take(f, "q"), dq=o.take(f, "dq"), tau=o.take(f, "tau"), wall=f.wall)

    def command(self, t: float, q, dq=None, tau_ff=None, kp=None, kd=None) -> bool:
        return self.cmd_w.write(t=t, q=q, dq=dq, tau_ff=tau_ff, kp=kp, kd=kd)

    def status(self, t: float, command: int, phase: str, state: str = "running", message: str | None = None) -> bool:
        if message is not None and message != self.status_w.enc.layout.meta.get("message"):
            self.status_w.set_layout(meta={**self.status_w.enc.layout.meta, "message": message})
        states = self.status_w.enc.layout.meta["states"]
        return self.status_w.write(t=t, command=int(command), phase=self.phases.index(phase) if phase in self.phases else 0,
                                   state=states.index(state))

    @property
    def robot_connected(self) -> bool:
        return self.state_r.connected


class JointStream:
    """Joint commands of your own program, passed on by the controller (a forward task, control/forward.py): the task
    started here (its params: timeout, max_speed, margin), each send() a JointCommand on link.forward, stop() ends it
    (the arm to rest, held). client: a TaskClient already made (one writer a topic), else one is made."""

    def __init__(self, cfg: Config, bus: Bus | None = None, client=None, start: bool = True, **params):
        from robotnode.tasks import TaskClient

        self.cfg = cfg
        names = cfg.link.link_names(cfg.robot.joints)
        self.w = _writer(cfg.link.forward, JointCommand, names, {"units": "rad"}, bus)
        self.client = client if client is not None else TaskClient(cfg, bus)
        self.tid = self.client.start("forward", **params) if start else None

    def send(self, q, dq=None, tau_ff=None, kp=None, kd=None, t: float | None = None) -> bool:
        """One command: q (rad, every joint), dq, tau_ff, kp, kd where you have them (else NaN: the controller fills)."""
        import time

        return self.w.write(t=time.time() if t is None else t, q=q, dq=dq, tau_ff=tau_ff, kp=kp, kd=kd)

    def stop(self) -> None:
        if self.tid is not None:
            self.client.stop(self.tid)
            self.tid = None
