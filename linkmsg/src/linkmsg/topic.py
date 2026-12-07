"""Messages on fastmq topics (shared memory, one machine).

    w = Writer("anymal_state", JointState, names=joints)       # the topic {ns}_anymal_state
    w.write(t=0.1, q=q, dq=dq, tau=tau)                         # sends the layout first, when it changes, once a second

    r = Reader("anymal_state", [JointState])
    f = r.latest()                                              # the newest Frame, or None; r.connected

Names: {ns}_{name}, ns from STUDIO_LINK_NS (default "studio"; "" for the name as it is). One writer per topic, any
number of readers: the writer makes a broadcast topic (fastmq's broadcast mode), where every reader gets every frame
with its own cursor, from the next one on, and the writer never waits; a reader a whole ring (`capacity` frames)
behind skips ahead (Reader.missed). A fastmq without broadcast mode (before it) gives a queue: one reader. Both
ends must use the same max_size and capacity (fastmq refuses a mismatch): the defaults below, unless the config says
otherwise. A frame larger than max_size raises.
"""

from __future__ import annotations

import os
import re
import time

from linkmsg.message import Decoder, Encoder, Frame, MessageType

MAX_SIZE = 16384  # bytes a message: JointCommand of 400 joints; fastmq's sizes: 64, 256, 1024, 4096, 16384, 65536
CAPACITY = 64  # messages a topic holds: 4, 16, 64, 256, 1024
LAYOUT_EVERY = 1.0  # s between layouts: a reader that joins late waits at most this long


def namespace() -> str:
    return os.environ.get("STUDIO_LINK_NS", "studio")


def topic_name(name: str, ns: str | None = None) -> str:
    ns = namespace() if ns is None else ns
    return re.sub(r"[^A-Za-z0-9_]", "_", f"{ns}_{name}" if ns else name)


class Writer:
    def __init__(self, name: str, mtype: MessageType, names=(), meta: dict | None = None, ns: str | None = None,
                 max_size: int = MAX_SIZE, capacity: int = CAPACITY, layout_every: float = LAYOUT_EVERY, pub=None,
                 broadcast: bool = True):
        """pub: a publisher with publish(data, timeout) (tests); default fastmq's. broadcast: any number of readers
        (False: a queue, one reader, and write() returns False while it is full). self.broadcast: what the topic is."""
        self.topic = topic_name(name, ns)
        self.max_size, self.layout_every = int(max_size), float(layout_every)
        if pub is None:
            import fastmq

            args = dict(max_size=self.max_size, capacity=int(capacity), policy=fastmq.WaitPolicy.NonBlocking)
            try:
                pub = fastmq.Publisher(self.topic, broadcast=broadcast, **args)
            except TypeError:  # a fastmq before broadcast mode: a queue
                pub = fastmq.Publisher(self.topic, **args)
        self.pub = pub
        self.broadcast = bool(getattr(pub, "broadcast", False))
        self.enc = Encoder(mtype, names, meta)
        self._layout_at = None  # wall time of the last layout sent; None: send before the next frame
        self.sent = self.dropped = 0

    def set_layout(self, names=None, meta: dict | None = None) -> None:
        """New names or meta (None: as they were): the layout goes before the next frame if it changed."""
        if self.enc.set_layout(names, meta):
            self._layout_at = None

    def _send(self, data: bytes) -> bool:
        if len(data) > self.max_size:
            raise ValueError(f"{self.topic}: a message of {len(data)} bytes, the topic's max_size is {self.max_size}")
        ok = bool(self.pub.publish(data, timeout=0))
        self.sent += ok
        self.dropped += not ok
        return ok

    def write(self, **values) -> bool:
        """One frame (and the layout first when it is due). Never waits: False if the topic was full."""
        now = time.monotonic()
        if self._layout_at is None or now - self._layout_at >= self.layout_every:
            if self._send(self.enc.layout_message()):
                self._layout_at = now
        return self._send(self.enc.frame(**values))

    def close(self) -> None:
        self.pub = None


class Reader:
    def __init__(self, name: str, types, ns: str | None = None, max_size: int = MAX_SIZE,
                 capacity: int = CAPACITY, sub=None):
        """types: the message types expected (one or a list). sub: a subscriber with receive(timeout) and
        publisher_alive (tests); default fastmq's, which attaches when the writer comes and follows a restart."""
        self.topic = topic_name(name, ns)
        if sub is None:
            import fastmq

            sub = fastmq.Subscriber(self.topic, max_size=int(max_size), capacity=int(capacity), connect_timeout=0.0,
                                    policy=fastmq.WaitPolicy.Hybrid, reconnect=True)
        self.sub = sub
        self.dec = Decoder(types if isinstance(types, (list, tuple)) else [types])
        self.lost = 0  # messages fastmq could not hand over (a bad slot)

    @property
    def missed(self) -> int:
        """Frames this reader missed on a broadcast topic by falling a whole ring behind (0 on a queue)."""
        return int(getattr(self.sub, "dropped", 0)) if self.sub is not None else 0

    @property
    def connected(self) -> bool:
        """The writer is there and running."""
        return self.sub is not None and bool(self.sub.publisher_alive)

    def _next(self, timeout: float):
        try:
            m = self.sub.receive(timeout=timeout)
        except RuntimeError:  # fastmq.CorruptedError: skip the slot
            self.lost += 1
            return None, True
        return m, m is not None

    def read(self, timeout: float = 0.0) -> list[Frame]:
        """Every frame waiting, oldest first (layouts taken in on the way); waits up to `timeout` s for the first."""
        out = []
        wait = timeout
        while True:
            m, more = self._next(wait)
            wait = 0.0
            if not more:
                return out
            if m is None:
                continue
            f = self.dec.decode(m.data)
            if f is not None:
                out.append(f)

    def latest(self, timeout: float = 0.0) -> Frame | None:
        """The newest frame (the older ones dropped), or None."""
        frames = self.read(timeout)
        return frames[-1] if frames else None

    @property
    def layout(self):
        """The newest layout seen, or None."""
        return next(reversed(self.dec.layouts.values()), None)

    def close(self) -> None:
        self.sub = None
