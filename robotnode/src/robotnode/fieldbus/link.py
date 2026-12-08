"""The fieldbus's two topics between robotnode line (inner.py) and the gateway: raw bytes on fastmq (copied from
robot_studio's robotnode/fieldbus/link.py, the part the fieldbus uses). Topic names: {STUDIO_LINK_NS}_{line}_fieldbus_inputs
(line -> gateway: b"L" + the layouts as JSON, b"I" + an input image) and ..._outputs (gateway -> line: an output image)."""

from __future__ import annotations

import os
import re

BRIDGE_SIZE = 65536
BRIDGE_CAPACITY = 16


def namespace() -> str:
    return os.environ.get("STUDIO_LINK_NS", "studio")


def topic(line: str, kind: str, ns: str | None = None) -> str:
    """kind: inputs | outputs; line: the line's name ("fieldbus" for the old callers: the line's default)."""
    if kind not in ("inputs", "outputs"):
        raise ValueError(f"a fieldbus topic: inputs or outputs, not {kind}")
    stem = line if line.endswith("fieldbus") else f"{line}_fieldbus"
    return re.sub(r"[^A-Za-z0-9_]", "_", f"{ns or namespace()}_{stem}_{kind}")


class Writer:
    def __init__(self, name: str, max_size: int = BRIDGE_SIZE, capacity: int = BRIDGE_CAPACITY):
        import fastmq

        self.name, self.max_size = name, max_size
        fastmq.unlink(name)  # fresh: a reader attached to an old segment sees its writer gone and re-attaches
        self._pub = fastmq.Publisher(name, max_size=max_size, capacity=capacity, policy=fastmq.WaitPolicy.NonBlocking)

    def send_json(self, data: bytes) -> bool:
        """Bytes as they are (the name kept from robot_link)."""
        if self._pub is None:
            return False
        if len(data) > self.max_size:
            raise ValueError(f"{self.name}: a message of {len(data)} bytes (at most {self.max_size})")
        return self._pub.publish(data, timeout=0)

    def close(self) -> None:
        self._pub = None


class Reader:
    def __init__(self, name: str, max_size: int = BRIDGE_SIZE, capacity: int = BRIDGE_CAPACITY, raw: bool = True):
        import fastmq

        self.name, self._size = name, (max_size, capacity)
        self._sub = fastmq.Subscriber(name, max_size=max_size, capacity=capacity, connect_timeout=0.0,
                                      policy=fastmq.WaitPolicy.Hybrid, reconnect=True)

    @property
    def connected(self) -> bool:
        return self._sub is not None and self._sub.publisher_alive

    def receive(self, timeout: float = 0.0):
        if self._sub is None:
            return None
        try:
            m = self._sub.receive(timeout=timeout)
        except RuntimeError:  # a corrupted slot: skip it with a fresh attachment
            self.__init__(self.name, *self._size)
            return None
        return None if m is None else m.data

    def drain(self) -> list:
        out = []
        while (m := self.receive(0.0)) is not None:
            out.append(m)
        return out

    def close(self) -> None:
        self._sub = None
