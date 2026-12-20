"""The debug panel's record: what went wrong, kept for the page (the toast of an error is gone in seconds).

Sources: a node's own output (a traceback, a fatal line, a topic another publisher owns), a node that exited, an action the server
refused or failed, and the page's own script errors (reported by the page). One list per process; the page reads it (debug_list)."""
from __future__ import annotations

import collections
import re
import threading
import time

FATAL = re.compile(r"Traceback \(most recent call last\)|\b(Fatal|FATAL|CRITICAL)\b|\b\w*(Error|Exception)\b: |already owns topic|"
                   r"Segmentation fault|core dumped|Killed\b|^\s*raise \w+")
HINTS = (  # (pattern, what it usually is and what to do)
    (re.compile(r"already owns topic"), "Another studio or node on this machine publishes the same topic (the same project name on the same "
     "STUDIO_LINK_NS). Stop the other one, or start this studio with another STUDIO_LINK_NS."),
    (re.compile(r"No module named '?(\w+)"), "A Python package is missing in the node's Python (WORLDSTUDIO_SIM_PY / ISAAC_PY): install it there."),
    (re.compile(r"not allowed by the actuator|actuator is a PD drive|control mode \w+: this robot's actuator"),
     "The drive takes a position setpoint only: set command: mit in the actuator file if the real drive takes kp, kd and torque."),
    (re.compile(r"E-stop is latched"), "Reset the E-stop (button in the top bar) before anything moves."),
)


class DebugLog:
    def __init__(self, keep: int = 300):
        self.items: collections.deque[dict] = collections.deque(maxlen=keep)
        self.lock = threading.Lock()
        self.total = 0

    def add(self, source: str, text: str, level: str = "error", detail: str = "") -> None:
        text = str(text).strip()
        if not text:
            return
        hint = next((h for p, h in HINTS if p.search(text) or p.search(detail)), "")
        with self.lock:
            last = self.items[-1] if self.items else None
            if last and last["source"] == source and last["text"] == text:   # the same again: counted, not listed
                last["n"] += 1
                last["t"] = time.time()
                return
            self.total += 1
            self.items.append({"id": self.total, "t": time.time(), "source": source, "level": level, "text": text, "detail": detail,
                               "hint": hint, "n": 1})

    def node_line(self, node: str, line: str, context) -> None:
        """A line of a node's output: a fatal one is kept, with the lines before it (a traceback's header and its frames)."""
        if FATAL.search(line):
            self.add(f"node {node}", line, "error", "\n".join(list(context)[-12:] + [line]))

    def list(self, since: int = 0) -> list[dict]:
        with self.lock:
            return [dict(x) for x in self.items if x["id"] > since]

    def clear(self) -> None:
        with self.lock:
            self.items.clear()

    @property
    def count(self) -> int:
        with self.lock:
            return sum(1 for x in self.items if x["level"] == "error")


DEBUG = DebugLog()
