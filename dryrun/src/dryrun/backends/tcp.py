"""The TCP driver: a bridge on the robot's side (its SDK, ROS, a fieldbus master) that speaks JSON lines:

    -> {"op": "hello"}                                <- {"ok": true, "joints": [names], "rate": Hz}
    -> {"op": "read"}                                 <- {"ok": true, "t": s, "q": [], "dq": [], "tau": [],
                                                          "extra": {"current": [], "temperature": [], ...}}
    -> {"op": "command", "seq": k, "q": [], "dq": [], "kp": [], "kd": [], "tau": []}   <- {"ok": true}
    -> {"op": "damp", "kd": []}                       <- {"ok": true}     kp = 0: the joints go soft
    -> {"op": "close"}

Arrays in the robot's joint order (hello's), its units (rad, rad/s, N m); `t` is its clock (the monitor's watchdog
uses it). The emulator (a simulated robot behind the same protocol) speaks it too.
"""

from __future__ import annotations

import json
import socket

from dryrun.backends.base import DriverError


class TcpDriver:
    takes_seq = True  # command() also takes the tick number

    def __init__(self, host: str, port: int, timeout: float = 0.5):
        self.addr, self.timeout = (host, int(port)), float(timeout)
        self.sock = None
        self.buf = b""

    def _call(self, msg: dict) -> dict:
        self.sock.sendall((json.dumps(msg) + "\n").encode())
        while b"\n" not in self.buf:
            chunk = self.sock.recv(1 << 16)
            if not chunk:
                raise DriverError("the robot closed the connection")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        reply = json.loads(line)
        if not reply.get("ok", False):
            raise DriverError(f"the robot refused {msg.get('op')}: {reply.get('error', reply)}")
        return reply

    def connect(self) -> dict:
        self.sock = socket.create_connection(self.addr, timeout=max(self.timeout, 2.0))
        self.sock.settimeout(self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return self._call({"op": "hello"})

    def read(self) -> dict:
        return self._call({"op": "read"})

    def command(self, q, dq, kp, kd, tau, seq: int = 0) -> None:
        self._call({"op": "command", "seq": seq, "q": list(map(float, q)), "dq": list(map(float, dq)),
                    "kp": list(map(float, kp)), "kd": list(map(float, kd)), "tau": list(map(float, tau))})

    def damp(self, kd) -> None:
        self._call({"op": "damp", "kd": list(map(float, kd))})

    def close(self) -> None:
        if self.sock is not None:
            try:
                self._call({"op": "close"})
            except Exception:
                pass
            self.sock.close()
            self.sock = None
