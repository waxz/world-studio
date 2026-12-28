"""The simulation's fieldbus on TCP: the inner controller robotnode/fieldbus/inner.py (in robotnode line) on one side (fastmq shared memory, the
line's whole channel), PLCs and other programs on the other (framed TCP, robotnode/fieldbus/tcp.py), one port per
channel of a config file, each with its own input and output images.

    python -m robotnode.fieldbus.gateway examples/two_arm_cell --config cell_fieldbus.yaml
    (worldstudio/run.sh project starts it when the project's line has fieldbus:)
    python -m robotnode.fieldbus.gateway examples/two_arm_cell --write-config all.yaml
                                                           (a config with one channel of the whole line, to cut down)

Without --config: one channel, the whole line, on --port (the simulation's own layout).

From the simulator (fastmq topic <ns>_fieldbus_inputs): b"L" + the line's description (JSON: its two layouts), when it
changes and once a second; b"I" + an input image, every scan. Each channel's clients get their input image, its
fields taken from the simulation's (IO frames, node 0; the newest wins for a client that is behind). From a client:
an IO frame of its channel's output size sets the simulation's fields that channel has; the others stay where the
line has them (the outputs that hold it as it is, from its feedback at the first image, and the project's speeds);
the whole output image goes to the simulator (topic <ns>_fieldbus_outputs), applied at its next scan. LAYOUT_CHECK is
answered with the channel's layouts (1: both match), LAYOUT_JSON with their description, HOLD with the channel's
output image as the line is now.

The watchdog (a channel's `watchdog:`, 0.5 s by default, 0 off): once a client has written a channel's outputs, they go
to the safe state (devices.safe: conveyors, sorters and sources stopped, pushers home, no pulses; speeds, levels and
angles kept) when that client disconnects, or when no output image came for `watchdog` seconds of both the wall clock
and the simulation's time (a paused simulation never trips it). It is armed again by the next output image; a client
that connects again asks HOLD and gets the stopped line.

An output image is taken only from a client whose LAYOUT_CHECK on that connection matched, with the channel's node
(a channel of a config), and from one client a channel: the first that writes, until it disconnects or the watchdog
trips on its silence. An image with a value that is no finite number, or too large for the line's type, is refused whole.

Its performance, every second (Gateway.report): per channel the clients, the input images sent to them and the output
images taken a second, the round trip (rtt_ms: every input image sent -> the first output image that answers it or a
newer one, by its clock/ack_ns: what an event in the simulation waits for, the client's cycle and the network both ways;
rtt_ack_ms: only the image each output names, the newest the client had: always the freshest, so lower), the age of the newest output image, frames a slow client
did not get (dropped: a newer one replaced it), refused and rejected images, watchdog trips (its writer silent) and
safe states on a disconnect (left: its writer gone, as a client that stops does); the simulation's images
a second. --stats prints it as a line "[stats] {json}" (the studio reads it: the TCP indicator, the Fieldbus tab),
--perf-log FILE appends it as CSV (a row a channel a second), and every 10 s a line for people.
"""

from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

from robotnode.fieldbus import tcp
from robotnode.fieldbus.tcp import ChannelSpec, Layout

LAYOUT_MSG, IMAGE_MSG = b"L", b"I"


class Router:
    """The channels' images mapped onto the simulation's (no I/O: the gateway's logic, tested on its own)."""

    def __init__(self, specs: list[ChannelSpec], speeds: dict[str, float] | None = None):
        owner: dict[str, str] = {}
        for s in specs:
            for dst in s.targets.values():
                if dst.startswith(("clock/", "debug/")):  # each channel's clock is its own (its round trip); the first one's
                    continue                               #   goes on; the debug device is the PLC's own: no counterpart
                if dst in owner:
                    raise ValueError(f"the simulation's {dst} is an output of channels {owner[dst]} and {s.name}")
                owner[dst] = s.name
        if any(s.inputs is None for s in specs) and len(specs) > 1:
            raise ValueError("a channel of the whole line is the only channel")
        self.specs = specs
        self.speeds = speeds or {}
        self.sim_in: Layout | None = None
        self.sim_out: Layout | None = None
        self.desc: dict | None = None
        self.layouts: list[tuple[Layout, Layout] | None] = [(s.inputs, s.outputs) if s.inputs is not None else None
                                                              for s in specs]
        self._ins: list[list[tuple[int, int]]] = [[] for _ in specs]   # (channel field, the simulation's field)
        self._outs: list[list[tuple[int, int]]] = [[] for _ in specs]
        self._take: list[list[int]] = [[] for _ in specs]   # per channel input field: the simulation's field (-1: none, 0)
        self.why = ""   # why outputs() did not take the last image
        self.out: list | None = None   # the simulation's output values: hold, then what the channels set
        self._t = None
        self._t_at: int | None = None

    def set_layout(self, desc: dict) -> list[str]:
        """The simulation's description: maps every channel onto it. What did not map (a message each)."""
        self.desc = desc
        self.sim_in = Layout.from_description(desc["inputs"])
        self.sim_out = Layout.from_description(desc["outputs"])
        si = {f.path: i for i, f in enumerate(self.sim_in.fields)}
        so = {f.path: i for i, f in enumerate(self.sim_out.fields)}
        self._t_at = si.get("clock/t_ns")
        notes = []
        clock_of = None  # the channel whose clock outputs go to the simulation (the first that has them)
        for c, s in enumerate(self.specs):
            if s.inputs is None:  # the whole line
                self.layouts[c] = (self.sim_in, self.sim_out)
                self._ins[c] = [(i, i) for i in range(len(self.sim_in.fields))]
                self._outs[c] = [(i, i) for i in range(len(self.sim_out.fields))]
                continue
            for lay, src, sim, pairs, what in ((s.inputs, s.sources, si, self._ins, "input"),
                                               (s.outputs, s.targets, so, self._outs, "output")):
                pairs[c] = []
                for i, f in enumerate(lay.fields):
                    if what == "output" and src.get(f.path, f.path).startswith("clock/"):
                        clock_of = c if clock_of is None else clock_of
                        if clock_of != c:
                            continue  # another channel's clock: the gateway's round trip only
                    j = sim.get(src.get(f.path, f.path))
                    if j is None and f.device == "debug":
                        continue  # the PLC's own debug values: kept for the studio, not given to the simulation
                    if j is None:
                        notes.append(f"channel {s.name}: its {what} {f.path} is the simulation's "
                                     f"{src.get(f.path, f.path)}, which it does not have (left 0)")
                    else:
                        pairs[c].append((i, j))
        for c, lay in enumerate(self.layouts):
            at = dict(self._ins[c])
            self._take[c] = [at.get(i, -1) for i in range(len(lay[0].fields))] if lay is not None else []
        self.out, self._t = None, None
        return notes

    def inputs(self, image: bytes, extra: dict | None = None) -> list[bytes | None]:
        """The simulation's input image -> each channel's (None: no layout yet). extra[c]: values the gateway itself
        puts in channel c's image, by path (the debug/pong echo)."""
        vals = self.sim_in.flat(image)
        t = vals[self._t_at] if self._t_at is not None else None
        if self.out is None or (t is not None and self._t is not None and t < self._t):
            self.out = self._hold(image)  # the first image, or the simulation started over
        self._t = t
        vals.append(0)   # (what a field the simulation does not have takes: _take's -1)
        out = []
        for c, lay in enumerate(self.layouts):
            if lay is None:
                out.append(None)
                continue
            v = [vals[j] for j in self._take[c]]
            for path, val in ((extra or {}).get(c) or {}).items():
                if path in lay[0]._by_path:
                    v[lay[0].index(path)] = val
            out.append(lay[0].pack_flat(v))
        return out

    def outputs(self, c: int, image: bytes) -> bytes | None:
        """Channel c's output image -> the simulation's whole output image (None: not taken, self.why says why: not yet, not its
        size, a value that is no number or does not fit). A refused image changes nothing: the values are every channel's."""
        lay, self.why = self.layouts[c], ""
        if lay is None or self.out is None:
            self.why = "no image from the simulation yet"
            return None
        if len(image) != lay[1].size:
            self.why = f"an output image of {len(image)} bytes, the channel's has {lay[1].size}"
            return None
        vals, new = lay[1].flat(image), list(self.out)
        for i, j in self._outs[c]:
            v = new[j] = vals[i]
            if v.__class__ is float and not math.isfinite(v):
                self.why = f"{lay[1].fields[i].path} is {v}: not a number the line can take"
                return None
        try:
            img = self.sim_out.pack_flat(new)
        except (ValueError, OverflowError) as e:   # an LREAL past a REAL's range
            self.why = f"a value that does not fit the simulation's type: {e}"
            return None
        self.out = new
        return img

    def safe(self, c: int) -> bytes | None:
        """Channel c's outputs to the safe state (devices.safe): the simulation's whole output image (None: not yet)."""
        from robotnode.fieldbus.devices import KINDS, safe

        if self.out is None or not self._outs[c]:
            return None
        now = self.sim_out.unpack(self.sim_out.pack_flat(self.out))
        vals = self.sim_out.flat(self.sim_out.pack(
            {d: safe(KINDS[k], now.get(d, {})) if k in KINDS else now.get(d, {}) for d, k, _ in self.sim_out.devices}))
        for _i, j in self._outs[c]:
            self.out[j] = vals[j]
        return self.sim_out.pack_flat(self.out)

    def hold(self, c: int) -> bytes:
        """Channel c's output image as the line is now (empty: not known yet)."""
        lay = self.layouts[c]
        if lay is None or self.out is None:
            return b""
        v = [0] * len(lay[1].fields)
        for i, j in self._outs[c]:
            v[i] = self.out[j]
        return lay[1].pack_flat(v)

    def _hold(self, image: bytes) -> list:
        from robotnode.fieldbus.devices import KINDS, hold

        fb = self.sim_in.unpack(image)
        vals = {}
        for dev, kind, _ in self.sim_out.devices:
            k = KINDS.get(kind)
            if k is not None:
                vals[dev] = hold(k, fb.get(dev, {}), self.speeds.get(dev))
        return self.sim_out.flat(self.sim_out.pack(vals))


class Gateway:
    def __init__(self, specs: list[ChannelSpec], speeds: dict[str, float] | None = None, verbose: bool = True,
                 line: str = "line", echo_now: bool | None = None, ack_frames: bool | None = None):
        from robotnode.fieldbus import link as rl

        self.verbose = verbose
        # echo_now (a debugging aid for measuring the PLC's link: --echo-ping, or ROBOTNODE_ECHO_PING=1): answer a
        # ping at once, in an extra input image (the newest one with debug/pong set), instead of waiting up to one image
        # interval for the next simulation image. The program sees one more image per ping; the control data is the same.
        self.echo_now = bool(os.environ.get("ROBOTNODE_ECHO_PING")) if echo_now is None else echo_now
        self.echoes = 0
        # ack_frames (--ack-frames, or ROBOTNODE_ACK_FRAMES=1): answer every accepted output image with a 1-byte ACK frame
        # at once. A TCP stack that holds a small segment until the previous one is acknowledged (Nagle) sends the PLC's
        # next frame only when the acknowledgement comes, and it comes with the next data the other way: without this, the
        # next input image, every few ms, so the PLC's frames leave in pairs. The program counts the frame as an unknown
        # type and ignores it.
        self.ack_frames = bool(os.environ.get("ROBOTNODE_ACK_FRAMES")) if ack_frames is None else ack_frames
        self.acks = 0
        self.router = Router(specs, speeds)
        self._lock = threading.Lock()
        self.stats = {"images_in": 0, "images_out": 0, "rejected": 0, "refused": 0, "watchdog": 0}
        n = len(specs)
        self._armed, self._writer = [False] * n, [None] * n  # a client wrote the channel's outputs; which one
        self._checked: list[set[int]] = [set() for _ in specs]  # the clients whose LAYOUT_CHECK matched
        self._refusals: dict[tuple[int, int], int] = {}  # (channel, client): its output images refused
        self._refuse_why: list[str] = [""] * n          # why the newest output image of each channel was refused
        self._io_at: list[tuple[float, int | None]] = [(0.0, None)] * n  # its last image: wall clock, simulated ns
        # the performance (report()): per channel, counted since the start; the window: since the last report
        self.chan = [{"in": 0, "out": 0, "refused": 0, "rejected": 0, "watchdog": 0, "left": 0} for _ in specs]
        self._sent_t = [collections.OrderedDict() for _ in specs]  # input image's clock t_ns -> when it was sent
        self._rtt: list[list[float]] = [[] for _ in specs]  # ms, this window: every image's wait for an answer (event to effect)
        self._rtt_ack: list[list[float]] = [[] for _ in specs]  # ms, this window: the image the output names (the newest the client had)
        self._out_wall = [0.0] * n  # when the newest output image came
        self._last_in: list[bytes | None] = [None] * n   # each channel's newest input image (to the clients) and output image
        self._last_out: list[bytes | None] = [None] * n  #   (from its writer), decoded once a second for report()'s io
        self._check: list[dict | None] = [None] * n   # each channel's newest LAYOUT_CHECK: what the client sent, the verdict
        self._ping_seq = [None] * n                   # the debug/ping_seq of the last ping-pong measurement taken from each channel
        self._pingq: list[list[float]] = [[] for _ in specs]   # ms: the PLC's ping-pong measurements this window
        self._arr_at: list[float | None] = [None] * n          # when each channel's last output image arrived (perf_counter)
        self._cycq: list[list[float]] = [[] for _ in specs]    # ms: the PLC's own scan period (debug/cycle_us) of each image
        self._gapq: list[list[float]] = [[] for _ in specs]    # ms: the spacing between the writer's output images this window
        self._ping: list[int | None] = [None] * n   # each channel's newest debug/ping from its writer (echoed as debug/pong)
        self._busy = 0.0      # s spent handling frames and images since the last report: the gateway's own load
        self._win = {"t": time.monotonic(), "sim": 0, "chan": [dict(x) for x in self.chan]}
        self._started = time.time()
        self.last_report: dict | None = None
        self._unsent: bytes | None = None      # the newest output image the simulator's full queue did not take (it is not reading)
        self._sent_lock = threading.Lock()     # _sent_t: filled by the poll thread, emptied by the clients'
        self._sim_r = rl.Reader(rl.topic(line, "inputs"), rl.BRIDGE_SIZE, rl.BRIDGE_CAPACITY, raw=True)
        self._sim_w = rl.Writer(rl.topic(line, "outputs"), rl.BRIDGE_SIZE, rl.BRIDGE_CAPACITY)
        self.servers: list[tcp.TcpServer] = []
        try:
            for c, s in enumerate(specs):
                srv = tcp.TcpServer(s.host, s.port, on_frame=lambda f, c=c: self._from_client(c, f),
                                    on_connect=lambda conn, c=c: self._conn(c, conn),
                                    on_disconnect=lambda conn, c=c: self._gone(c, conn))
                srv.endian = s.endian
                self.servers.append(srv)
        except OSError:
            self.close()
            raise
        self.ports = [srv.port for srv in self.servers]
        self._stop = False

    @property
    def port(self) -> int:
        return self.ports[0]

    def _say(self, *a) -> None:
        if self.verbose:
            print("[fieldbus]", *a, flush=True)

    def _conn(self, c: int, conn: int) -> None:
        p = self.servers[c].peer(conn)
        self._say(f"{self.router.specs[c].name}: client {conn} connected from {p.address if p else '?'}")

    def _gone(self, c: int, conn: int) -> None:
        self._say(f"{self.router.specs[c].name}: client {conn} disconnected")
        self._checked[c].discard(conn)
        self._arr_at[c] = None
        self._refusals.pop((c, conn), None)
        if self._armed[c] and self._writer[c] == conn:
            self._trip(c, f"its client {conn} disconnected", left=True)

    # ---- the watchdog ----------------------------------------------------------------------------------------------
    def _watch(self) -> None:
        now, t = time.monotonic(), self.router._t
        for c, spec in enumerate(self.router.specs):
            if not self._armed[c] or spec.watchdog <= 0:
                continue
            at, t_at = self._io_at[c]
            if t is not None and t_at is not None and t < t_at:  # the simulation started over
                self._io_at[c] = (now, t)
                continue
            wall = now - at
            sim = wall if t is None or t_at is None else (t - t_at) * 1e-9
            if wall > spec.watchdog and sim > spec.watchdog:
                self._trip(c, f"no output image for {wall:.2f} s ({sim:.2f} s simulated)")

    def _trip(self, c: int, why: str, left: bool = False) -> None:
        spec = self.router.specs[c]
        with self._lock:
            if not self._armed[c]:
                return
            self._armed[c] = False
            self._writer[c] = None   # the channel is free: the PLC may be back on a new connection while its old one is half open
            img = self.router.safe(c)
            if img is not None:
                self._to_sim(img)
        self.stats["watchdog"] += 1
        self.chan[c]["left" if left else "watchdog"] += 1
        msg = f"watchdog: {why}: the channel's outputs to the safe state (stopped, pushers home, sources off)"
        self._say(f"{'' if left else 'WARNING '}{spec.name}: {msg}")
        if self.servers[c].clients:
            self.servers[c].send(msg.encode(), tcp.TEXT, 0)

    def _to_sim(self, img: bytes) -> None:
        """The whole output image to the simulator (the lock held). Its queue is full while it does not read (stalled, or starting
        again): the newest image is kept and poll() sends it as soon as there is room, or a safe state would be lost."""
        self._unsent = None if self._sim_w.send_json(img) else img

    def _refuse(self, c: int, f: tcp.Frame) -> str:
        """Why a client's output image is not taken ("": it is): its layout not checked, another node, or the channel
        written by another client that is still connected (one writer a channel; it goes when that one does)."""
        spec = self.router.specs[c]
        if f.conn not in self._checked[c]:
            return "no matching LAYOUT_CHECK on this connection yet (send it first; verdict 1)"
        if spec.inputs is not None and f.node != spec.node:
            return f"node {f.node}, the channel's is {spec.node}"
        w = self._writer[c]
        if w is not None and w != f.conn and self.servers[c].peer(w) is not None:
            return f"the channel's outputs are written by client {w} (one writer a channel)"
        return ""

    # ---- TCP -> simulator ------------------------------------------------------------------------------------------
    def _from_client(self, c: int, f: tcp.Frame) -> None:
        t0 = time.perf_counter()
        try:
            self._handle(c, f)
        finally:
            self._busy += time.perf_counter() - t0

    def _echo(self, c: int) -> None:
        """The newest input image again with debug/pong = the ping just received, sent to the channel's clients now."""
        lay, img, p, srv = self.router.layouts[c], self._last_in[c], self._ping[c], self.servers[c]
        if lay is None or img is None or p is None or not srv.clients or "debug/pong" not in lay[0]._by_path:
            return
        v = lay[0].flat(img)
        v[lay[0].index("debug/pong")] = p
        srv.send(lay[0].pack_flat(v), tcp.IO, 0)   # not counted as an image sent, and not in _sent_t (it has the old clock)
        self.echoes += 1

    def _handle(self, c: int, f: tcp.Frame) -> None:
        srv, spec = self.servers[c], self.router.specs[c]
        if f.type == tcp.IO:
            refused = self._refuse(c, f)
            if refused:
                self.stats["refused"] += 1
                self.chan[c]["refused"] += 1
                self._refuse_why[c] = f"client {f.conn} (node {f.node}): {refused}"
                k = self._refusals[(c, f.conn)] = self._refusals.get((c, f.conn), 0) + 1
                if k in (1, 10, 100) or k % 1000 == 0:  # told per connection, not every frame
                    self._say(f"{spec.name}: client {f.conn} (node {f.node}): output image refused: {refused}")
                    srv.send_to(f.conn, f"output image refused: {refused}".encode(), tcp.TEXT, latest=False)
                if k == 100 and refused.startswith("no matching LAYOUT_CHECK"):
                    # A client that writes on and on without a check on this connection believes its session is still good
                    # (a gateway restarted under it, a proxy kept its side): it will never check by itself. Dropping the
                    # connection makes it reconnect and start with the check.
                    p = srv.peer(f.conn)
                    if p is not None:
                        self._say(f"{spec.name}: client {f.conn} (node {f.node}) keeps writing without a layout check: "
                                  "connection dropped, it reconnects and checks")
                        p.close()
                return
            with self._lock:
                img = self.router.outputs(c, f.payload)
                lay, why = self.router.layouts[c], self.router.why
                if img is not None:  # sent under the lock: two clients' images reach the simulation in order
                    self._to_sim(img)
                    self._armed[c], self._writer[c] = True, f.conn
                    self._io_at[c] = (time.monotonic(), self.router._t)
            if img is None:
                self.stats["rejected"] += 1
                self.chan[c]["rejected"] += 1
                if self.stats["rejected"] in (1, 10, 100) or self.stats["rejected"] % 1000 == 0:
                    self._say(f"{spec.name}: client {f.conn} (node {f.node}): {why}")
                    srv.send_to(f.conn, why.encode(), tcp.TEXT, latest=False)
                return
            self.stats["images_out"] += 1
            self.chan[c]["out"] += 1
            self._last_out[c] = f.payload
            if self.ack_frames:
                srv.send_to(f.conn, b"\x01", tcp.ACK, latest=True)
                self.acks += 1
            now_a = time.perf_counter()    # the spacing of the writer's images as they reach the gateway: even, or in bursts
            if self._arr_at[c] is not None and now_a - self._arr_at[c] < 1.0:
                self._gapq[c].append((now_a - self._arr_at[c]) * 1e3)
            self._arr_at[c] = now_a
            if lay is not None and "debug/cycle_us" in lay[1]._by_path:   # the scan period the PLC measured, one per image
                self._cycq[c].append(lay[1].read(f.payload, "debug/cycle_us") / 1000.0)
            if lay is not None and "debug/ping" in lay[1]._by_path:   # echoed in the inputs' debug/pong: the PLC times the loop
                self._ping[c] = lay[1].read(f.payload, "debug/ping")
                if self.echo_now:
                    self._echo(c)
            if lay is not None and "debug/ping_seq" in lay[1]._by_path and "debug/ping_rtt_us" in lay[1]._by_path:
                seq = lay[1].read(f.payload, "debug/ping_seq")   # one measurement per new sequence number, not one per image
                if seq and seq != self._ping_seq[c]:
                    self._ping_seq[c] = seq
                    self._pingq[c].append(lay[1].read(f.payload, "debug/ping_rtt_us") / 1000.0)
            now = time.monotonic()
            self._out_wall[c] = now
            if lay is not None and "clock/ack_ns" in lay[1]._by_path:  # the round trip: the image it answers
                ack = lay[1].read(f.payload, "clock/ack_ns")
                q, took = self._sent_t[c], []
                with self._sent_lock:
                    sent = q.pop(ack, None)
                    while q and next(iter(q)) <= ack:   # the older ones: below
                        took.append(q.popitem(last=False)[1])
                if sent is not None:
                    self._rtt_ack[c].append((now - sent) * 1e3)
                    self._rtt[c].append((now - sent) * 1e3)
                # The client reads only the newest image each scan, so an output answers the one it names and every
                # older image too (the ones it skipped): each of them waited from its sending until now. Counting
                # every image, not only the named ones, is what an event in the simulation (at any moment) waits for;
                # the named ones alone are always the freshest and read low.
                self._rtt[c].extend((now - at) * 1e3 for at in took)
        elif f.type == tcp.LAYOUT_CHECK:
            (fi, si, fo, so), _ = tcp.read_check(f.payload, spec.endian)
            lay = self.router.layouts[c]
            if lay is None:
                srv.send_to(f.conn, f.payload[:16] + b"\x02", tcp.LAYOUT_CHECK, latest=False)  # 2: none yet
                return
            ins, outs = lay
            ok = (fi, si, fo, so) == (ins.fingerprint, ins.size, outs.fingerprint, outs.size)
            (self._checked[c].add if ok else self._checked[c].discard)(f.conn)
            self._check[c] = {"client": f.conn, "ok": ok, "at": round(time.time(), 1),
                              "sent": {"inputs": f"{fi:08X}/{si}", "outputs": f"{fo:08X}/{so}"},
                              "channel": {"inputs": f"{ins.fingerprint:08X}/{ins.size}", "outputs": f"{outs.fingerprint:08X}/{outs.size}"}}
            srv.send_to(f.conn, tcp.check_layouts(ins, outs, spec.endian, 1 if ok else 0), tcp.LAYOUT_CHECK, latest=False)
            self._say(f"{spec.name}: client {f.conn} (node {f.node}): layout check " + ("ok" if ok else
                      f"MISMATCH (its inputs {fi:08X}/{si} B, outputs {fo:08X}/{so} B; the channel's "
                      f"{ins.fingerprint:08X}/{ins.size} B, {outs.fingerprint:08X}/{outs.size} B)"))
        elif f.type == tcp.LAYOUT_JSON:
            lay = self.router.layouts[c]
            doc = {} if lay is None else {"name": spec.name, "inputs": lay[0].describe(), "outputs": lay[1].describe()}
            srv.send_to(f.conn, json.dumps(doc).encode(), tcp.LAYOUT_JSON, latest=False)
        elif f.type == tcp.HOLD:
            with self._lock:
                img = self.router.hold(c)
            srv.send_to(f.conn, img, tcp.HOLD, latest=False)

    # ---- simulator -> TCP --------------------------------------------------------------------------------------------
    def _layout(self, raw: bytes) -> None:
        desc = json.loads(raw)
        if desc == self.router.desc:
            return
        with self._lock:
            notes = self.router.set_layout(desc)
            self._unsent = None   # (an image of the old layout)
            for c, s in enumerate(self.router.specs):
                if s.inputs is None:   # the whole line's channel has the simulation's layout: its clients check theirs again
                    self._checked[c].clear()
                    self._armed[c], self._writer[c] = False, None
        r = self.router
        self._say(f"layout from the simulation: inputs {r.sim_in.size} B ({r.sim_in.fingerprint:08X}), "
                  f"outputs {r.sim_out.size} B ({r.sim_out.fingerprint:08X}), {len(desc['inputs']['devices']) - 1} devices")
        for n in notes:
            self._say("WARNING", n)

    def poll(self, timeout: float = 0.1) -> int:
        """Moves what the simulation sent: the newest image to each channel's clients. How many messages."""
        if self._unsent is not None:
            with self._lock:
                if self._unsent is not None:
                    self._to_sim(self._unsent)
        msgs = self._sim_r.drain()
        if not msgs:
            m = self._sim_r.receive(timeout)
            msgs = [m] if m is not None else []
        image = None
        for m in msgs:
            if m[:1] == LAYOUT_MSG:
                self._layout(m[1:])
            elif m[:1] == IMAGE_MSG:
                image = m[1:]
        if image is not None and self.router.sim_in is not None and len(image) == self.router.sim_in.size:
            t0 = time.perf_counter()
            with self._lock:
                imgs = self.router.inputs(image, {c: {"debug/pong": p} for c, p in enumerate(self._ping) if p is not None})
            now, t = time.monotonic(), self.router._t
            for c, (srv, img) in enumerate(zip(self.servers, imgs)):
                if img is not None:
                    self._last_in[c] = img
                if img is not None and srv.clients:
                    srv.send(img, tcp.IO, 0)
                    self.chan[c]["in"] += 1
                    if t is not None:
                        q = self._sent_t[c]
                        with self._sent_lock:
                            if q and t < next(reversed(q)):   # the simulation's clock went back (a restart): the old ones never come
                                q.clear()
                            q[t] = now
                            while len(q) > 4096:
                                q.popitem(last=False)
            self.stats["images_in"] += 1
            self._busy += time.perf_counter() - t0
        self._watch()
        return len(msgs)

    def run(self) -> None:
        for s, port in zip(self.router.specs, self.ports):
            lay = "the whole line" if s.inputs is None else (f"inputs {s.inputs.size} B ({s.inputs.fingerprint:08X}), "
                                                             f"outputs {s.outputs.size} B ({s.outputs.fingerprint:08X})")
            self._say(f"{s.name}: listening on {s.host}:{port}, {lay}")
        self._say("waiting for the simulation (the inner controller robotnode/fieldbus/inner.py (in robotnode line))")
        last, said = time.monotonic(), time.monotonic()
        while not self._stop:
            self.poll(0.1)
            if time.monotonic() - last >= 1.0:
                last = time.monotonic()
                r = self.report()
                if self.stats_out:
                    print("[stats] " + json.dumps(r, separators=(",", ":")), flush=True)
                if self._perf is not None:
                    self._perf_rows(r)
                if self.verbose and time.monotonic() - said >= 10.0:
                    said = time.monotonic()
                    for ch in r["channels"]:
                        rt = ch["rtt_ms"]
                        self._say(f"perf {ch['name']}: {ch['clients']} client(s), writer {ch['writer']}, in "
                                  f"{ch['in_hz']:.0f}/s, out {ch['out_hz']:.0f}/s, round trip "
                                  + (f"{rt['p50']:.1f} / {rt['p95']:.1f} / {rt['max']:.1f} ms (p50/p95/max)" if rt['n'] else "-")
                                  + f", dropped {ch['dropped']}, refused {ch['refused']}, rejected {ch['rejected']}, "
                                  f"watchdog trips {ch['watchdog']}, safe on a disconnect {ch['left']}; the simulation "
                                  f"{r['sim_hz']:.0f} images/s")

    stats_out = False  # print report() as "[stats] {json}" every second
    _perf = None  # (the file, its csv writer): --perf-log

    def perf_log(self, path: Path) -> None:
        """Append report() to a CSV file, a row a channel a second."""
        path.parent.mkdir(parents=True, exist_ok=True)
        new = not path.exists() or path.stat().st_size == 0
        f = path.open("a", newline="")
        w = csv.writer(f)
        if new:
            w.writerow(["time", "uptime_s", "sim_t_s", "sim_hz", "channel", "port", "clients", "writer", "in_hz",
                        "out_hz", "rtt_p50_ms", "rtt_p95_ms", "rtt_max_ms", "rtt_n", "out_age_ms", "dropped", "refused",
                        "rejected", "watchdog", "left"])
        self._perf = (f, w)
        self._say(f"performance log: {path}")

    def _perf_rows(self, r: dict) -> None:
        f, w = self._perf
        stamp = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(r["time"]))
        for ch in r["channels"]:
            rt = ch["rtt_ms"]
            w.writerow([stamp, r["uptime_s"], r["sim_t_s"], r["sim_hz"], ch["name"], ch["port"], ch["clients"],
                        ch["writer"], ch["in_hz"], ch["out_hz"], rt["p50"], rt["p95"], rt["max"], rt["n"],
                        ch["out_age_ms"], ch["dropped"], ch["refused"], ch["rejected"], ch["watchdog"], ch["left"]])
        f.flush()

    IO_FIELDS = 400   # most fields of one side that report() carries (a channel of the whole line has thousands)

    def _layout_info(self, c: int) -> dict | None:
        """Channel c's two images: bytes, fields and fingerprint (what a PLC's LAYOUT_CHECK carries)."""
        lay = self.router.layouts[c]
        if lay is None:
            return None
        return {side: {"bytes": x.size, "fields": len(x.fields), "fingerprint": f"{x.fingerprint:08X}"}
                for side, x in zip(("inputs", "outputs"), lay)}

    def _io_values(self, c: int) -> dict | None:
        """Channel c's newest input image (what its clients read) and output image (what its writer wrote), decoded:
        {"inputs": {path: value}, "outputs": {path: value}} (the first IO_FIELDS of each side)."""
        lay = self.router.layouts[c]
        if lay is None:
            return None
        out = {}
        for side, x, img in (("inputs", lay[0], self._last_in[c]), ("outputs", lay[1], self._last_out[c])):
            try:
                vals = x.flat(img) if img is not None and len(img) == x.size else None
            except Exception:  # noqa: BLE001  (a bad image: the side is left out, not the report)
                vals = None
            out[side] = None if vals is None else {f.path: (round(v, 4) if isinstance(v, float) else v)
                                                   for f, v in list(zip(x.fields, vals))[: self.IO_FIELDS]}
        return out

    def report(self) -> dict:
        """The performance since the last report (rates a second) and since the start (counts)."""
        now = time.monotonic()
        dt = max(now - self._win["t"], 1e-6)
        sim = self.stats["images_in"]
        busy, self._busy = self._busy, 0.0
        out = {"time": round(time.time(), 3), "uptime_s": round(time.time() - self._started, 1),
               "busy_pct": round(100.0 * busy / dt, 1),   # the share of the time spent handling frames: the gateway's load
               "sim_t_s": None if self.router._t is None else round(self.router._t * 1e-9, 3),
               "sim_hz": round((sim - self._win["sim"]) / dt, 1), "layout": self.router.sim_in is not None,
               "channels": []}
        for c, (spec, srv) in enumerate(zip(self.router.specs, self.servers)):
            k, w = self.chan[c], self._win["chan"][c]
            rtt, self._rtt[c] = sorted(self._rtt[c]), []
            rtta, self._rtt_ack[c] = sorted(self._rtt_ack[c]), []
            pq, self._pingq[c] = sorted(self._pingq[c]), []
            gq, self._gapq[c] = sorted(self._gapq[c]), []
            cq, self._cycq[c] = sorted(self._cycq[c]), []
            qc = (lambda p: round(cq[min(len(cq) - 1, int(p * len(cq)))], 2)) if cq else (lambda p: None)
            qg = (lambda p: round(gq[min(len(gq) - 1, int(p * len(gq)))], 2)) if gq else (lambda p: None)
            qp = (lambda p: round(pq[min(len(pq) - 1, int(p * len(pq)))], 2)) if pq else (lambda p: None)
            q = (lambda p: round(rtt[min(len(rtt) - 1, int(p * len(rtt)))], 2)) if rtt else (lambda p: None)
            qa = (lambda p: round(rtta[min(len(rtta) - 1, int(p * len(rtta)))], 2)) if rtta else (lambda p: None)
            peers = []
            for conn in srv.clients:
                pr = srv.peer(conn)
                if pr is not None:
                    peers.append({"id": conn, "address": f"{pr.address[0]}:{pr.address[1]}" if pr.address else "?",
                                  "sent": pr.sent, "received": pr.received, "dropped": pr.dropped,
                                  "reads": pr.reads, "multi": pr.multi,
                                  "checked": conn in self._checked[c], "writer": conn == self._writer[c]})
            writer = self._writer[c] if self._writer[c] in srv.clients else None
            out["channels"].append({
                "name": spec.name, "port": self.ports[c], "clients": len(peers), "writer": writer,
                "armed": self._armed[c], "in_hz": round((k["in"] - w["in"]) / dt, 1),
                "out_hz": round((k["out"] - w["out"]) / dt, 1),
                "rtt_ms": {"p50": q(0.5), "p95": q(0.95), "max": round(rtt[-1], 2) if rtt else None, "n": len(rtt)},
                "refuse_why": self._refuse_why[c],
                "ack_frames": {"on": self.ack_frames, "sent": self.acks},
                # the PLC's own scan period (debug/cycle_us, start to start, on its clock) over the window's images
                "cycle_ms": {"min": qc(0.0), "p50": qc(0.5), "p95": qc(0.95), "max": round(cq[-1], 2) if cq else None, "n": len(cq)},
                # the spacing of the writer's output images at the gateway (ms): the PLC's TCP module sends evenly, or in
                # bursts (short = the share of gaps under a quarter of the median: images arriving back to back)
                "arrive_ms": {"min": qg(0.0), "p50": qg(0.5), "p95": qg(0.95), "max": round(gq[-1], 2) if gq else None,
                              "n": len(gq),
                              "short": round(sum(1 for g in gq if g < 0.25 * gq[len(gq) // 2]) / len(gq), 3) if gq else None},
                "ping_ms": {"echo_now": self.echo_now, "echoes": self.echoes, "min": qp(0.0), "p50": qp(0.5), "p95": qp(0.95), "max": round(pq[-1], 2) if pq else None, "n": len(pq)},
                "rtt_ack_ms": {"p50": qa(0.5), "p95": qa(0.95), "max": round(rtta[-1], 2) if rtta else None, "n": len(rtta)},
                "out_age_ms": round((now - self._out_wall[c]) * 1e3, 1) if self._out_wall[c] else None,
                "dropped": sum(x["dropped"] for x in peers), "refused": k["refused"], "rejected": k["rejected"],
                "watchdog": k["watchdog"], "left": k["left"], "peers": peers,
                "layout": self._layout_info(c), "io": self._io_values(c), "check": self._check[c]})
        self._win = {"t": now, "sim": sim, "chan": [dict(x) for x in self.chan]}
        self.last_report = out
        return out

    def close(self) -> None:
        self._stop = True
        if self._perf is not None:
            self._perf[0].close()
            self._perf = None
        for srv in self.servers:
            srv.close()
        self._sim_r.close()
        self._sim_w.close()


def _project_file(arg: str | None) -> Path | None:
    if not arg:
        return None
    return Path(arg).expanduser()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("project", nargs="?", help="the project file (robotnode/project.py): its line's speeds, its "
                                               "fieldbus: config; a relative --config is beside it")
    ap.add_argument("--line", default="line", help="the line's name (its topics: <ns>_<line>_fieldbus_*)")
    ap.add_argument("--config", help="the channels (robotnode/fieldbus/tcp.py: the format); without one, the whole line "
                                     "on --port")
    ap.add_argument("--host", default="127.0.0.1", help="without --config: the address to listen on (0.0.0.0: every "
                                                        "interface)")
    ap.add_argument("--port", type=int, default=5001, help="without --config: the port")
    ap.add_argument("--write-config", metavar="FILE", help="write a config with one channel of the project's whole "
                                                           "line, and exit")
    ap.add_argument("--stats", action="store_true", help="print the performance every second as '[stats] {json}' "
                                                         "(the studio's TCP indicator)")
    ap.add_argument("--echo-ping", action="store_true", help="answer the PLC's debug/ping at once in an extra input image "
                                                             "(a measuring aid; also ROBOTNODE_ECHO_PING=1)")
    ap.add_argument("--ack-frames", action="store_true", help="answer every accepted output image with a 1-byte ACK frame "
                                                              "(frees a PLC's Nagle-held next frame; also ROBOTNODE_ACK_FRAMES=1)")
    ap.add_argument("--no-echo-ping", action="store_true", help="force the immediate echo off (ROBOTNODE_ECHO_PING=1 in the "
                                                                "environment would turn it on)")
    ap.add_argument("--perf-log", metavar="CSV", help="append the performance to this CSV file, a row a channel a second")
    a = ap.parse_args(argv)
    proj = _project_file(a.project)

    def beside(name: str) -> Path:
        p = Path(name).expanduser()
        return p if p.is_absolute() or proj is None else proj.parent / p

    project = None
    if proj is not None and proj.exists():
        from robotnode.fieldbus import load

        project = load(proj)
    if a.write_config:
        from robotnode.fieldbus.devices import channel_of_project, config_text

        if project is None:
            ap.error("--write-config needs the project")
        out = beside(a.write_config)
        if out.exists():
            ap.error(f"{out} exists")
        out.write_text(config_text(channel_of_project(project), a.port, host=a.host))
        print(f"wrote {out}")
        return 0
    cfg = a.config or (project.fieldbus().get("config") if project is not None else None)
    specs = tcp.channels(beside(cfg)) if cfg else [ChannelSpec("line", a.port, None, None, host=a.host)]
    speeds = None
    if project is not None:
        from robotnode.fieldbus.devices import project_speeds

        speeds = project_speeds(project)
    try:
        g = Gateway(specs, speeds, line=a.line, echo_now=False if a.no_echo_ping else (True if a.echo_ping else None),
                ack_frames=True if a.ack_frames else None)
    except OSError as e:
        busy = ", ".join(f"{s.name} {s.host}:{s.port}" for s in specs)
        print(f"[fieldbus] cannot listen ({busy}): {e}", file=sys.stderr, flush=True)
        return 2
    g.stats_out = a.stats
    if a.perf_log:
        g.perf_log(beside(a.perf_log))
    import signal

    def _term(*_):  # stopped (the studio's ■): as Ctrl-C, the ports closed
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _term)
    try:
        g.run()
    except KeyboardInterrupt:
        pass
    finally:
        g.close()
        print("[fieldbus] stopped", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
