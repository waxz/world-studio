"""A demo TCP client of the fieldbus gateway: it drives a channel's conveyors through a cycle (run, faster, stop,
reverse, stop) over and over, as a PLC would over the wire, and says what the line answers. A task the studio runs
and stops (worldstudio: the project's nodes:), or by hand:

    python -m robotnode.fieldbus.demo_client examples/two_arm_cell --channel demo
    python -m robotnode.fieldbus.demo_client --config cell_fieldbus.yaml --channel demo --speed 0.3 --phase 5

What it does on the wire (robotnode/fieldbus/tcp.py): LAYOUT_CHECK (its layouts from the config: they must match the
gateway's), HOLD (the outputs that keep the line as it is: its first image changes nothing), then an output image
every cycle (--hz) with the inputs' clock copied back (the gateway's round trip). The channel's Conveyor outputs get
run and speed by the phase; its Source outputs are on while the belts run forward. Every second a line for people and
"[stats] {json}" (the studio shows it): the phase, its cycle rate, the input images a second, each conveyor's
feedback, the time from a new set point to the feedback that shows it.

Stopped (SIGTERM, Ctrl-C): it stops the conveyors and the sources, then disconnects (the gateway's watchdog would stop
them anyway: devices.safe).
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

from robotnode.fieldbus import tcp


def phases(speed: float) -> list[tuple[str, bool, float, bool]]:
    """(name, run, speed, sources on) in order, repeated."""
    return [("run", True, speed, True), ("faster", True, 2 * speed, True), ("stop", False, speed, False),
            ("reverse", True, -speed, False), ("stop", False, speed, False)]


class Demo:
    def __init__(self, chan: tcp.ChannelSpec, speed: float = 0.5, phase_s: float = 4.0, hz: float = 50.0,
                 cycles: int = 0, say=print):
        self.chan, self.ins, self.outs = chan, chan.inputs, chan.outputs
        self.plan = phases(speed)
        self.phase_s, self.period, self.cycles = phase_s, 1.0 / hz, cycles
        self.say = say
        self.belts = [d for d, kind, _ in self.outs.devices if kind == "Conveyor"]
        self.sources = [d for d, kind, _ in self.outs.devices if kind == "Source"]
        if not self.belts:
            raise SystemExit(f"channel {chan.name}: no Conveyor in its outputs: nothing for the demo to drive")
        self.fb = {d for d, kind, _ in self.ins.devices if kind == "Conveyor"}
        self.eyes = [d for d, kind, _ in self.ins.devices if kind == "PhotoEye"]
        self.out_paths = {f.path for f in self.outs.fields}
        self.stop = False
        self.k = -1  # the phase's index
        self.outputs: dict | None = None
        self.inputs: dict | None = None
        self.check = None
        self.n = {"cycles": 0, "images": 0, "texts": 0}
        self.latency_ms: float | None = None
        self._set_at: float | None = None

    # ---- the phase's outputs ----------------------------------------------------------------------------------------
    def apply(self, k: int) -> None:
        name, run, speed, src = self.plan[k % len(self.plan)]
        for d in self.belts:
            self.outputs.setdefault(d, {}).update(run=run, speed=speed)
        for d in self.sources:
            self.outputs.setdefault(d, {})["on"] = src
        self._set_at, self._target = time.monotonic(), (speed if run else 0.0)
        self.say(f"phase {name}: run {int(run)}, speed {speed:+.2f} m/s" + (f", sources {'on' if src else 'off'}"
                                                                         if self.sources else ""))

    def _feedback_seen(self) -> None:
        """The new set point's time to the feedback that shows it (speed_set; a stop: speed_set 0)."""
        if self._set_at is None or not self.inputs:
            return
        d = next((b for b in self.belts if b in self.fb), None)
        if d is None or "speed_set" not in self.inputs.get(d, {}):
            return
        if abs(self.inputs[d]["speed_set"] - self._target) < 1e-4:
            self.latency_ms = (time.monotonic() - self._set_at) * 1e3
            self._set_at = None

    def report(self, hz: float, images_hz: float) -> dict:
        name = self.plan[self.k % len(self.plan)][0] if self.k >= 0 else "connecting"
        belts = {d: {k: (round(v, 3) if isinstance(v, float) else v) for k, v in (self.inputs or {}).get(d, {}).items()}
                 for d in self.belts if d in self.fb}
        eyes = {d: (self.inputs or {}).get(d, {}).get("count") for d in self.eyes}
        return {"phase": name, "cycle_hz": round(hz, 1), "images_hz": round(images_hz, 1), "check": self.check,
                "latency_ms": None if self.latency_ms is None else round(self.latency_ms, 1), "belts": belts,
                "eyes": eyes}

    # ---- the loop ---------------------------------------------------------------------------------------------------
    def run(self) -> dict:
        ch, node, endian = self.chan, self.chan.node, self.chan.endian
        cli = tcp.TcpClient(ch.host, ch.port, endian=endian)
        self.say(f"channel {ch.name} on {ch.host}:{ch.port} (node {node}): conveyors {', '.join(self.belts)}"
                 + (f", sources {', '.join(self.sources)}" if self.sources else "") + f"; a phase every {self.phase_s:g} s")
        connects, asked, held = 0, 0.0, 0.0
        phase_at = None
        last, last_n = time.monotonic(), dict(self.n)
        nxt = time.monotonic()
        try:
            while not self.stop:
                now = time.monotonic()
                if cli.connected and (cli.connects != connects or (self.check in (None, 2) and now - asked > 1.0)):
                    if cli.connects != connects:
                        self.say(f"connected (connection {cli.connects})")
                        self.outputs, phase_at = None, None
                    connects, asked = cli.connects, now
                    cli.send(tcp.check_payload(ch, endian), tcp.LAYOUT_CHECK, node, latest=False)
                f = cli.recv(max(0.0, nxt - time.monotonic()))
                while f is not None:
                    if f.type == tcp.IO and len(f.payload) == self.ins.size:
                        self.inputs = self.ins.unpack(f.payload)
                        self.n["images"] += 1
                        self._feedback_seen()
                    elif f.type == tcp.LAYOUT_CHECK:
                        vals, verdict = tcp.read_check(f.payload, endian)
                        if verdict != self.check:
                            self.say("layout check: " + ("ok" if verdict == 1 else "the gateway has no layout yet"
                                     if verdict == 2 else f"MISMATCH (the gateway's inputs {vals[0]:08X}/{vals[1]} B, "
                                     f"outputs {vals[2]:08X}/{vals[3]} B): the config differs from the gateway's"))
                        self.check = verdict
                    elif f.type == tcp.HOLD and len(f.payload) == self.outs.size and self.outputs is None:
                        self.outputs = self.outs.unpack(f.payload)
                    elif f.type == tcp.TEXT:
                        self.n["texts"] += 1
                        self.say("gateway:", f.payload.decode(errors="replace"))
                    f = cli.recv(0.0)
                if time.monotonic() < nxt:
                    continue
                nxt += self.period
                if nxt < time.monotonic():
                    nxt = time.monotonic() + self.period
                if self.check == 1 and self.inputs is not None:
                    if self.outputs is None:  # the line as it is now, first
                        if time.monotonic() - held > 0.5:
                            held = time.monotonic()
                            cli.send(b"", tcp.HOLD, node, latest=False)
                    else:
                        if phase_at is None or time.monotonic() - phase_at >= self.phase_s:
                            phase_at = time.monotonic()
                            self.k += 1
                            if self.cycles and self.k >= self.cycles * len(self.plan):
                                break
                            self.apply(self.k)
                        self._send(cli)
                if time.monotonic() - last >= 1.0:
                    dt = time.monotonic() - last
                    r = self.report((self.n["cycles"] - last_n["cycles"]) / dt, (self.n["images"] - last_n["images"]) / dt)
                    last, last_n = time.monotonic(), dict(self.n)
                    b = "; ".join(f"{d} {'run' if v.get('running') else 'stop'} {v.get('speed', 0):+.2f} m/s"
                                  for d, v in r["belts"].items())
                    e = "; ".join(f"{d} {c}" for d, c in r["eyes"].items())
                    self.say(f"[{r['phase']}] {b}" + (f" · {e}" if e else "") + f" · {r['cycle_hz']:.0f} cycles/s, "
                             f"{r['images_hz']:.0f} images/s" + ("" if r["latency_ms"] is None else
                                                                  f", set point -> feedback {r['latency_ms']:.0f} ms"))
                    print("[stats] " + json.dumps(r, separators=(",", ":")), flush=True)
        finally:
            if self.outputs is not None and cli.connected and self.check == 1:  # the belts stopped before leaving
                for d in self.belts:
                    self.outputs[d]["run"] = False
                for d in self.sources:
                    self.outputs[d]["on"] = False
                for _ in range(5):
                    self._send(cli)
                    time.sleep(0.04)
                self.say("stopped: the conveyors and sources off, disconnecting")
            cli.close()
        return self.n

    def _send(self, cli) -> None:
        if self.inputs is not None and "clock" in self.inputs:
            clk = self.outputs.setdefault("clock", {})
            if "clock/ack_ns" in self.out_paths:
                clk["ack_ns"] = self.inputs["clock"].get("t_ns", 0)
            if "clock/scan" in self.out_paths:
                clk["scan"] = self.inputs["clock"].get("scan", 0)
        cli.send(self.outs.pack(self.outputs), tcp.IO, self.chan.node)
        self.n["cycles"] += 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("project", nargs="?", help="the project (a folder or its file): its line's fieldbus config, and "
                                               "where a relative --config is")
    ap.add_argument("--config", help="the channels' config (default: the project's line: fieldbus: config)")
    ap.add_argument("--channel", help="the channel to drive (its name; the only one if omitted)")
    ap.add_argument("--speed", type=float, default=0.5, help="m/s: the run phase's (faster: twice; reverse: minus)")
    ap.add_argument("--phase", type=float, default=4.0, help="s a phase")
    ap.add_argument("--hz", type=float, default=50.0, help="output images a second (the PLC's cycle)")
    ap.add_argument("--cycles", type=int, default=0, help="this many rounds of the phases, then stop (0: run on)")
    a = ap.parse_args(argv)
    base, cfg = None, a.config
    if a.project:
        from robotnode.project import load_project, project_file

        pf = project_file(a.project)
        base = pf.parent
        if cfg is None:
            cfg = ((load_project(pf).line or {}).get("fieldbus") or {}).get("config")
    if not cfg:
        ap.error("no config: --config, or a project whose line has fieldbus: config:")
    p = Path(cfg).expanduser()
    p = p if p.is_absolute() or base is None else base / p
    demo = Demo(tcp.channel(p, a.channel), a.speed, a.phase, a.hz, a.cycles,
                say=lambda *x: print("[demo]", *x, flush=True))

    def _term(*_):
        demo.stop = True

    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGINT, _term)
    demo.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
