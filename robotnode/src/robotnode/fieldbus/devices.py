"""Each kind of device on the fieldbus: its feedback (simulator -> PLC) and its commands (PLC -> simulator), as
fields of a raw image (robotnode/fieldbus/tcp.py: Layout), and how they map to the simulation (a unit's state, io.command).
plc_simulator's device_kinds.py, for robot_studio's equipment.

A channel is a set of devices and its two images:
  inputs  (to the PLC):   every device's feedback block, then "clock" (simulated time, scan count)
  outputs (from the PLC): every device's command block, then "clock" (the inputs' time it answers: the PLC copies
                          it back, so the simulator sees the round trip)
Devices go kind by kind in KINDS' order (the wire order), each kind's in natural id order, so the simulator and the
PLC compute the same layout from the same project (channel_of_project, channel_of_states) and check its fingerprint.

Commands act when they change (the first image applies them all): a PLC writes its whole output image every cycle,
the simulator does what changed, like a drive taking a new set point. A pulse (empty, refill) acts on its rising edge.

The "robot" kind is a robot cell's own channel (a robot program as a TCP server, a PLC its client): FANUC UOP style
start/hold/fault reset, a program number and a target pose in; status, joints and the tool out.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import Callable

from robotnode.fieldbus.tcp import Layout, Spec

CONVEYOR_KINDS = ("belt", "roller", "curved_belt", "curved_roller", "polygon_belt")


@dataclass(frozen=True)
class Kind:
    name: str                       # the PLC STRUCTs: <name>_Feedback, <name>_Command
    kinds: tuple                    # the simulator's kinds it covers
    feedback: Callable[[dict], list[Spec]]   # instance info -> fields (sizes of arrays: beams, rows)
    commands: Callable[[dict], list[Spec]]
    doc: str = ""
    fields: dict = field(default_factory=dict)   # field name -> what it is (the web UI's Fieldbus tab shows it)


def _conveyor_fb(_):
    return [Spec("BIT", "running"), Spec("BIT", "moving"), Spec("REAL", "speed"), Spec("REAL", "speed_set")]


def _conveyor_cmd(_):
    return [Spec("BIT", "run"), Spec("REAL", "speed")]


KINDS: dict[str, Kind] = {}


def register(k: Kind) -> Kind:
    KINDS[k.name] = k
    return k


_CONVEYOR_FIELDS = {"running": "it is told to run", "moving": "its belt or rollers turn", "speed": "m/s: its speed "
                    "(feedback: actual; command: the set point, negative reverses)", "speed_set": "m/s: its set point",
                    "run": "run it (at speed)"}
register(Kind("Conveyor", CONVEYOR_KINDS, _conveyor_fb, _conveyor_cmd,
              "a belt or roller conveyor: run and its speed (m/s) set point; its actual speed back", _CONVEYOR_FIELDS))
register(Kind("Diverter", ("diverter",),
              lambda _: _conveyor_fb(_) + [Spec("BIT", "pushed"), Spec("BIT", "home"), Spec("REAL", "stroke")],
              lambda _: _conveyor_cmd(_) + [Spec("BIT", "push")],
              "a belt with a paddle pusher: push sweeps it across (stroke 0 home .. 1 across)",
              {**_CONVEYOR_FIELDS, "pushed": "the paddle is across", "home": "the paddle is home",
               "stroke": "0 home .. 1 across", "push": "sweep the paddle across (back when off)"}))
def _machine_fb(i):
    n = lambda a: a["joints"] if a["joints"] > 1 else None  # noqa: E731
    return ((_conveyor_fb(i) if i.get("carries") else [])
            + [s for a in i["actuators"] for s in (*[Spec("BIT", f"{a['name']}_at_{p}") for p in a["positions"]],
                                                   Spec("REAL", f"{a['name']}_value", n(a)))])


def _machine_cmd(i):
    return ((_conveyor_cmd(i) if i.get("carries") else [])
            + [Spec("BIT", a["name"]) if len(a["positions"]) == 2 else
               Spec("REAL", a["name"], a["joints"] if a["joints"] > 1 else None) for a in i["actuators"]])


register(Kind("Machine", ("machine",), _machine_fb, _machine_cmd,
              "a machine from files (its URDF and asset.yaml): each actuator by its name: a bit for one of two positions "
              "(off the first, on the second), else the position to go to (m, deg), one per joint; back: where it is "
              "(<name>_value) and a bit a position it is at (<name>_at_<position>)", _CONVEYOR_FIELDS))
register(Kind("Elevator", ("elevator",),
              lambda _: _conveyor_fb(_) + [Spec("BIT", "at_level"), Spec("REAL", "level"), Spec("WORD", "level_set"),
                                           Spec("WORD", "on_deck")],
              lambda _: _conveyor_cmd(_) + [Spec("WORD", "level")],
              "a lift with a belt deck: the level to go to (0 the bottom)",
              {**_CONVEYOR_FIELDS, "at_level": "the deck is at its set level", "level": "the deck's level (feedback: "
               "where it is, fractional; command: where to go, 0 the bottom)", "level_set": "the level it goes to",
               "on_deck": "parcels on the deck"}))
register(Kind("WheelSorter", ("wheel_sorter",),
              lambda i: [Spec("BIT", "running"), Spec("REAL", "wheel_speed"), Spec("REAL", "steer", i["rows"]),
                         Spec("REAL", "steer_set", i["rows"])],
              lambda i: [Spec("BIT", "run"), Spec("REAL", "wheel_speed"), Spec("REAL", "steer", i["rows"])],
              "pop-up steerable wheels: a steer angle (deg, -60..60) per row",
              {"running": "its wheels are told to run", "run": "run its wheels", "wheel_speed": "m/s at the wheels' rim",
               "steer": "deg per row, -60..60 (feedback: actual; command: set point)", "steer_set": "deg per row: set point"}))
register(Kind("Source", ("source",),
              lambda _: [Spec("BIT", "on"), Spec("BIT", "blocked"), Spec("DWORD", "spawned"), Spec("WORD", "active")],
              lambda _: [Spec("BIT", "on")],
              "parcels in: on releases them",
              {"on": "it releases parcels", "blocked": "the next parcel waits: no room", "spawned": "parcels released",
               "active": "its parcels on the line now"}))
register(Kind("Pallet", ("pallet",),
              lambda _: [Spec("BIT", "on"), Spec("BIT", "empty"), Spec("WORD", "on_pallet"), Spec("DWORD", "picked")],
              lambda _: [Spec("BIT", "on"), Spec("BIT", "refill")],
              "a loaded pallet: refill (a rising edge) replaces an empty one",
              {"on": "it has boxes to take", "empty": "no box left", "on_pallet": "boxes left", "picked": "boxes taken",
               "refill": "a rising edge: a new loaded pallet"}))
register(Kind("Chute", ("chute",),
              lambda _: [Spec("BIT", "full"), Spec("BIT", "stack_full"), Spec("DWORD", "count"), Spec("WORD", "inside"),
                         Spec("WORD", "stacked")],
              lambda _: [Spec("BIT", "empty")],
              "parcels out: empty (a rising edge) takes them (and a stacking chute's pallet) away",
              {"full": "it holds as many as it takes", "stack_full": "its pallet stack is full", "count": "parcels in, "
               "all told", "inside": "parcels in it now", "stacked": "parcels on its pallet",
               "empty": "a rising edge: take them away"}))
_SENSOR_FIELDS = {"blocked": "a parcel is in the beam (a banner: in any beam)",
                  "count": "parcels that passed (each blocking counts one; Reset count in the studio)"}
register(Kind("PhotoEye", ("ir_sensor",),
              lambda _: [Spec("BIT", "blocked"), Spec("DWORD", "count")], lambda _: [],
              "an IR photo eye: one beam across the conveyor", _SENSOR_FIELDS))
register(Kind("LaserBanner", ("laser_banner",),
              lambda i: [Spec("BIT", "blocked"), Spec("BIT", "beam", i["beams"]), Spec("DWORD", "count")]
              + ([Spec("REAL", "width"), Spec("REAL", "length"), Spec("DWORD", "measured")] if i.get("top") else []),
              lambda _: [],
              "a light curtain (16, 24 or 32 beams): each beam; hung over the conveyor it measures each parcel",
              {**_SENSOR_FIELDS, "beam": "each beam: blocked", "width": "m: the last parcel's width",
               "length": "m: the last parcel's length", "measured": "parcels measured"}))
register(Kind("ControlPanel", ("control_panel",),
              lambda i: [Spec("BIT", b) for b in i.get("buttons", [])],
              lambda i: [Spec("BIT", n) for n in i.get("leds", [])],
              "an operator's panel: its push buttons in (pressed), its lamps out (lit); their names and number are the "
              "panel's own (its buttons and leds)"))
register(Kind("Robot", ("robot",),
              lambda i: [Spec("BIT", n) for n in ("ready", "busy", "holding", "in_position", "at_home", "fault",
                                                  "connected")]
              + [Spec("DWORD", "task_done"), Spec("DWORD", "cycles"), Spec("WORD", "fault_code"),
                 Spec("REAL", "joints", i.get("joints", 6)), Spec("REAL", "tcp", 4)],
              lambda _: [Spec("BIT", n) for n in ("enable", "start", "hold", "fault_reset", "grip")]
              + [Spec("BYTE", "program"), Spec("BYTE", "speed_override"), Spec("DWORD", "task"),
                 Spec("REAL", "target", 4)],
              "a robot cell: program (1 pick, 2 place, 3 home) and target x, y, z, yaw (m, deg) start task; "
              "task_done is the last finished task; tcp x, y, z, yaw"))
CLOCK_FIELDS = {"t_ns": "simulated time, ns (it goes back when the simulation restarts)",
                "scan": "the scan count (inputs); copied back (outputs) for the round trip",
                "ack_ns": "the inputs' t_ns copied back: the simulator logs the round trip"}
DEBUG = "debug"   # a device of the PLC's own: no counterpart in the simulation (the gateway keeps what the PLC writes)
DEBUG_FIELDS = {"cycle_us": "us: the PLC program's cycle time (its scan period: gw.ScanPeriod.Last / 1000)",
                "cycle_max_us": "us: the longest cycle since the PLC started", "exchange_us": "us: the PLC's own round trip "
                "(an output image sent -> the next input image back: gw.LoopLatency.Last / 1000)", "cycles": "the program's cycle "
                "counter", "state": "the fieldbus client's state (FieldbusState)", "fault": "the fieldbus client's fault "
                "(FieldbusFault)", "dbg0": "free for the program", "dbg1": "free for the program", "dbg2": "free for the program",
                "dbg3": "free for the program",
                "ping": "the ping index: the program counts it up each scan; the gateway echoes the newest it has seen in the "
                "inputs' debug/pong (the PLC times that: ping_rtt_us)",
                "ping_rtt_us": "us: the ping-pong time the program measured on its own clock: the newest ping index whose echo (pong) "
                "came back this scan: sent -> echo read",
                "ping_rtt_max_us": "us: the same for the oldest index whose echo is read only now (indexes between two reads were not "
                "the newest echo of any image the program read): their wait to be read, longer than the newest's",
                "ping_skipped": "ping indexes whose echo was never the newest the program read (a count since the start)",
                "ping_seq": "the ping index ping_rtt_us was measured for (a new value = a new measurement)",
                "send_us": "us: the TCP send job of the last output frame, started -> reported done (as seen at a scan: a whole number "
                "of calls at the least); the time the CPU's send takes",
                "send_max_us": "us: the longest send_us since the program started",
                "rx_wait_scans": "scans from the TCP receive job being started again (in the scan that took data) to its next data: "
                "1 = data comes at the next scan; 2 or more = it is handed over late",
                "rx_late_hits": "times a receive call at the END of the scan (after the program) found data that arrived during the scan: "
                "0 = the CPU hands received data over only at the scan's start; more than 0 = as it arrives",
                "real0": "free for the program (REAL)", "real1": "free for the program (REAL)"}
DEBUG_OUT = [Spec("DWORD", n) if not n.startswith("real") else Spec("REAL", n) for n in DEBUG_FIELDS]
DEBUG_IN_FIELDS = {"pong": "the newest ping index the gateway has seen in this channel's outputs (debug/ping), echoed back in every "
                           "input image: with the PLC's own clock it times the loop PLC -> gateway -> PLC"}
DEBUG_IN = [Spec("DWORD", n) for n in DEBUG_IN_FIELDS]
CLOCK_IN = [Spec("LWORD", "t_ns"), Spec("DWORD", "scan")]
CLOCK_OUT = [Spec("LWORD", "ack_ns"), Spec("DWORD", "scan")]

_BY_SIM = {k: kind for kind in KINDS.values() for k in kind.kinds}


def kind_of(sim_kind: str) -> Kind | None:
    return _BY_SIM.get(sim_kind)


def _natural(s: str):
    return [int(x) if x.isdigit() else x for x in re.split(r"(\d+)", s)]


@dataclass
class Channel:
    """A channel's devices [(id, Kind, instance info)] and its two layouts."""
    devices: list[tuple[str, Kind, dict]]
    endian: str = "LE"
    inputs: Layout = field(init=False)
    outputs: Layout = field(init=False)

    def __post_init__(self):
        order = {name: i for i, name in enumerate(KINDS)}
        self.devices = sorted(self.devices, key=lambda d: (order[d[1].name], _natural(d[0])))
        self.inputs = Layout([(d, k.name, k.feedback(i)) for d, k, i in self.devices] + [("clock", "Clock", CLOCK_IN)],
                             self.endian)
        self.outputs = Layout([(d, k.name, k.commands(i)) for d, k, i in self.devices if k.commands(i)]
                              + [("clock", "Clock", CLOCK_OUT)], self.endian)

    def check(self) -> dict:
        """What LAYOUT_CHECK carries."""
        return {"inputs": [self.inputs.fingerprint, self.inputs.size], "outputs": [self.outputs.fingerprint, self.outputs.size]}


def machine_info(model: dict) -> dict:
    """What a machine's fields are made from (assets/model.py's model)."""
    return {"carries": bool(model["surfaces"]),
            "actuators": [{"name": a["name"], "positions": list(a["positions"]), "joints": len(a["joints"])} for a in model["actuators"]]}


def channel_of_project(project, endian: str = "LE") -> Channel:
    """The line's channel from the project file (what a PLC program computes; robotnode/fieldbus/plc_mock.py)."""
    from robotnode.assets.shapes import panel_items, sensor_beams

    devices = []
    for e in project.elements:
        k = kind_of(getattr(e, "kind", "")) if getattr(e, "type", "") == "generator" else None
        if k is None or k.name == "Robot":
            continue
        p = e.resolved()
        info = {}
        if e.kind == "machine":
            info = machine_info(e.model)
        if e.kind == "wheel_sorter":
            info["rows"] = max(1, int(p["rows"]))
        if e.kind == "laser_banner":
            info["beams"] = len(e.beams) if getattr(e, "beams", None) is not None else len(sensor_beams(e.kind, p))
            info["top"] = e.kind == "laser_banner" and p.get("mount") == "top"
        if e.kind == "control_panel":
            info["buttons"] = [n for n, _c in panel_items(p["buttons"])]
            info["leds"] = [n for n, _c in panel_items(p["leds"], "lamp")]
        devices.append((e.id, k, info))
    return Channel(devices, endian)


def channel_of_states(states: dict[str, dict], endian: str = "LE") -> Channel:
    """The same channel from the simulator's unit states (the inner controller robotnode/fieldbus/inner.py)."""
    devices = []
    for uid, st in states.items():
        k = kind_of(st.get("kind", ""))
        if k is None:
            continue
        info = {}
        if st["kind"] == "machine":
            info = {"carries": "speed" in st, "actuators": [{"name": n, "positions": list(a["positions"]), "joints": len(a["value"])}
                                                            for n, a in (st.get("actuators") or {}).items()]}
        if st["kind"] == "wheel_sorter":
            info["rows"] = len(st.get("steer") or [0])
        if st["kind"] == "laser_banner":
            info["beams"] = len(st.get("beams") or [])
            info["top"] = "measured" in st
        if st["kind"] == "control_panel":
            info["buttons"], info["leds"] = list(st.get("buttons") or {}), list(st.get("leds") or {})
        devices.append((uid, k, info))
    return Channel(devices, endian)


# ---- the simulator's side: unit state -> feedback, commands -> io.command ---------------------------------------------
def feedback(kind: Kind, st: dict) -> dict:
    """A unit's state (studio/workers/flow.py Unit.state) as its feedback block's values."""
    n = kind.name
    out: dict = {}
    if n in ("Conveyor", "Diverter", "Elevator") or (n == "Machine" and "speed" in st):
        sp = float(st.get("speed", 0.0))
        out.update(running=bool(st.get("run")), moving=abs(sp) > 1e-3, speed=sp, speed_set=float(st.get("set", 0.0)))
    if n == "Diverter":
        s = float(st.get("stroke", 0.0))
        out.update(stroke=s, pushed=s > 0.95, home=s < 0.05)
    elif n == "Machine":
        for name, a in (st.get("actuators") or {}).items():
            out[f"{name}_value"] = list(a["value"]) if len(a["value"]) > 1 else float(a["value"][0])
            out.update({f"{name}_at_{p}": a["at"] == p for p in a["positions"]})
    elif n == "Elevator":
        lv, ls = float(st.get("level", 0.0)), float(st.get("level_set", 0.0))
        out.update(level=lv, level_set=ls, at_level=abs(lv - ls) < 0.02, on_deck=int(st.get("on_deck", 0)))
    elif n == "WheelSorter":
        wheels = st.get("wheels") or [[0.0]]
        out.update(running=bool(st.get("run")), wheel_speed=float((wheels[0] or [0.0])[0]),
                   steer=list(st.get("steer") or []), steer_set=list(st.get("steer_set") or []))
    elif n == "Source":
        out.update(on=bool(st.get("on")), blocked=bool(st.get("blocked")), spawned=int(st.get("spawned", 0)),
                   active=int(st.get("active", 0)))
    elif n == "Pallet":
        out.update(on=bool(st.get("on")), empty=int(st.get("on_pallet", 0)) == 0, on_pallet=int(st.get("on_pallet", 0)),
                   picked=int(st.get("picked", 0)))
    elif n == "Chute":
        out.update(full=bool(st.get("full")), stack_full=bool(st.get("stack_full")), count=int(st.get("count", 0)),
                   inside=int(st.get("inside", 0)), stacked=int(st.get("stacked", 0)))
    elif n in ("PhotoEye", "LaserBanner"):
        out.update(blocked=bool(st.get("blocked")), count=int(st.get("edges", 0)))
        if n == "LaserBanner":
            out["beam"] = list(st.get("beams") or [])
        m = st.get("measured")
        if m:
            out.update(width=float(m.get("width", 0.0)), length=float(m.get("length", 0.0)), measured=int(m.get("count", 0)))
    elif n == "ControlPanel":
        out.update({b: bool(v) for b, v in (st.get("buttons") or {}).items()})
    return out


def commands(kind: Kind, new: dict, old: dict | None) -> list[dict]:
    """What changed in a device's command block (old None: the first image, everything) as io.command arguments."""
    def changed(k):
        return old is None or new.get(k) != old.get(k)

    def rose(k):
        return bool(new.get(k)) and (old is None or not old.get(k))

    n, out = kind.name, []
    if n in ("Conveyor", "Diverter", "Elevator") or (n == "Machine" and "run" in new):
        c = {}
        if changed("speed"):
            c["speed"] = float(new["speed"])
        if changed("run") or c:
            c["run"] = bool(new["run"])
        if c:
            out.append(c)
    if n == "Diverter" and changed("push"):
        out.append({"push": bool(new["push"])})
    elif n == "Machine":
        for k, v in new.items():
            if k in ("run", "speed"):
                continue
            if isinstance(v, (list, tuple)):
                was = (old or {}).get(k) or [None] * len(v)
                out += [{k: float(x), "row": i} for i, x in enumerate(v) if x != was[i]]
            elif changed(k):
                out.append({k: v if isinstance(v, bool) else float(v)})
    elif n == "Elevator" and changed("level"):
        out.append({"level": int(new["level"])})
    elif n == "WheelSorter":
        if changed("run") or changed("wheel_speed"):
            out.append({"run": bool(new["run"]), "wheel_speed": float(new["wheel_speed"])})
        for i, v in enumerate(new.get("steer") or []):
            if old is None or (old.get("steer") or [None] * (i + 1))[i] != v:
                out.append({"steer": float(v), "row": i})
    elif n in ("Source", "Pallet") and changed("on"):
        out.append({"on": bool(new["on"])})
    if n == "Pallet" and rose("refill"):
        out.append({"refill": True})
    elif n == "Chute" and rose("empty"):
        out.append({"empty": True})
    elif n == "ControlPanel":
        out += [{"led": k, "lit": bool(v)} for k, v in new.items() if changed(k)]
    return out


def hold(kind: Kind, fb: dict, speed: float | None = None) -> dict:
    """The command block that keeps a device as it is (its feedback fb); speed: the one a stopped conveyor gets when
    it is told to run (its set speed is 0 while it is stopped)."""
    n, out = kind.name, {}
    if n in ("Conveyor", "Diverter", "Elevator") or (n == "Machine" and "running" in fb):
        run = bool(fb.get("running", True))
        out = {"run": run, "speed": float(fb.get("speed_set", 0.0)) if run or speed is None else speed}
    if n == "Diverter":
        out["push"] = bool(fb.get("pushed", False))
    elif n == "Machine":  # (two positions: the bit of the second; else where it is)
        for f in [f for f in fb if f.endswith("_value")]:
            a = f[:-6]
            at = [k for k in fb if k.startswith(f"{a}_at_")]
            out[a] = bool(fb[at[1]]) if len(at) == 2 else fb[f]
    elif n == "Elevator":
        out["level"] = int(round(fb.get("level_set", 0)))
    elif n == "WheelSorter":  # (its wheel feedback is 0 while it starts)
        out = {"run": bool(fb.get("running", True)), "wheel_speed": speed if speed is not None else float(fb.get("wheel_speed", 0.0)),
               "steer": list(fb.get("steer_set", []))}
    elif n in ("Source", "Pallet"):
        out = {"on": bool(fb.get("on", True))}
    elif n == "Chute":
        out = {"empty": False}
    return out


SAFE_OFF = ("run", "push", "on", "refill", "empty", "start")  # de-energized when the PLC is lost


def safe(kind: Kind, cmd: dict) -> dict:
    """The command block a device falls to when its PLC is lost (the watchdog): stopped and de-energized (a conveyor or
    sorter stopped, a pusher home, a source off, no pulse, a panel's lamps dark), and otherwise where it is: its set speed, an elevator's
    level and a sorter's wheel angles stay (nothing moves to a new place), a robot holds and keeps its grip."""
    out = {k: (False if k in SAFE_OFF else v) for k, v in cmd.items()}
    if kind.name == "Machine":  # an actuator of two positions to its first (home), any other stays
        out = {k: False if isinstance(v, bool) else v for k, v in cmd.items()}
    if kind.name == "ControlPanel":  # its lamps go dark
        out = {k: False for k in cmd}
    if kind.name == "Robot":
        out["hold"] = True
    return out


def project_speeds(project) -> dict[str, float]:
    """Each conveyor's (diverter's, lift's, wheel sorter's) speed in the project: what hold() starts a stopped one at."""
    return {e.id: float(e.resolved().get("speed", 0.5)) for e in project.elements
            if getattr(e, "kind", "") in (*CONVEYOR_KINDS, "diverter", "elevator", "wheel_sorter", "machine")}


def config_text(chan: Channel, port: int = 5001, name: str = "plc", host: str = "127.0.0.1") -> str:
    """A config file (robotnode/fieldbus/tcp.py: channels) with one channel of the whole line: a start to cut down."""
    def side(layout: Layout) -> list[str]:
        out = []
        for dev, kind, specs in layout.devices:
            fields = ", ".join(f'"{s.type} {s.name}{"" if s.count is None else f"[{s.count}]"}"' for s in specs)
            out.append(f"      {dev}: {{type: {kind}, fields: [{fields}]}}")
        return out

    return "\n".join([
        "# The fieldbus gateway's channels (robotnode/fieldbus/tcp.py: the format): one TCP port each, the fields its client",
        "# sees in its input image and writes in its output image. Cut a channel down to what its client uses; give a",
        "# device a name of its own with {from: <the simulation's device>, fields: [...]}, a field with \"TYPE name = field\".",
        f"host: {host}",
        f"endian: {chan.endian}",
        "channels:",
        f"  {name}:",
        f"    port: {port}",
        "    node: 1",
        "    inputs:",
        *side(chan.inputs),
        "    outputs:",
        *side(chan.outputs),
        ""])
