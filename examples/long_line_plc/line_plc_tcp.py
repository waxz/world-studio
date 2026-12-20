"""The long line's PLC, outside the simulator: a TCP client of the fieldbus channel "loop" (line_fieldbus.yaml) run by
robotnode/fieldbus/plc_mock.py (the project's node "plc loop"), seeing only the raw I/O images.

  - the belts: all eight run at SPEED
  - the interlock: the source feeds only once every belt has been moving for FEED_DELAY s, and stops the moment one
    is not (a parcel is never put on a stopped loop)
  - the fill: the source keeps about TARGET parcels on the loop (on below TARGET - BAND, off at TARGET; its pool: 300)
  - every REPORT s a line: parcels on the loop, released, passes of the lap eye a minute, the chute's count
"""

BELTS = ["south", "curve_se", "east", "curve_ne", "north", "curve_nw", "west", "curve_sw"]
SPEED = 2.0  # m/s
TARGET = 150  # parcels on the loop (it holds about 180 before the source waits for room)
BAND = 10
FEED_DELAY = 2.0  # s every belt moving before the source feeds
REPORT = 10.0  # s between status lines


def reset(plc):
    plc.memory.update(ready_since=None, feeding=False, stopped=set(), report_at=plc.t + REPORT, eye_at=None)


def step(plc):
    m, i, o = plc.memory, plc.inputs, plc.outputs
    if "stopped" not in m:
        reset(plc)
    for b in BELTS:
        o[b]["run"] = True
        o[b]["speed"] = SPEED

    # the interlock: every belt moving, for FEED_DELAY s
    stopped = {b for b in BELTS if not i[b]["moving"]}
    for b in sorted(stopped - m["stopped"]):
        if m["ready_since"] is not None:
            plc.log(f"WARN {b} is not moving: the source stops")
    if not stopped and m["stopped"]:
        plc.log(f"every belt moving: the source feeds in {FEED_DELAY:g} s")
    m["stopped"] = stopped
    if stopped:
        m["ready_since"] = None
    elif m["ready_since"] is None:
        m["ready_since"] = plc.t
    ready = m["ready_since"] is not None and plc.t - m["ready_since"] >= FEED_DELAY

    # the fill, with a band
    src = i["src_north"]
    n = src["active"]
    feeding = m["feeding"]
    if not ready:
        feeding = False
    elif feeding and n >= TARGET:
        feeding = False
    elif not feeding and n <= TARGET - BAND:
        feeding = True
    if feeding != m["feeding"]:
        plc.log(("source on" if feeding else "source off") + f": {n} parcels on the loop (target {TARGET})")
    m["feeding"] = feeding
    o["src_north"]["on"] = feeding

    if plc.t >= m["report_at"]:
        eye = i["eye_lap"]["count"]
        rate = "" if m["eye_at"] is None else \
            f", {(eye - m['eye_at'][1]) * 60.0 / max(plc.t - m['eye_at'][0], 1e-6):.0f} passes/min at eye_lap"
        plc.log(f"{n} parcels on the loop, {src['spawned']} released{rate}, chute {i['chute']['count']}"
                + (", the source waits for room" if src["blocked"] else ""))
        m["eye_at"] = (plc.t, eye)
        m["report_at"] = plc.t + REPORT
