"""The infeed's PLC, outside the simulator: a TCP client of the fieldbus channel "plc" (cell_fieldbus.yaml) run by
robotnode/fieldbus/plc_mock.py, seeing only the raw I/O images. It indexes the UR5e's belt: each parcel that reaches
eye_1 stops the belt for HOLD s (a scan station), then the belt goes on; the source stays on."""

HOLD = 1.0  # s a parcel waits at eye_1
SPEED = 0.5  # m/s


def reset(plc):
    plc.memory.update(was=False, until=0.0, stops=0)


def step(plc):
    m = plc.memory
    if "was" not in m:
        reset(plc)
    eye = bool(plc.inputs["eye_1"]["blocked"])
    if eye and not m["was"]:  # a parcel at the eye: hold it there
        m["until"] = plc.t + HOLD
        m["stops"] += 1
        plc.log(f"parcel {plc.inputs['eye_1']['count']} at eye_1: held {HOLD:g} s")
    m["was"] = eye
    plc.outputs["infeed"]["run"] = plc.t >= m["until"]
    plc.outputs["infeed"]["speed"] = SPEED
    plc.outputs["parcels_in"]["on"] = True
