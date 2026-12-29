"""The wheels at the end of the line: BATCH parcels to the left chute, then BATCH to the right one, counted by the eye in front of them."""

ANGLE, BATCH = 50.0, 10
DELAY = 0.4   # s from the eye to the switch: the batch's last parcel has left the wheels, the next one's first is just on them (0.25 is too soon)


def reset(io):
    io.memory.clear()
    io.command("wheels", steer=ANGLE)


def step(io):
    m = io.memory
    for _ in range(io.new_edges("eye")):
        m["seen"] = m.get("seen", 0) + 1
        if m["seen"] > 1 and m["seen"] % BATCH == 1:   # the first of the next batch
            io.later(DELAY, "wheels", steer=ANGLE if m["seen"] // BATCH % 2 == 0 else -ANGLE)
