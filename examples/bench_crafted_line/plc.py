"""The benchmark's program, the same for the crafted and the library's machines (both know speed, push and steer): everything at 1 m/s,
each diverter takes every 20th parcel its own eye sees, the wheels half a turn of the count after the pushers."""

SPEED, EVERY = 1.0, 20


def reset(io):
    io.memory.clear()


def step(io):
    m = io.memory
    if not m:
        ids = io.ids()
        for u in ids:
            if u.startswith(("belt_", "pusher_", "wheels_")):
                io.command(u, speed=SPEED)
        m["push"] = [("push_eye" + u[6:], u) for u in ids if u.startswith("pusher_")]
        m["steer"] = [("wheel_eye" + u[6:], u) for u in ids if u.startswith("wheels_")]
        m["seen"] = {}
    for key, on, off, delay, hold, turn in (("push", True, False, 0.5, 0.75, 0), ("steer", -50.0, 0.0, 0.35, 1.0, EVERY // 2)):
        for eye, unit in m[key]:
            for _ in range(io.new_edges(eye)):
                n = m["seen"][eye] = m["seen"].get(eye, 0) + 1
                if n % EVERY == turn:
                    io.later(delay, unit, **{key: on})
                    io.later(delay + hold, unit, **{key: off})
