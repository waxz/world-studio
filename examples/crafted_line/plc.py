"""The line's program, as a PLC's: sensors in, the machines' actuators by their names in the asset.yaml files out.

The laser banner (gate) measures each parcel; one lane, so the parcels come to the diverters in the order it saw them: a queue
of what each is. wide: the pusher; long: the wheels; the rest over the turntable and the lift, each a small step sequence."""

WIDE, LONG = 0.28, 0.37    # m: wider than this to the left; else longer than this to the right
SPEED = 0.5                # m/s: the belts


class Sorter:
    """Each parcel's kind from the gate, carried out at the pusher's and the wheels' own eyes."""

    def reset(self, io=None):
        self.to_push, self.to_wheels, self.seen = [], [], 0

    __init__ = reset

    def step(self, io):
        m = io.measured("gate")
        if m and m["count"] != self.seen:   # (one has left the light curtain)
            self.seen = m["count"]
            kind = "wide" if m["width"] > WIDE else "long" if m["length"] > LONG else "up"
            self.to_push.append((kind, m["length"]))
            io.info(f"parcel {self.seen}: {m['length']:.2f} x {m['width']:.2f} m: {kind}")
        for _ in range(io.new_edges("push_eye")):
            kind, length = self.to_push.pop(0) if self.to_push else ("up", 0.3)
            if kind == "wide":   # its middle before the plate: half a machine and half its length further
                t = (0.5 + length / 2) / SPEED - 0.15
                io.later(t, "pusher", push="pushed")
                io.later(t + 0.8, "pusher", push="home")
            else:
                self.to_wheels.append(kind)
        for _ in range(io.new_edges("wheel_eye")):
            if (self.to_wheels.pop(0) if self.to_wheels else "up") == "long":
                io.later(0.7, "wheels", steer="right")
                io.later(2.6, "wheels", steer="straight")


class Transfer:
    """A station that takes one parcel at a time: take (its belt runs, until the parcel is past the entry eye and `run_in` s more)
    -> go (to `to`) -> give (belt on until the exit eye has seen it pass, or for `run_out` s) -> back (to `home`)."""

    def __init__(self, machine, actuator, home, to, entry, exit, run_in, run_out, next_free=lambda: True):
        self.machine, self.actuator, self.home, self.to, self.entry, self.exit = machine, actuator, home, to, entry, exit
        self.run_in, self.run_out, self.next_free = run_in, run_out, next_free
        self.reset()

    def reset(self, io=None):
        self.phase, self.was, self.gone, self.t = "take", False, False, 0.0

    @property
    def free(self):
        return self.phase == "take" and not self.was

    def _to(self, io, phase):
        self.phase, self.was, self.gone, self.t = phase, False, False, io.t

    def step(self, io):
        at = io.state(self.machine)["actuators"][self.actuator]["at"]
        if self.phase == "take":
            now = io.blocked(self.entry)
            if self.was and not now and not self.gone:
                self.gone, self.t = True, io.t
            self.was = self.was or now
            io.command(self.machine, run=True)
            if self.gone and io.t - self.t > self.run_in:
                self._to(io, "go")
        if self.phase == "go":
            io.command(self.machine, run=False, **{self.actuator: self.to})
            if at == self.to and self.next_free() and io.t - self.t > 0.3:
                self._to(io, "give")
        if self.phase == "give":
            io.command(self.machine, run=True)
            now = io.blocked(self.exit)
            if self.was and not now:
                self._to(io, "back")
            self.was = self.was or now
            if io.t - self.t > self.run_out:
                io.warn(f"{self.machine}: nothing came out")
                self._to(io, "back")
        if self.phase == "back":
            io.command(self.machine, run=False, **{self.actuator: self.home})
            if at == self.home:
                self._to(io, "take")
        io.note(self.machine, phase=self.phase)


SORTER = Sorter()
LIFT = Transfer("lift", "level", "low", "high", "lift_eye", "upper_eye", run_in=0.65, run_out=6.0)
TABLE = Transfer("table", "turn", "in", "out", "table_eye", "lift_eye", run_in=0.65, run_out=6.0, next_free=lambda: LIFT.free)


def reset(io):
    for b in (SORTER, LIFT, TABLE):
        b.reset(io)


def step(io):
    SORTER.step(io)
    LIFT.step(io)
    TABLE.step(io)
    # the belt before the table holds a parcel at its end until the table is back
    io.command("buffer", run=TABLE.phase == "take" and not TABLE.gone or not io.blocked("table_eye"))
