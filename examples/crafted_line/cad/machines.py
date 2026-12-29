"""The line's machines, drawn: each a list of solids (a box or a cylinder, mm), the link each is in, the links' joints, and what
robotnode is told of it (asset.yaml: surfaces, actuators; robotnode/README.md "Machines from files"). Only what a parcel can touch collides
(`hit`); a sensor's beam is a thin rod drawn where it looks (`beam`). make.py writes each as a
STEP and takes it through model-crafter. x is the way parcels go, z up from the floor; a belt's top is at 750.

Your own CAD in place of these: only make.py's second half is needed (a STEP, its robot.json from model-crafter's page, the asset)."""

import math
from fnmatch import fnmatchcase

FRAME, DARK, BELT, STEEL, RED = "#3a6ea5", "#30343b", "#22252a", "#b9bec6", "#e02020"
RUBBER, ORANGE, YELLOW, GREEN = "#e2702a", "#d9581c", "#f2b705", "#1f8a4c"
TOP, R, W = 750.0, 30.0, 590.0   # a belt's top, its drums' radius, its width


class Machine:
    def __init__(self, base="frame"):
        self.parts, self.links = [], {base: None}   # [(name, link, shape, colour)], {link: (its parent, its joint)}
        self.yaml, self.collide, self.sensor_names = {}, {}, {}   # {part: what it collides as}: the others are only seen

    def link(self, name, parent, joint="fixed", axis=(0, 0, 1), at=(0, 0, 0), lower=0.0, upper=0.0, speed=1.0, force=100.0):
        """joint: fixed, prismatic (mm, m/s, N) or revolute (degrees, rad/s, N m)."""
        self.links[name] = (parent, {"name": f"{name}_joint" if joint == "fixed" else name + ("_slide" if joint == "prismatic" else "_turn"), "type": joint,
                                     "axis": list(axis), "origin_mm": list(at), "lower": lower, "upper": upper, "velocity": speed, "effort": force})

    def box(self, name, link, x, y, z, colour):
        self.parts.append((name, link, ("box", (x[0], y[0], z[0]), (x[1], y[1], z[1])), colour))

    def cyl(self, name, link, start, axis, radius, length, colour):
        self.parts.append((name, link, ("cyl", start, axis, radius, length), colour))

    def hit(self, *names):
        """The parts a parcel can touch (* for any letters)."""
        for n in names:
            found = [p[0] for p in self.parts if fnmatchcase(p[0], n)]
            assert found, n
            self.collide.update({p: "fit" for p in found})

    def beam(self, name, link, a, b, how="beam"):
        """A sensor's beam from a to b along y or z: how: beam (a photo-eye), curtain (one of a laser banner's)."""
        axis = tuple(float(p != q) for p, q in zip(a, b))
        self.cyl(name, link, tuple(map(min, a, b)), axis, 1.5, max(abs(q - p) for p, q in zip(a, b)), RED)
        self.collide[name] = how

    def stand(self, length, top=TOP, rail=(310, 340), x0=0.0):
        """Side rails, legs and cross bars."""
        for s, side in ((1, "left"), (-1, "right")):
            y = tuple(sorted((s * rail[0], s * rail[1])))
            self.box(f"rail_{side}", "frame", (x0, x0 + length), y, (top - 120, top - 10), FRAME)
            for k, x in enumerate((x0 + 80, x0 + length - 130)):
                self.box(f"leg_{side}_{k}", "frame", (x, x + 50), y, (0, top - 120), DARK)
        for k, x in enumerate((x0 + 80, x0 + length - 130)):
            self.box(f"cross_{k}", "frame", (x, x + 50), (-310, 310), (150, 190), DARK)

    def belt(self, length, link="belt", parent="frame", top=TOP, x0=0.0, speed=0.5):
        """A flat belt round two drums: a link of its own, so that a surface can name it."""
        self.link(link, parent, at=(x0, 0, top - R))
        self.box(f"{link}_top", link, (x0 + R, x0 + length - R), (-W / 2, W / 2), (top - 2 * R, top), BELT)
        for k, x in enumerate((x0 + R, x0 + length - R)):
            self.cyl(f"{link}_drum_{k}", link, (x, -W / 2, top - R), (0, 1, 0), R, W, STEEL)
        self.hit(f"{link}_top", f"{link}_drum_*")
        self.yaml.setdefault("surfaces", []).append({"link": link, "velocity": [speed, 0, 0]})


def belt(length=2000.0, top=TOP, eye=None):
    m = Machine()
    m.stand(length, top)
    m.belt(length, top=top)
    m.hit("rail_*")
    m.box("motor", "frame", (length - 420, length - 200), (-120, 120), (top - 260, top - 130), GREEN)
    m.yaml["description"] = f"a {length / 1000:g} m belt, {top / 1000:g} m high"
    if eye is not None:   # a photo-eye on its rails
        for s, side in ((1, "left"), (-1, "right")):
            m.box(f"eye_{side}", "frame", (eye - 20, eye + 20), tuple(sorted((s * 340, s * 380))), (top - 60, top + 90), YELLOW)
        m.hit("eye_*")
        m.beam("beam", "frame", (eye, -340, top + 70), (eye, 340, top + 70))
        m.sensor_names["beam"] = "eye"
    return m


def push_diverter():
    """A belt with a paddle that slides across it, to +y."""
    m = Machine()
    m.stand(1000)
    m.belt(1000)
    m.box("slide_base", "frame", (440, 560), (-1100, -420), (740, 800), DARK)
    m.box("slide_leg", "frame", (470, 530), (-1060, -1000), (0, 740), DARK)
    m.box("slide_motor", "frame", (440, 560), (-1240, -1100), (720, 880), GREEN)
    m.link("paddle", "frame", "prismatic", (0, 1, 0), (500, -340, 860), 0, 650, speed=1.0, force=400.0)
    m.box("plate", "paddle", (150, 850), (-350, -330), (765, 960), ORANGE)
    m.box("rod", "paddle", (480, 520), (-1040, -350), (840, 880), STEEL)
    m.hit("rail_*", "plate", "rod")   # (the rod: over the belt while the paddle is out)
    m.yaml.update(description="a belt with a paddle that pushes a parcel off it, to the left",
                  actuators=[{"name": "push", "joint": "paddle_slide", "positions": {"home": 0.0, "pushed": 0.65}}])
    return m


def wheel_diverter(rows=6, cols=4):
    """A bed of driven wheels, each on a swivel: turned together they send a parcel off to a side."""
    m = Machine()
    m.stand(1000)
    m.box("bed", "frame", (0, 1000), (-310, 310), (600, 625), STEEL)
    joints = []
    for i in range(rows):
        for j in range(cols):
            x, y, n = 1000 * (i + 0.5) / rows, 600 * ((j + 0.5) / cols - 0.5), f"wheel{i}{j}"
            m.link(n, "frame", "revolute", (0, 0, 1), (x, y, 710), -60, 60, speed=math.pi, force=10.0)
            m.cyl(f"{n}_tyre", n, (x, y - 20, 710), (0, 1, 0), 40, 40, RUBBER)
            m.box(f"{n}_yoke", n, (x - 25, x + 25), (y - 30, y + 30), (630, 668), DARK)
            m.yaml.setdefault("surfaces", []).append({"link": n, "velocity": [0.6, 0, 0]})
            joints.append(f"{n}_turn")
    m.hit("rail_*", "*_tyre")
    m.yaml.update(description="a wheel sorter: its wheels turned, a parcel leaves to a side", accel=2.0,
                  actuators=[{"name": "steer", "joints": joints, "positions": {"straight": 0.0, "right": -50.0, "left": 50.0}}])
    return m


def turntable(radius=490.0, strips=5):
    """A round deck of narrow belts on a slewing bearing; its middle is the asset's origin."""
    m = Machine()
    m.box("foot", "frame", (-300, 300), (-300, 300), (0, 40), DARK)
    m.cyl("column", "frame", (0, 0, 40), (0, 0, 1), 160, 560, FRAME)
    m.box("slew_motor", "frame", (160, 330), (-80, 80), (380, 560), GREEN)
    m.link("deck", "frame", "revolute", (0, 0, 1), (0, 0, 600), 0, 180, speed=1.6, force=400.0)
    m.cyl("disc", "deck", (0, 0, 605), (0, 0, 1), radius + 10, 40, STEEL)
    m.link("belts", "deck", at=(0, 0, 700))
    for k in range(strips):   # each as long as the circle is where it lies
        y = 110.0 * (k - (strips - 1) / 2)
        x = math.sqrt(radius ** 2 - (abs(y) + 50) ** 2)
        m.box(f"strip_{k}", "belts", (-x, x), (y - 50, y + 50), (690, TOP), BELT)
        m.box(f"strip_bed_{k}", "deck", (-x + 40, x - 40), (y - 40, y + 40), (645, 690), DARK)
    m.hit("strip_?")
    m.yaml.update(description="a turntable: a parcel driven onto it is turned with it, 90 or 180 degrees",
                  surfaces=[{"link": "belts", "velocity": [0.5, 0, 0], "turns": True}],
                  actuators=[{"name": "turn", "joint": "deck_turn", "positions": {"in": 0.0, "out": 90.0, "around": 180.0}}])
    return m


def elevator(travel=1000.0):
    """A belt deck between two masts."""
    m = Machine()
    high = TOP + travel + 450
    for s, side in ((1, "left"), (-1, "right")):
        y = lambda a, b, s=s: tuple(sorted((s * a, s * b)))  # noqa: E731
        m.box(f"mast_{side}", "frame", (440, 560), y(430, 520), (0, high), FRAME)
        m.box(f"foot_{side}", "frame", (200, 800), y(420, 530), (0, 40), DARK)
    m.box("head", "frame", (440, 560), (-520, 520), (high, high + 80), FRAME)
    m.box("hoist", "frame", (400, 600), (-140, 140), (high + 80, high + 260), GREEN)
    m.link("carriage", "frame", "prismatic", (0, 0, 1), (500, 0, 650), 0, travel, speed=0.6, force=3000.0)
    for s, side in ((1, "left"), (-1, "right")):
        m.box(f"carriage_rail_{side}", "carriage", (0, 1000), tuple(sorted((s * 310, s * 340))), (630, 740), YELLOW)
        m.box(f"carriage_shoe_{side}", "carriage", (400, 600), tuple(sorted((s * 340, s * 425))), (560, 740), DARK)
    m.box("carriage_beam", "carriage", (400, 600), (-340, 340), (560, 625), DARK)
    m.belt(1000, link="deck", parent="carriage")
    m.hit("carriage_rail_*")
    m.yaml.update(description="a lift: its deck a belt, from 0.75 m to 1.75 m",
                  actuators=[{"name": "level", "joint": "carriage_slide", "positions": {"low": 0.0, "high": travel / 1000}}])
    return m


def photo_eye():
    """A photo-eye on two posts, across the travel."""
    m = Machine()
    for s, side in ((1, "left"), (-1, "right")):
        y = lambda a, b, s=s: tuple(sorted((s * a, s * b)))  # noqa: E731
        m.box(f"post_{side}", "frame", (-20, 20), y(430, 470), (0, 860), STEEL)
        m.box(f"head_{side}", "frame", (-25, 25), y(395, 430), (790, 850), YELLOW if s > 0 else RUBBER)
    m.beam("beam", "frame", (0, -390, 820), (0, 390, 820))
    m.yaml.update(description="a photo-eye on posts")
    return m


def laser_gate(beams=24, span=0.69):
    """A light curtain looking down from a portal: it measures each parcel under it."""
    m = Machine()
    for s, side in ((1, "left"), (-1, "right")):
        y = tuple(sorted((s * 430, s * 490)))
        m.box(f"post_{side}", "frame", (-30, 30), y, (0, 1340), FRAME)
        m.box(f"foot_{side}", "frame", (-100, 100), tuple(sorted((s * 400, s * 520))), (0, 20), DARK)
    m.box("bridge", "frame", (-30, 30), (-490, 490), (1340, 1400), FRAME)
    m.box("banner", "frame", (-35, 35), (-370, 370), (1280, 1340), YELLOW)
    for k in range(beams):
        y = round(1000 * span * (k / (beams - 1) - 0.5), 1)
        m.beam(f"ray_{k:02d}", "frame", (0, y, 1270), (0, y, 770), "curtain")
    m.yaml.update(description="a laser banner looking down: a parcel's width and length")
    return m


MACHINES = {
    "belt_2m": belt,
    "belt_high": lambda: belt(1500.0, TOP + 1000.0, eye=350.0),
    "push_diverter": push_diverter,
    "wheel_diverter": wheel_diverter,
    "turntable": turntable,
    "elevator": elevator,
    "photo_eye": photo_eye,
    "laser_gate": laser_gate,
}
