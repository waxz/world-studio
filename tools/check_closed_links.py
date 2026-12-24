"""Reads the STEP files of research/closed-link back: holes, stack of plate, tube wall and strip, and room for the pins among the arm's other parts."""
import gmsh
import numpy as np
import trimesh

from closed_link_cad import OUT, PIN, STRIP, WALL, tube_pins
from study_cad_shapes import CAD, parts
from study_links import ARM, PAD, T0, ZI


def read(f):
    """small round holes (x, y, diameter, z from, z to), volume, number of bodies"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(str(OUT / f"{f}.step"))
    gmsh.model.occ.synchronize()
    out = []
    for d, t in gmsh.model.getEntities(2):
        if gmsh.model.getType(d, t) == "Cylinder":
            b = np.array(gmsh.model.getBoundingBox(d, t))
            if b[3] - b[0] < 9:
                out.append((*(b[:2] + b[3:5]) / 2, b[3] - b[0], b[2], b[5]))
    v = gmsh.model.getEntities(3)
    m = sum(gmsh.model.occ.getMass(3, t) for _, t in v)
    gmsh.finalize()
    return np.array(out), m, len(v)


def smallest(c, q):
    k = c[np.linalg.norm(c[:, :2] - q, axis=1) < .1]
    return round(float(k[:, 2].min()), 2) if len(k) else None


bad, pins = [], []
def want(what, got, need):
    print(f"  {what}: {got}", "" if got == need else f"WRONG, should be {need}")
    if got != need:
        bad.append(what)


for link in ("upper", "fore"):
    a = ARM[link]
    old = [(x, y) for x in a["sx"] for y in a["sy"]]
    for side in ("left", "right"):
        c, m, n = read(f"{link}_plate_{side}")
        print(link, side, "bodies", n, "g", round(m * 2.68e-3, 1))
        want("tube screws", {smallest(c, q) for q in old}, {3.2})
        want("tube pins", {smallest(c, q) for q in tube_pins(link)}, {3.8})
        if link == "fore":
            want("bracket threads", {smallest(c, q) for q in PAD}, {2.5})
            want("bracket pins", {smallest(c, q) for q in PIN}, {3.8} if side == "left" else {None})
        for q in tube_pins(link):                                # wall left between a pin and every other hole of the plate, in the widest place of that hole
            o = c[np.linalg.norm(c[:, :2] - q, axis=1) > .1]
            w = (np.linalg.norm(o[:, :2] - q, axis=1) - o[:, 2] / 2 - 2).min()
            if w < 3:
                bad.append(f"thin wall {w:.1f} at {q}")
    c, m, _ = read(f"{link}_tube")
    want("tube, screws", {smallest(c, q) for q in old}, {3.2})
    dx, dy = (-20, 145) if link == "upper" else (0, 0)
    x0, l = a["box"][0], STRIP[0]
    for x, y in tube_pins(link):
        e = min(x - x0 - 1, x0 + 133 - x)                        # from the strip's outer end to the pin
        if not 5 + 3 < e < l - 5:
            bad.append(f"pin outside the strip {x}")
        pins += [(x + dx, y + dy, v * (ZI + T0 - 5)) for v in (-1, 1)]
c, m, _ = read("strip")
print("strip g", round(m * 2.7e-3, 1))
want("strip threads", sorted({(round(float(q[0]), 1), round(float(q[1]), 1), round(float(q[2]), 2)) for q in c}), [(5., -12., 2.5), (5., 12., 2.5)])
want("plate + wall + strip = pin length", T0 + WALL + STRIP[2], 10.)

A = [(x, y, ZI + 5) for x, y in PIN]
hit = []
for r in parts("rebot_rs"):
    d = np.load(CAD / f"_parsed/rebot_rs/{r['mesh']}")
    if not len(d["f"]) or r["name"].startswith(("2-LINK", "1-", "2-RSM3-ROTATOR-L")):       # replaced parts, and the bracket that gets the holes
        continue
    for q in r["places"]:
        T = np.array(q["pose"])
        V = d["v"] @ T[:, :3].T + T[:, 3]
        near = [p for p in A + pins if (V.max(0) > np.subtract(p, (2, 2, 5))).all() and (V.min(0) < np.add(p, (2, 2, 5))).all()]
        if near:
            t = np.linspace(0, 2 * np.pi, 16, endpoint=False)
            X = np.array([(x + k * np.cos(b), y + k * np.sin(b), z + h) for x, y, z in near for k in (0, 1.95) for b in t for h in np.linspace(-4.9, 4.9, 8)])
            s = trimesh.proximity.signed_distance(trimesh.Trimesh(V, d["f"], process=False), X).max()
            print("  close to a pin:", r["name"], "clear" if s <= .05 else f"HIT {s:.2f}")
            if s > .05:
                hit.append(r["name"])
print("pins", len(A) + len(pins), "| hit:", hit or "nothing", "| faults:", bad or "none")
