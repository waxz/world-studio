"""STEP files, picture and collision check of the closed links that replace reBot's stepped plates and printed centre box (calculated in tools/study_links.py).

    PYTHONPATH=tools python tools/closed_link_cad.py          writes research/closed-link/
    PYTHONPATH=tools python tools/closed_link_cad.py figure research/experiments/<run of study-links>"""
import json
import sys

import gmsh
import numpy as np
import pyvista as pv
import trimesh

from study_cad_shapes import CAD, HOME, parts
from study_links import ARM, BAR, PAD, T0, ZI, core

OUT = HOME / "research/closed-link"
RING = [(0., 29.5), (0., -29.5), (25.5, 14.8), (25.5, -14.8), (-25.5, 14.8), (-25.5, -14.8)]                    # screws of the maker's plates at the motors
WRIST = [(-25., 0.), (25., 0.), (-12.5, 21.65), (-12.5, -21.65), (12.5, 21.65), (12.5, -21.65)]
WALL, R = 2., 1.6
TAP = 1.25                                                         # the elbow bracket's M3 screws end in threads in the forearm plate: drilled 2.5 mm, then tapped
PIN, PILOT = [(166.5, 233.5), (181.5, 202.)], 1.9                  # two pins 4 x 10 mm, motor side (left): 3.8 mm pilot holes, reamed to 4H7 together with the bracket
ROW, STRIP = 14., (27., 33., 5.)                                   # tube joint: pins 4 x 10 mm this far from the screws; threaded strip inside the tube: length, height, thickness


def plate(link, side):
    """straight 3 mm plate; holes 3.2 mm, sunk to 6.5 mm on the outside as in the maker's plates; the elbow bracket's screws come from outside and end in threads in this plate"""
    o, a = gmsh.model.occ, ARM[link]
    (x0, y0), (x1, y1) = ((0, 0), (236, 0)) if link == "upper" else ((-12, 217.73), (174, 217.73))
    r0, r1, b0, b1 = (33.5, 33.5, 22.5, 22.5) if link == "upper" else (28.5, 28.5, 20., 0.)
    z = ZI if side > 0 else -ZI - T0
    s = o.fuse([(3, o.addCylinder(x0, y0, z, 0, 0, T0, r0)), (3, o.addCylinder(x1, y1, z, 0, 0, T0, r1))], [(3, o.addBox(x0, a["box"][1], z, x1 - x0, 40, T0))])[0]
    sunk = [(x, y) for x in a["sx"] for y in a["sy"]]
    sunk += [(x + u, y + v) for x, y in ((x0, y0), (x1, y1)) for u, v in RING] if link == "upper" else [(x0 + u, y0 + v) for u, v in WRIST] + BAR
    cut = [(3, o.addCylinder(x, y, z, 0, 0, T0, b)) for x, y, b in ((x0, y0, b0), (x1, y1, b1)) if b]
    small = [(*q, TAP) for q in PAD] + [(*q, PILOT) for q in PIN if side > 0] if link == "fore" else []
    small += [(x, y, PILOT) for x, y in tube_pins(link)]
    for x, y, b in [(*q, R) for q in sunk] + small:
        cut.append((3, o.addCylinder(x, y, z, 0, 0, T0, b)))
    for x, y in sunk:
        cut.append((3, o.addCone(x, y, side * (ZI + .95), 0, 0, side * 1.6, R, 3.25)))
        cut.append((3, o.addCylinder(x, y, side * (ZI + 2.5), 0, 0, side * .5, 3.25)))
    if link == "upper":                                            # room for one long screw of the elbow motor each side, as in the maker's plates
        cut += [(3, o.addCylinder(x, 5.4, z, 0, 0, T0, 3.5)) for x in (40.6, 195.4)]
    return o.cut(s, cut)[0]


def tube_pins(link):
    """one beside each screw of the tube, towards the middle: the plates slide along the tube most near its edges, so pins on the centre line would carry almost nothing"""
    a = ARM[link]
    return [(x, y) for x in (a["sx"][0] + ROW, a["sx"][1] - ROW) for y in a["sy"]]


def strip():
    """threaded strip behind the tube's wall, eight times the same: x from its outer end, two holes 2.5 mm for M3; the pin holes are drilled through the plate"""
    o, (l, h, t) = gmsh.model.occ, STRIP
    return o.cut([(3, o.addBox(0, -h / 2, 0, l, h, t))], [(3, o.addCylinder(5, y, 0, 0, 0, t, TAP)) for y in (-12, 12)])[0]


def strips(link):
    """the four strips of one link where they sit"""
    o, a, (l, h, t), out = gmsh.model.occ, ARM[link], STRIP, []
    x0, y, z = a["box"][0], sum(a["sy"]) / 2, ZI - WALL
    for end in (0, 1):
        for v in (-1, 1):
            s = strip()
            if end:
                o.rotate(s, 0, 0, 0, 0, 0, 1, np.pi)
            o.translate(s, x0 + 133 if end else x0 + 1, y, z - t if v > 0 else -z)
            out += s
    return out


def tube(link):
    s = core(link, WALL)
    if link == "fore":                                             # one screw of each elbow bracket ends 0.5 mm below the plate
        s = gmsh.model.occ.cut(s, [(3, gmsh.model.occ.addCylinder(*PAD[0], -ZI, 0, 0, 2 * ZI, 2.))])[0]
    return s


def surface(size=2.):
    gmsh.model.occ.synchronize()
    for k, v in dict(MeshSizeMax=size * 3, MeshSizeMin=size / 4, MeshSizeFromCurvature=24).items():
        gmsh.option.setNumber("Mesh." + k, v)
    gmsh.model.mesh.generate(2)
    tag, x, _ = gmsh.model.mesh.getNodes()
    at = np.zeros(int(tag.max()) + 1, int)
    at[tag.astype(int)] = np.arange(len(tag))
    return trimesh.Trimesh(x.reshape(-1, 3), at[gmsh.model.mesh.getElementsByType(2)[1].astype(int)].reshape(-1, 3))


def make(file, build):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("General.Verbosity", 0)
    v = build()
    gmsh.model.occ.synchronize()
    if not file.endswith("strips"):                                # those are only for the check and the picture
        gmsh.write(str(OUT / f"{file}.step"))
    vol, m = sum(gmsh.model.occ.getMass(3, t) for _, t in v), surface()
    gmsh.finalize()
    m.fix_normals()
    return vol, m


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    M, mass = {}, {}
    for link in ("upper", "fore"):
        for file, f in ((f"{link}_plate_left", lambda: plate(link, 1)), (f"{link}_plate_right", lambda: plate(link, -1)), (f"{link}_tube", lambda: tube(link)), (f"{link}_strips", lambda: strips(link))):
            vol, m = make(file, f)
            if link == "upper":
                m.apply_translation([-20, 145, 0])                 # into the maker's assembly
            M[file], mass[file] = m, vol * 2.68e-3
            print(file, "g", round(mass[file], 1), "closed", m.is_watertight, "mesh/solid", round(abs(m.volume) / vol, 4))
    print("strip g", round(make("strip", strip)[0] * 2.7e-3, 1))
    gone = ("2-LINK-2_3", "2-LINK-3_4", "1-SPACE-UP", "1-DOWN-D", "1-UP-D", "1-COVER", "1-HANDLE")
    old = np.array([(x + dx, y + dy) for link, dx, dy in (("upper", -20, 145), ("fore", 0, 0)) for x in ARM[link]["sx"] for y in ARM[link]["sy"]])      # the box's self-tapping screws are replaced
    hits, other = [], []
    for r in parts("rebot_rs"):
        d = np.load(CAD / f"_parsed/rebot_rs/{r['mesh']}")
        for q in r["places"]:
            if not len(d["f"]) or r["name"].startswith(gone):
                continue
            T = np.array(q["pose"])
            V = d["v"] @ T[:, :3].T + T[:, 3]
            if r["name"].startswith("7-KA3") and np.linalg.norm(old - V.mean(0)[:2], axis=1).min() < 1:
                continue
            other.append((r["name"], V, d["f"]))
            P = np.vstack([V, V[d["f"]].mean(1)])
            for file, m in M.items():
                lo, hi = m.bounds
                near = P[((P > lo + .05) & (P < hi - .05)).all(1)]
                if len(near):
                    deep = trimesh.proximity.signed_distance(m, near[:: max(1, len(near) // 4000)])
                    if deep.max() > .15:
                        hits.append((file, r["name"], round(float(deep.max()), 2), near[:: max(1, len(near) // 4000)][deep.argmax()].round(1).tolist()))
    print("parts that reach into the new links (depth mm):", hits or "none")
    (OUT / "check.json").write_text(json.dumps(dict(mass_g=mass, hits=hits), indent=1))
    pins = [trimesh.creation.cylinder(2., 10., sections=48, transform=trimesh.transformations.translation_matrix((x, y, ZI + 5))) for x, y in PIN]
    for link in ("upper", "fore"):
        x0, y0 = (-20, 145) if link == "upper" else (0, 0)
        pins += [trimesh.creation.cylinder(2., 10., sections=48, transform=trimesh.transformations.translation_matrix((x + x0, y + y0, v * (ZI - 2)))) for x, y in tube_pins(link) for v in (-1, 1)]
    p = pv.Plotter(off_screen=True, window_size=(1500, 900))
    p.set_background("white")
    for n, V, F in other:
        if V[:, 1].min() > 95 and V[:, 0].min() > -70 and not n.startswith("7-"):
            p.add_mesh(pv.make_tri_mesh(V, F), color="#c9d1da", opacity=.35)
    for file, m in M.items():
        p.add_mesh(pv.make_tri_mesh(m.vertices, m.faces), color="#2f9e8f" if "tube" in file else "#d9762b", specular=.2)
    for m in pins:
        p.add_mesh(pv.make_tri_mesh(m.vertices, m.faces), color="#7a1f1f")
    p.view_vector((-.45, .55, 1), (0, 1, 0))
    p.camera.zoom(1.5)
    p.screenshot(OUT / "closed_links.png")


def figure(run):
    """bars of the drop from both links, from the raw table of a recorded run of tools/study_links.py"""
    import csv

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"svg.fonttype": "path", "font.size": 9, "axes.spines.top": False, "axes.spines.right": False})
    rows = list(csv.DictReader(open(run / "raw/links.csv", encoding="utf8")))
    n = len(rows) // 2
    pick = [(1, "present links"), (3, "straight plates,\nnothing between"), (4, "straight plates and\naluminium tube")]
    f, ax = plt.subplots(1, 2, figsize=(7.2, 2.3), sharex=True, sharey=True)
    for a, k, t in zip(ax, (0, n), ("present length", "links 30 % longer")):
        for y, (i, _) in enumerate(pick):
            r = rows[k + i]
            u, v = float(r["upper_mm"]), float(r["fore_mm"])
            a.barh(-y, u, .55, color="#2a78d6")
            a.barh(-y, v, .55, left=u + .05, color="#e07b2a")
            end = u + v
            if not i - 1:
                lo, hi = float(rows[k + 2]["both_mm"]), float(rows[k]["both_mm"])
                a.plot([lo, hi], [-y, -y], color="#222", lw=1.2, marker="|", ms=9)
                end = hi
            a.text(end + .25, -y, f"{u + v:.1f} mm", va="center")
        a.set(title=t, xlabel="drop of the tool with 2 kg (mm)", yticks=[0, -1, -2], yticklabels=[q[1] for q in pick], xlim=(0, 13.5))
        a.tick_params(axis="y", length=0)
    ax[1].text(5.2, -1.62, "upper arm", color="#222")
    ax[1].text(10.6, -1.62, "forearm", color="#222")
    ax[1].plot([4.7], [-1.55], "s", color="#2a78d6")
    ax[1].plot([10.1], [-1.55], "s", color="#e07b2a")
    f.tight_layout()
    f.savefig(OUT / "closed_links.svg")


if __name__ == "__main__":
    sys.exit(figure(HOME / sys.argv[2]) if sys.argv[1:2] == ["figure"] else main())
