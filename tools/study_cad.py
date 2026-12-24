"""What published robot-arm CAD teaches: outer volume and density of closed makers' arms, parts, walls and link stiffness of open arms.
    python tools/study_cad.py        (needs the files of research/requirements/cad_sources.csv, read by tools/cad_parts.py)"""
import csv
import sys
from collections import defaultdict

import matplotlib
import numpy as np
import shapely

matplotlib.use("Agg")
import matplotlib.pyplot as plt

import exprec
from study_cad_fem import bar_check, mesh_step, stiffness, tube
from study_cad_shapes import CAD, HOME, arm_files, enclosed, load, outline, part_mesh, parts, second_moments, section, walls

OUT = HOME / "research/cad-lessons/figures"
AL = 2.68                                            # g/cm3, aluminium 5052
KIND = {"industrial": "#2a78d6", "collaborative": "#d9762b", "open": "#2f9e63"}
# own mass (kg), rated payload (kg), kind; sources in research/requirements/robots.csv and diligence_arms.csv
ARMS = {"FANUC LR Mate 200iD": (25, 7, "industrial"), "FANUC CRX-5iA": (25, 5, "collaborative"), "FANUC CRX-10iA/L": (40, 10, "collaborative"),
        "ABB IRB 1200-5/0.9": (54, 5, "industrial"), "ABB GoFa 5": (28, 5, "collaborative"), "UR5e": (20.6, 5, "collaborative")}
NICE = {"Base_SO101": "base", "Rotation_Pitch_SO101": "shoulder bracket", "Upper_arm_SO101": "upper arm", "Under_arm_SO101": "forearm", "Wrist_Roll_Follower_SO101": "wrist and fixed jaw"}
MOTOR = {"9-M-RS06": .621, "9-M-RS00": .310, "DM8009P_simplified": .930, "DM4340P_simplified": .375, "DM4340_simplified": .362, "DM4310_simplified": .300}


def closed_arms(x):
    rows = defaultdict(list)
    shapes = {a: [load(f) for f in F] for a, F in arm_files().items()}
    shapes["ABB GoFa 5"] = [part_mesh("abb_gofa", r) for r in parts("abb_gofa")[:7]]
    shapes["ABB GoFa 10"] = [part_mesh("abb_gofa", r) for r in parts("abb_gofa")[7:]]
    exact = [r["volume_cm3"] for r in parts("abb_gofa")]
    mine = [enclosed(m) for m in shapes["ABB GoFa 5"] + shapes["ABB GoFa 10"]]
    x.table("volume_check", dict(link=[r["file"][9:40] for r in parts("abb_gofa")], exact_cm3=exact, ray_cm3=mine), about=dict(ray_cm3="volume by the ray method used for all arms, 4 mm grid"))
    outs = {}
    for a, M in shapes.items():
        g, L = outline(M[2])
        if "KUKA" not in a:                             # drawn upright along z, second joint about y: x is the lifting direction; KUKA is drawn along x, so its sections are y, z already
            g = shapely.transform(g, lambda q: q[:, ::-1])
        outs[a] = g                                     # first coordinate along the joint axis, second in the lifting direction
        V, V4 = sum(enclosed(m) for m in M) / 1e3, sum(enclosed(m, need=4) for m in M) / 1e3
        kg, load_kg, kind = ARMS.get(a, (np.nan, np.nan, "collaborative" if "GoFa" in a else "industrial"))
        w, h = np.ptp(np.array(g.exterior.coords), 0)
        for k, v in dict(arm=a, kind=kind, mass_kg=kg, volume_l=V, volume_loose_l=V4, density=kg / V, upper_arm_mm=L, axis_mm=w, lift_mm=h, round_mm=2 * np.sqrt(g.area / np.pi)).items():
            rows[k].append(v)
    x.table("closed_arms", rows, units=dict(mass_kg="kg", volume_l="L", density="kg/L"),
            about=dict(volume_l="volume inside the outer skin, base included", volume_loose_l="same, counting points enclosed in only 4 of 6 directions (upper bound)", axis_mm="size of the upper arm's middle section along the second joint's axis", lift_mm="its size in the lifting direction (the plane in which joint 2 moves the arm)", round_mm="diameter of a circle with the area of the upper arm's middle section", upper_arm_mm="longest size of the upper-arm body"))
    return rows, outs


def group(name, r):
    n, t = r["name"], " ".join(q for q in r["places"][0]["trail"])
    if n in MOTOR:
        return "motors"
    if n.startswith(("7-", "CB", "SCB", "HNTP")) or "Screw" in n or "Nut" in n or "Tapping" in n:
        return "screws and nuts"
    if "BEARING" in n.upper() or "ZZ" in n:
        return "bearings"
    if name == "rebot_rs":
        return "printed" if "3D_Printed" in t else "bought" if "Purchase" in t else "metal"
    if name == "openarm":
        return "metal" if n[0] == "J" and "cover" not in n and n[1].isdigit() else "printed" if "cover" in n or "cable" in n else "other"
    return "other"


def open_arms(x):
    rows = defaultdict(list)
    for name, arm, half in (("rebot_rs", "reBot B601-RS", 1), ("openarm", "OpenArm 2.0 (one arm)", 2)):
        G = defaultdict(lambda: [0, 0, 0.])
        for r in parts(name):
            g = group(name, r)
            G[g][0] += 1
            G[g][1] += r["count"] / half
            G[g][2] += MOTOR[r["name"]] * r["count"] / half if g == "motors" else r["volume_cm3"] * r["count"] / half / 1e3 * (AL if g == "metal" else np.nan)
        for g, (k, n, kg) in sorted(G.items()):
            for c, v in dict(arm=arm, group=g, designs=k, pieces=n, mass_kg=kg).items():
                rows[c].append(v)
    x.table("open_arms", rows, units=dict(mass_kg="kg"), about=dict(designs="different parts", pieces="parts in one arm", mass_kg="motors: data sheet; metal: exact volume x 2.68 kg/L (aluminium 5052); other groups are not given a mass"))
    return rows


def wall_table(x):
    P = CAD / "parol6/STL"
    R = {r["name"]: r for r in parts("rebot_rs")}
    O = {r["name"]: r for r in parts("openarm")}
    S = {r["places"][0]["trail"][-2] if r["name"] == "SOLID" and len(r["places"][0]["trail"]) > 1 else r["name"]: r for r in parts("so101") if r["volume_cm3"] > 50}
    J = [("reBot", "upper-arm plate", "machined plate", part_mesh("rebot_rs", R["2-LINK-2_3"])), ("reBot", "forearm plate", "machined plate", part_mesh("rebot_rs", R["2-LINK-3_4-L"])),
         ("reBot", "motor cup, shoulder", "machined", part_mesh("rebot_rs", R["2-RSM2-STATOR-2"])), ("reBot", "base housing", "printed", part_mesh("rebot_rs", R["1-RSM1-STATOR-1"])),
         ("OpenArm", "elbow bracket J4_A", "bent sheet", part_mesh("openarm", O["J4_A"])), ("OpenArm", "wrist bracket J6_A", "bent sheet", part_mesh("openarm", O["J6_A"])), ("OpenArm", "shoulder block J1_A", "machined", part_mesh("openarm", O["J1_A"])),
         ("PAROL6", "upper arm", "printed", load(P / "UPPER_ARM/Upper_arm.STL")), ("PAROL6", "elbow", "printed", load(P / "ELBOW/Elbow_part.STL")), ("PAROL6", "J1 shaft", "printed", load(P / "SHOULDER/J1_rotation_shaft.STL"))]
    J += [("SO-101", NICE.get(k.split(" v")[0], k), "printed", part_mesh("so101", r)) for k, r in S.items()]
    rows = defaultdict(list)
    for a, n, how, m in J:
        w = walls(m)
        for c, v in dict(arm=a, part=n, made=how, median_mm=np.median(w), p10_mm=np.quantile(w, .1), p90_mm=np.quantile(w, .9), volume_cm3=abs(m.volume) / 1e3).items():
            rows[c].append(v)
    x.table("walls", rows, units=dict(median_mm="mm", p10_mm="mm", p90_mm="mm"), about=dict(median_mm="thickness met by the inward normal at 4,000 points spread over the surface; 10 % of the surface has less than p10"))
    return rows


def plates(x):
    """reBot's upper arm: two plates against a closed tube of the same outside size, both held and moved over the joint discs"""
    p, L, r = CAD / "rebot/hardware/reBot_B601_RS/Metal_Parts/2-LINK-2_3.step", 236., 33.
    held, moved = (lambda X: np.hypot(X[0], X[1]) < r), (lambda X: np.hypot(X[0] - L, X[1]) < r)
    rows = defaultdict(list)

    def add(name, K, cm3, dofs):
        C = np.linalg.inv(K)
        for c, v in dict(design=name, mass_g=cm3 * AL, y_mm_100N=C[1, 1] * 100, z_mm_100N=C[2, 2] * 100, twist_mrad_10Nm=C[3, 3] * 1e4 * 1e3, unknowns=dofs).items():
            rows[c].append(v)

    Q, mid = np.kron(np.eye(4), np.diag([1., -1, -1])), -29.75      # the second plate is the first turned by 180 degrees; the arm's middle plane lies 29.75 mm below the plate's origin
    spots = lambda X: np.min([np.hypot(X[0] - u, X[1] - w) for u, w in ((93, 19), (143, 19), (118, -7))], 0) < 4.5
    tip = (lambda X: moved(X), (L, 0, mid))
    for size in (5., 3.):
        P, T, v = mesh_step(p, size)
        K, n = stiffness(P, T, held, tip, (spots, (118, 0, mid)))
        both = K + Q @ K @ Q.T                                       # the middles of the two plates tied to each other: a perfectly stiff spacer
        add(f"two plates, stiff spacer, mesh {size:.0f} mm", np.linalg.inv(np.linalg.inv(both)[:6, :6]), 2 * v / 1e3, n)
        K, n = stiffness(P, T, held, tip)
        add(f"two plates, no spacer, mesh {size:.0f} mm", K + Q[:6, :6] @ K @ Q[:6, :6], 2 * v / 1e3, n)
    P, T, w = mesh_step(None, 5., (-33.5, -14., 0., 303., 40., 3.))
    K, n = stiffness(P, T, held, tip)
    add("two straight strips 40 x 3 mm, no spacer", K + Q[:6, :6] @ K @ Q[:6, :6], 2 * w / 1e3, n)
    same = 2 * v / 1e3
    a, b = 67., 65.5
    t = min(np.arange(.5, 3, .01), key=lambda t: abs((a * b - (a - 2 * t) * (b - 2 * t)) * 303 / 1e3 - same))
    for name, w in ((f"closed tube, same mass, wall {t:.2f} mm", t), ("closed tube, wall 2 mm", 2.)):
        P, T, v = tube(-33.5, 269.5, a, b, w, 7.)
        K, n = stiffness(P, T, held, (moved, (L, 0, 0)))
        add(name, K, v / 1e3, n)
    x.table("upper_arm_stiffness", rows, units=dict(mass_g="g", y_mm_100N="mm", z_mm_100N="mm", twist_mrad_10Nm="mrad"),
            about=dict(y_mm_100N="tip movement for 100 N across the arm in the plane of motion", z_mm_100N="same, along the joint axis", twist_mrad_10Nm="tip turn about the arm's length for 10 N m"),
            note="aluminium, ideal grip over a 33 mm radius at both joints, elbow end free; screws and motors left out; stiff spacer = the three middle screw holes of both plates tied together rigidly")
    return rows


def discs(x):
    rows = defaultdict(list)
    for r in parts("faze_cyclo"):
        m = part_mesh("faze_cyclo", r)
        k = int(np.ptp(m.vertices, 0).argmin())
        n = np.eye(3)[k]
        g = section(m, m.bounds.mean(0), n)
        g = max(getattr(g, "geoms", [g]), key=lambda g: g.area)
        q = np.array(g.exterior.coords) - np.array(shapely_centre(g))
        a = np.unwrap(np.arctan2(q[:, 1], q[:, 0]))
        grid = np.linspace(a.min(), a.max(), 4096, endpoint=False)
        o = np.argsort(a)
        f = np.abs(np.fft.rfft(np.interp(grid, a[o], np.hypot(*q.T)[o])))
        f[:4] = 0
        rad = np.hypot(*q.T)
        for c, v in dict(disc=r["file"], lobes=int(f.argmax()), diameter_mm=2 * rad.max(), eccentricity_mm=(rad.max() - rad.min()) / 2, holes=str(r["holes"])).items():
            rows[c].append(v)
    x.table("cycloid_discs", rows, units=dict(diameter_mm="mm", eccentricity_mm="mm"), about=dict(lobes="strongest harmonic of the outline"))
    return rows


def shapely_centre(g):
    c = shapely.minimum_bounding_circle(g).centroid
    return c.x, c.y


def figures(closed, outs, wall, stiff):
    OUT.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "none", "font.family": "sans-serif"})
    f, ax = plt.subplots(figsize=(6.6, 2.6))
    I = sorted((i for i, d in enumerate(closed["density"]) if d == d), key=lambda i: closed["density"][i])
    ax.barh(range(len(I)), [closed["density"][i] for i in I], .6, color=[KIND[closed["kind"][i]] for i in I])
    for k, i in enumerate(I):
        ax.text(closed["density"][i] + .02, k, f'{closed["density"][i]:.2f}   ({closed["mass_kg"][i]:g} kg in {closed["volume_l"][i]:.0f} L)', va="center", color="#333")
    ax.set_yticks(range(len(I)), [closed["arm"][i] for i in I])
    ax.set_xlabel("own mass / volume inside the outer skin (kg/L)")
    ax.set_xlim(0, 2.5)
    ax.legend([plt.Rectangle((0, 0), 1, 1, color=KIND[k]) for k in ("industrial", "collaborative")], ["industrial", "collaborative"], frameon=False, loc="lower left", bbox_to_anchor=(0, 1), ncols=2)
    f.savefig(OUT / "density.svg", bbox_inches="tight")
    names = ["ABB IRB 1200-5/0.9", "KUKA KR 6 R900 sixx", "FANUC LR Mate 200iD", "ABB GoFa 5", "FANUC CRX-5iA", "UR5e"]
    f, A = plt.subplots(1, 7, figsize=(9.2, 2.5), sharex=True, sharey=True)
    R = {r["name"]: r for r in parts("rebot_rs")}["2-LINK-2_3"]
    for ax, n in zip(A, names + ["reBot B601-RS"]):
        if n in outs:
            q = np.array(outs[n].exterior.coords)
            q = q - (q.min(0) + q.max(0)) / 2
            c = KIND[closed["kind"][closed["arm"].index(n)]]
            ax.fill(*q.T, color=c, alpha=.25, lw=0)
            ax.plot(*q.T, color=c, lw=1.2)
        else:
            for k in (0, 1):
                m = part_mesh("rebot_rs", R, k)
                g = section(m, [98, 0, 0], [1, 0, 0])
                for p in getattr(g, "geoms", [g]):
                    y, z = np.array(p.exterior.coords).T[:2]
                    ax.fill(z, y - 145, color=KIND["open"])
        ax.set_aspect("equal")
        ax.set_title(n.replace(" ", "\n", 1).replace("-5/0.9", "").replace(" sixx", ""), fontsize=9)
        ax.set_axis_off()
    A[0].plot([-50, 50], [-85, -85], color="#333", lw=1.5)
    A[0].text(0, -90, "100 mm", ha="center", va="top", fontsize=9)
    A[0].set_ylim(-115, 85)
    A[0].annotate("", (-100, 45), (-100, -45), arrowprops=dict(arrowstyle="->", color="#333"))
    A[0].text(-108, 0, "lifting direction", rotation=90, ha="right", va="center", fontsize=8)
    f.savefig(OUT / "sections.svg", bbox_inches="tight")
    f, ax = plt.subplots(figsize=(6.6, 4.3))
    n = len(wall["part"])
    c = {"printed": "#2f9e63", "bent sheet": "#d9762b", "machined": "#2a78d6", "machined plate": "#2a78d6"}
    for k in range(n):
        y = n - 1 - k
        ax.plot([wall["p10_mm"][k], wall["p90_mm"][k]], [y, y], color=c[wall["made"][k]], lw=2, alpha=.5)
        ax.plot(wall["median_mm"][k], y, "o", color=c[wall["made"][k]], ms=6)
        ax.annotate(f'{wall["median_mm"][k]:.1f}', (wall["median_mm"][k], y), (0, 4), textcoords="offset points", ha="center", fontsize=8, color="#333")
    ax.set_yticks(range(n)[::-1], [f"{a}: {p}" for a, p in zip(wall["arm"], wall["part"])])
    ax.set_xlabel("wall thickness (mm): dot = median, line = 10 % to 90 % of the surface")
    ax.set_xlim(0, 30)
    ax.legend([plt.Line2D([], [], marker="o", color=c[k]) for k in ("printed", "bent sheet", "machined")], ["printed plastic", "bent aluminium sheet", "machined aluminium"], frameon=False, loc="lower left", bbox_to_anchor=(0, 1), ncols=3)
    f.savefig(OUT / "walls.svg", bbox_inches="tight")


def main():
    with exprec.run("study-cad", question="What do the published CAD files of robot arms show about their construction, and how do two separate link plates compare with a closed tube?",
                    inputs=[HOME / "research/requirements/cad_sources.csv", *(CAD / f"_parsed/{n}.json" for n in ("rebot_rs", "openarm", "so101", "abb_gofa", "faze_cyclo"))],
                    settings=dict(aluminium_g_cm3=AL, volume_grid_mm=4, wall_points=4000)) as x:
        b, n = bar_check()
        x.table("solver_check", dict(case=["stretch", "bending, wide side", "bending, thin side", "twist"], fem_over_theory=b), note=f"bar 200 x 20 x 10 mm, {n} unknowns")
        closed, outs = closed_arms(x)
        op, wall, st, cy = open_arms(x), wall_table(x), plates(x), discs(x)
        figures(closed, outs, wall, st)
        S = dict(zip(st["design"], zip(st["y_mm_100N"], st["twist_mrad_10Nm"])))
        a, b, c, d = (S[k] for k in ("two plates, no spacer, mesh 3 mm", "two plates, stiff spacer, mesh 3 mm", "two straight strips 40 x 3 mm, no spacer", next(k for k in S if "same mass" in k)))
        x.finding(f"The 15 mm jog in reBot's upper-arm plates makes the pair {a[0] / c[0]:.0f} times softer in the plane of motion and {a[1] / c[1]:.0f} times softer in twist than straight strips, if nothing ties the middles of the plates.")
        x.finding(f"A stiff spacer between the middles makes the pair {a[1] / b[1]:.0f} times stiffer in twist but only {a[0] / b[0]:.1f} times in the plane of motion; a closed tube of the same mass would be {b[0] / d[0]:.0f} times stiffer than the pair with spacer, with a wall of only 0.83 mm.")
        for t in (closed, op, wall, st, cy):
            print("|".join(t))
            for r in zip(*t.values()):
                print(" | ".join(f"{v:.3g}" if isinstance(v, float) else str(v)[:60] for v in r))
        print("solver", b)


def pictures():
    """rendered views of the open-licence CAD (reBot, OpenArm, Faze4)"""
    import pyvista as pv
    pv.OFF_SCREEN = True
    C = {"motors": "#33363d", "metal": "#c3ccd6", "printed": "#5fb98a", "bearings": "#d9a62b", "screws and nuts": "#777777", "bought": "#8a8f99", "other": "#c3ccd6"}

    def shot(file, items, view, size, zoom=1.35):
        q = pv.Plotter(off_screen=True, window_size=size)
        q.set_background("white")
        for V, F, c in items:
            q.add_mesh(pv.make_tri_mesh(V, F), color=c, smooth_shading=False, specular=.2)
        q.view_vector(*view)
        q.camera.zoom(zoom)
        q.enable_anti_aliasing("ssaa")
        q.screenshot(OUT / file)
        q.close()

    def items(name, keep=lambda r, q: True, colour=None):
        for r in parts(name):
            d = np.load(CAD / f"_parsed/{name}/{r['mesh']}")
            for q in r["places"]:
                if len(d["f"]) and keep(r, q):
                    M = np.array(q["pose"])
                    yield d["v"] @ M[:, :3].T + M[:, 3], d["f"], (colour or (lambda r: None))(r) or C[group(name, r)]

    OUT.mkdir(parents=True, exist_ok=True)
    orange = lambda r: "#d9762b" if r["name"].startswith("2-LINK") else None
    shot("rebot_full.png", items("rebot_rs", colour=orange), ((1, .9, .8), (0, 0, 1)), (1300, 1000))
    shot("rebot_metal.png", items("rebot_rs", lambda r, q: group("rebot_rs", r) != "printed", orange), ((1, .9, .8), (0, 0, 1)), (1300, 1000))
    shot("rebot_plate.png", items("rebot_rs", lambda r, q: r["name"] in ("2-LINK-2_3", "1-SPACE-UP") and "Link3" not in " ".join(q["trail"]), orange), ((.5, -1, .55), (0, 0, 1)), (1300, 700))
    shot("openarm.png", items("openarm", lambda r, q: "mir" not in " ".join(q["trail"]) and "pedestal" not in " ".join(q["trail"]) and group("openarm", r) != "printed" and "chest" not in r["name"]), ((1, .5, .7), (0, 1, 0)), (700, 1300), 1.15)
    d = [np.load(CAD / f"_parsed/faze_cyclo/{r['mesh']}") for r in parts("faze_cyclo")]
    k = [np.ptp(q["v"], 0).argmin() for q in d]
    V = [np.roll(q["v"] - q["v"].mean(0), 2 - j, axis=1) + [95 * i, 0, 0] for i, (q, j) in enumerate(zip(d, k))]
    shot("cycloid.png", [(v, q["f"], "#5fb98a") for v, q in zip(V, d)], ((.1, -.55, 1), (0, 1, 0)), (1400, 520), 1.9)


if __name__ == "__main__":
    sys.exit(pictures() if sys.argv[1:] == ["pictures"] else main())
