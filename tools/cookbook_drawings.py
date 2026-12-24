"""Schematic drawings of the arm-design cookbook (no data): parts of an arm, joint layouts, good and bad details, order of assembly.
    python tools/cookbook_drawings.py"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

OUT = Path(__file__).resolve().parents[1] / "research/cookbook/figures"
BLUE, ORANGE, GREEN, DARK, METAL = "#2a78d6", "#d9762b", "#2f9e63", "#333333", "#c9d3de"
plt.rcParams.update({"font.size": 9, "svg.fonttype": "path", "font.family": "sans-serif"})


def save(f, n):
    OUT.mkdir(parents=True, exist_ok=True)
    f.savefig(OUT / n, bbox_inches="tight")
    plt.close(f)


def blank(ax, x, y):
    ax.set(xlim=x, ylim=y, aspect="equal")
    ax.axis("off")


def link(ax, a, b, w, c=METAL):
    a, b = np.array(a, float), np.array(b, float)
    n = (b - a)[::-1] * [-1, 1] / np.linalg.norm(b - a) * w / 2
    ax.add_patch(Polygon([a + n, b + n, b - n, a - n], fc=c, ec=DARK, lw=1))


def note(ax, text, at, to, **k):
    ax.annotate(text, at, to, arrowprops=dict(arrowstyle="-", color="#888", lw=.8, shrinkB=0), fontsize=8.5, color=DARK, va="center", **k)


def anatomy():
    f, ax = plt.subplots(figsize=(6.6, 3.4))
    blank(ax, (-2.2, 11.2), (-.4, 6.6))
    ax.add_patch(Rectangle((-1.1, 0), 2.2, .35, fc="#8a8f99", ec=DARK))
    link(ax, (0, .35), (0, 2), 1.1)
    s, e, w, t = (0, 2.2), (2.6, 5.4), (6.3, 4.6), (7.9, 3.6)
    link(ax, s, e, .75), link(ax, e, w, .6), link(ax, w, t, .45)
    for p, r in ((s, .62), (e, .52), (w, .4)):
        ax.add_patch(Circle(p, r, fc="#3b3f47", ec=DARK)), ax.add_patch(Circle(p, .12, fc="white"))
    ax.plot([7.75, 8.3], [3.3, 2.75], color=DARK, lw=3), ax.plot([8.1, 8.65], [3.75, 3.2], color=DARK, lw=3)
    ax.add_patch(Rectangle((8.2, 2.35), .75, .75, fc=ORANGE, ec=DARK))
    ax.annotate("", (8.57, 1.1), (8.57, 2.3), arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=2))
    ax.text(8.75, 1.5, "weight of the load", fontsize=8.5, color=DARK)
    note(ax, "base, bolted to the table", (-.9, .2), (2.2, .2), ha="left")
    note(ax, "shoulder: carries everything", (.6, 2.2), (2.2, 1.9), ha="left")
    note(ax, "upper arm (a link)", (1.1, 4.0), (-.4, 4.8), ha="right")
    note(ax, "elbow: motor, gear, bearings", (2.6, 5.9), (3.6, 6.35), ha="left")
    note(ax, "forearm", (4.6, 5.2), (5.4, 5.7), ha="left")
    note(ax, "wrist: two or three small joints", (6.6, 4.8), (7.2, 5.1), ha="left")
    note(ax, "gripper and tool point", (8.3, 3.5), (9.0, 4.0), ha="left")
    ax.annotate("", (8.57, .95), (0, .95), arrowprops=dict(arrowstyle="<->", color=BLUE, lw=1.3))
    ax.text(4.5, 1.05, "horizontal distance = lever arm", color=BLUE, fontsize=8.5, ha="center")
    save(f, "anatomy.svg")


def bearing(ax, x, y, w=.35, h=.45):
    for s in (1, -1):
        ax.add_patch(Rectangle((x - w / 2, y + s * .75 - h / 2), w, h, fc="#e9c46a", ec=DARK, lw=.8))
        ax.add_patch(Circle((x, y + s * .75), .13, fc="white", ec=DARK, lw=.8))


def joint_layouts():
    f, A = plt.subplots(1, 3, figsize=(7.2, 2.5))
    for ax in A:
        blank(ax, (-2.6, 2.6), (-2.3, 2.3))
    ax = A[0]
    ax.set_title("one short bearing:\ntilts easily", fontsize=9)
    ax.add_patch(Rectangle((-1.9, -1), 1.2, 2, fc="#3b3f47", ec=DARK)), ax.add_patch(Rectangle((-.7, -.5), 2.1, 1, fc=METAL, ec=DARK))
    bearing(ax, -.35, 0), ax.add_patch(Rectangle((1.0, -.5), .5, 2.4, fc=ORANGE, ec=DARK, alpha=.8))
    ax = A[1]
    ax.set_title("two bearings far apart,\nload between them", fontsize=9)
    ax.add_patch(Rectangle((-2.2, -1), 1.0, 2, fc="#3b3f47", ec=DARK)), ax.add_patch(Rectangle((-1.2, -.5), 3.1, 1, fc=METAL, ec=DARK))
    bearing(ax, -.95, 0), bearing(ax, 1.6, 0)
    ax.add_patch(Rectangle((0.05, -.5), .5, 2.4, fc=ORANGE, ec=DARK, alpha=.8))
    ax.annotate("", (1.6, -1.45), (-.95, -1.45), arrowprops=dict(arrowstyle="<->", color=BLUE)), ax.text(.33, -1.9, "span", color=BLUE, ha="center")
    ax = A[2]
    ax.set_title("one crossed roller bearing:\nshort, takes tilt", fontsize=9)
    ax.add_patch(Rectangle((-1.9, -1), 1.2, 2, fc="#3b3f47", ec=DARK))
    for s in (1, -1):
        ax.add_patch(Rectangle((-.7, s * 1.35 - .35), .8, .7, fc="#e9c46a", ec=DARK, lw=.8))
        ax.add_patch(Polygon([(-.3, s * 1.35 + .25), (-.05, s * 1.35), (-.3, s * 1.35 - .25), (-.55, s * 1.35)], fc="white", ec=DARK, lw=.8))
    ax.add_patch(Rectangle((-.7, -1), 1.3, 2, fc=METAL, ec=DARK)), ax.add_patch(Rectangle((.6, -1), .5, 2.9, fc=ORANGE, ec=DARK, alpha=.8))
    f.text(.5, -.02, "black: motor     grey: shaft     yellow: bearing     orange: link that carries the load", ha="center", fontsize=8.5, color=DARK)
    save(f, "joints.svg")


def details():
    f, A = plt.subplots(2, 3, figsize=(7.2, 4.6))
    A = A.ravel()
    for ax in A:
        blank(ax, (0, 10), (0, 6.4))
        ax.text(2.3, -.1, "poor", color="#b03a2e", ha="center", fontsize=9, weight="bold"), ax.text(7.6, -.1, "good", color=GREEN, ha="center", fontsize=9, weight="bold")
    t = lambda ax, s: ax.set_title(s, fontsize=9)
    ax = A[0]
    t(ax, "milled pocket:\nround the corners")
    for x, r in ((.3, 0), (5.6, .7)):
        ax.add_patch(Rectangle((x, 1), 4, 4, fc=METAL, ec=DARK))
        ax.add_patch(FancyBboxPatch((x + .6 + r, 1.6 + r), 2.8 - 2 * r, 2.8 - 2 * r, boxstyle=f"round,pad={r},rounding_size={r}" if r else "square,pad=0", fc="white", ec=DARK))
    ax = A[1]
    t(ax, "bent sheet:\nhole away from the bend")
    for x, h in ((.4, .75), (5.7, 2.1)):
        ax.plot([x, x, x + 3.6], [5, 1.3, 1.3], color=METAL, lw=9, solid_joinstyle="round")
        ax.plot([x + h - .25, x + h + .25], [1.3, 1.3], color="white", lw=9, solid_capstyle="butt")
    ax = A[2]
    t(ax, "printed part:\nlayers along the pull")
    for x, along in ((1.2, False), (6.4, True)):
        ax.add_patch(Rectangle((x, 1.2), 2, 3.4, fc="#bfe3d0", ec=DARK))
        for k in np.linspace(.3, .9 * (2 if along else 3.4), 7):
            ax.plot(*(([x + k] * 2, [1.2, 4.6]) if along else ([x, x + 2], [1.2 + k] * 2)), color=GREEN, lw=.8)
        ax.annotate("", (x + 1, 5.9), (x + 1, 4.7), arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.8)), ax.annotate("", (x + 1, .3), (x + 1, 1.1), arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.8))
    ax = A[3]
    t(ax, "steel screw in aluminium:\n2 diameters deep")
    for x, d in ((1.2, .7), (6.3, 2.6)):
        ax.add_patch(Rectangle((x - .6, 1), 3.4, 3, fc=METAL, ec=DARK)), ax.add_patch(Rectangle((x - .6, 4), 3.4, .7, fc="#e6ebf0", ec=DARK))
        ax.add_patch(Rectangle((x + .65, 4 - d), .9, d + .7, fc="#777", ec=DARK, hatch="---")), ax.add_patch(Rectangle((x + .3, 4.7), 1.6, .8, fc="#777", ec=DARK))
    ax = A[4]
    t(ax, "two locating pins:\none hole, one slot")
    for x, slot in ((.4, 0), (5.7, 1)):
        ax.add_patch(Rectangle((x, 1.4), 3.8, 3, fc=METAL, ec=DARK)), ax.add_patch(Circle((x + .8, 2.9), .38, fc="white", ec=DARK)), ax.add_patch(Circle((x + .8, 2.9), .33, fc=BLUE))
        ax.add_patch(FancyBboxPatch((x + 2.95 - .25 * slot, 2.9 - .01), .5 * slot + .01, .02, boxstyle="round,pad=.38", fc="white", ec=DARK) if slot else Circle((x + 2.95, 2.9), .38, fc="white", ec=DARK))
        ax.add_patch(Circle((x + 2.95, 2.9), .33, fc=BLUE))
    ax = A[5]
    t(ax, "cable at a joint:\nfree loop, both ends held")
    for x, loop in ((.3, 0), (5.6, 1)):
        ax.add_patch(Rectangle((x, 2.5), 1.6, .8, fc=METAL, ec=DARK)), ax.add_patch(Rectangle((x + 2.5, 2.5), 1.6, .8, fc=METAL, ec=DARK)), ax.add_patch(Circle((x + 2.05, 2.9), .6, fc="#3b3f47"))
        u = np.linspace(0, 1, 60)
        y = 3.55 + (1.9 * np.sin(np.pi * u) ** 1.2 if loop else .12 * np.sin(np.pi * u))
        ax.plot(x + .5 + 3.1 * u, y, color=ORANGE, lw=2.2)
        if loop:
            for k in (.5, 3.6):
                ax.add_patch(Rectangle((x + k - .2, 3.25), .4, .5, fc=BLUE))
    f.subplots_adjust(hspace=.5, wspace=.12)
    save(f, "details.svg")


if __name__ == "__main__":
    anatomy(), joint_layouts(), details()
