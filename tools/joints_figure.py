"""Figure of a study-joints run: how much of the friction grip each screw joint uses, and how a motor flange turns before it slides.  python tools/joints_figure.py RUN OUT.svg"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

run, out = Path(sys.argv[1]), sys.argv[2]


def table(n):
    with open(next((run / "raw").glob(f"{n}*.csv")), encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    i = next(k for k, r in enumerate(rows) if r and not r[0].startswith("#"))
    head = [h.split(" (")[0].split(" [")[0] for h in rows[i]]
    return [dict(zip(head, r)) for r in rows[i + 1:]]


plt.rcParams.update({"font.size": 8, "svg.fonttype": "path", "font.family": "DejaVu Sans"})
fig, ax = plt.subplots(1, 2, figsize=(7.6, 2.9), gridspec_kw=dict(width_ratios=[1.15, 1], wspace=.32))
hold = [r for r in table("screw_hold") if r["grade"] == "A2-70"]
name = {"elbow bracket to forearm plate": "elbow bracket to\nforearm plate, 4 × M3", "motor face J2": "shoulder motor face,\n6 × M4 + 3 pins", "motor face J3": "elbow motor face,\n6 × M4 + 3 pins",
        "motor face J4": "wrist motor face,\n6 × M3", "motor J2 to upper-arm plates": "shoulder motor to\nplates, 12 × M3"}
for k, w in enumerate(name):
    for dy, st, c in ((-.18, "2 kg at rest", "#2a78d6"), (.18, "motor peak", "#eb6834")):
        v = float(next(r["share"] for r in hold if r["where"] == w and r["state"] == st))
        ax[0].barh(k + dy, v, .32, color=c, label={"2 kg at rest": "2 kg, arm at rest", "motor peak": "motor at peak torque"}[st] if not k else None)
        ax[0].text(v + .04, k + dy, f"{v:.2f}", va="center", color="#333", bbox=dict(fc="white", ec="none", pad=.6), zorder=3)
ax[0].axvline(1, color="#222", lw=1)
ax[0].text(1.03, 4.62, "friction limit", va="center", color="#222")
ax[0].set(yticks=range(5), yticklabels=list(name.values()), xlim=(0, 2.8), ylim=(4.85, -.5), xlabel="screw force / friction grip")
ax[0].set_title("stainless screws, friction 0.15", fontsize=8.5)
ax[0].legend(frameon=False, loc="lower right", bbox_to_anchor=(1, .1))
fl = [r for r in table("flanges") if r["flange"] == "RS06 face, 6 x M4" and r["load"] == "torque"]
for case, c, lab, xy in (("A2-70, no pins", "#4a3aa7", "stainless, no pins", "o"), ("8.8, no pins", "#eda100", "class 8.8, no pins", "s"), ("A2-70, 3 tight pins", "#1baf7a", "stainless, 3 tight pins", "^")):
    q = [(float(r["load_Nm"]), float(r["turn_mrad"])) for r in fl if r["case"] == case and r["holds"] == "1"]
    ax[1].plot(*zip(*[(0, 0)] + q), "-" + xy, ms=4.5, lw=1.8, color=c, label=lab)
ax[1].axvline(36, color="#888", lw=.8, ls="--")
ax[1].text(36.6, .03, "motor peak", color="#555")
ax[1].legend(frameon=False, loc="upper left")
ax[1].set(xlabel="torque (N m)", ylabel="bracket turns on the motor (mrad)", xlim=(0, 53), ylim=(0, 1.35))
ax[1].set_title("shoulder motor face, contact model", fontsize=8.5)
for a in ax:
    a.spines[["top", "right"]].set_visible(False)
fig.savefig(out, bbox_inches="tight")
fig.savefig(str(Path(out).with_suffix(".png")), dpi=130, bbox_inches="tight")
