"""Figure of the cookbook's case study: what the motors hold for ever and for seconds against the makers' payloads.
    python tools/open_arms_figure.py research/experiments/<run>"""
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.size": 9, "svg.fonttype": "path", "font.family": "sans-serif", "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False})
BAR, CLAIM, INK = "#2a78d6", "#d9762b", "#333333"
R = list(csv.DictReader(open(Path(sys.argv[1]) / "raw/claims.csv", encoding="utf8")))
arms = list(dict.fromkeys(r["arm"] for r in R))
f, ax = plt.subplots(figsize=(7.2, 2.9))
for y, a in enumerate(arms[::-1]):
    r = [q for q in R if q["arm"] == a]
    r = [q for q in r if q["compared_at"] == r[0]["compared_at"]] if a.startswith("reBot") else r
    lo, hi = float(r[0]["hold_kg"]), float(r[0]["short_kg"])
    ax.barh(y, hi - lo, left=lo, height=.38, color=BAR, alpha=.45, label="between rated and peak torque" if not y else None)
    ax.barh(y, lo, height=.38, color=BAR, label="held at rated torque" if not y else None)
    for q in r:
        ax.plot(float(q["claim_kg"]), y, "D", ms=8, color=CLAIM, mec="white", mew=1.2, label="maker's or shop's payload" if not y and q is r[0] else None)
    ax.text(-.12, y, f"{a}\n" + ("at 70 % of the reach" if r[0]["compared_at"].startswith("70") else "at full reach"), ha="right", va="center", color=INK, fontsize=8.5)
ax.set(xlim=(0, 6.5), yticks=[], xlabel="load at the tool, kg")
ax.grid(axis="x", color="#e5e5e5", lw=.7), ax.set_axisbelow(True)
f.legend(loc="upper center", ncol=3, frameon=False, fontsize=8.5, bbox_to_anchor=(.55, 1.07))
f.savefig(Path(__file__).resolve().parents[1] / "research/cookbook/figures/open_arms.svg", bbox_inches="tight")
