"""Load against distance for five open arms, from a run of study_arm_limits.py.
    python tools/arm_limits_figure.py research/experiments/<run>"""
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.size": 9, "svg.fonttype": "path", "font.family": "sans-serif", "axes.spines.top": False, "axes.spines.right": False})
INK = "#333333"
ARMS = {"reBot B601-RS": ("#2a78d6", "o"), "OpenArm 2.0": ("#d9762b", "s"), "Faze4": ("#1b9e77", "^"), "PAROL6": ("#7a3fa0", "D"), "SO-101, 12 V": ("#c2407a", "v")}
R = list(csv.DictReader(open(Path(sys.argv[1]) / "raw/curve.csv", encoding="utf8")))
f, axs = plt.subplots(1, 2, figsize=(7.4, 3.1), sharey=True)
for ax, k, t in zip(axs, ("rated_kg", "peak_kg"), ("Held continuously (rated torque)", "Held for seconds (peak torque)")):
    for a, (c, m) in ARMS.items():
        r = [q for q in R if q["arm"] == a and float(q["share"]) >= .5]
        ax.plot([float(q["distance_m"]) for q in r], [float(q[k]) for q in r], color=c, lw=2, marker=m, ms=5, mec="white", mew=.8, label=a, clip_on=False, zorder=3)
    ax.plot(.65, 3, "*", ms=13, color=INK, mec="white", zorder=4, label="required in case 1")
    ax.set_title(t, fontsize=9.5, loc="left", color=INK)
    ax.set(xlim=(.15, .8), ylim=(0, 4.6), xlabel="horizontal distance from the shoulder axis, m")
    ax.grid(color="#e8e8e8", lw=.7), ax.set_axisbelow(True)
axs[0].set_ylabel("load at the tool, kg")
h, l = axs[0].get_legend_handles_labels()
f.legend(h, l, loc="upper center", ncol=6, frameon=False, fontsize=8, bbox_to_anchor=(.5, 1.07), handletextpad=.4, columnspacing=1.2)
f.tight_layout()
f.savefig(Path(__file__).resolve().parents[1] / "research/report/figures/v12_limits.svg", bbox_inches="tight")
