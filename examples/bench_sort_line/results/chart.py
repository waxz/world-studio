"""step_time.png from the runs beside it: python examples/bench_sort_line/results/chart.py"""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

here = Path(__file__).parent
runs = [r for f in sorted(here.glob("*.json")) for r in json.loads(f.read_text())["runs"]]
fig, axes = plt.subplots(1, 2, figsize=(9, 3.9), dpi=150, sharey=True)
for ax, sim, title in zip(axes, ("mujoco", "steel"), ("MuJoCo (one processor core), two runs", "Steel (RTX 5060 laptop), two runs")):
    for project, name, color, mark in (("bench_long_line", "the loop (bench_long_line)", "#2a78d6", "o"), ("bench_sort_line", "this line, wheels at its end", "#eb6834", "s")):
        rows = [w for r in runs if r["simulator"] == sim and r["project"] == project for w in r["rows"]]
        ax.scatter([w["parcels"] for w in rows], [w["step_ms"] for w in rows], s=24, color=color, marker=mark, edgecolor="white", linewidth=0.6, label=name)
    ax.axhline(4, color="#52514e", lw=1, ls="--")
    ax.set(xlabel="Parcels on the line", xlim=(0, 200), ylim=(0, 4.4))
    ax.set_title(title, loc="left", fontsize=10)
    ax.grid(axis="y", color="#e5e4e0", lw=0.7)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].text(4, 4.06, "4 ms: real time's limit", color="#52514e", fontsize=9)
axes[0].set_ylabel("Time a step takes (ms)")
axes[0].legend(frameon=False, loc="upper left", bbox_to_anchor=(0, 0.9))
fig.tight_layout()
fig.savefig(here / "step_time.png")
