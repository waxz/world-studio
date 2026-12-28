"""step_time.png from the runs beside it: python examples/bench_long_line/results/chart.py"""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

here = Path(__file__).parent
load = lambda name, sim: [r for r in json.loads((here / name).read_text())["runs"] if r["simulator"] == sim]  # noqa: E731
runs = [r for f in ("pc_rtx5060.json", "pc_rtx5060_loops_repeat.json") for r in load(f, "mujoco")]
runs += [r for f in ("pc_rtx5060_fixed.json", "pc_rtx5060_fixed_repeat.json") for r in load(f, "steel")]   # after the seam fix
fig, ax = plt.subplots(figsize=(7.5, 4.3), dpi=150)
for sim, name, color, mark in (("mujoco", "MuJoCo (processor, one core)", "#2a78d6", "o"), ("steel", "Steel (RTX 5060 laptop)", "#eb6834", "s")):
    rows = [w for r in runs if r["simulator"] == sim for w in r["rows"]]
    ax.scatter([w["parcels"] for w in rows], [w["step_ms"] for w in rows], s=22, color=color, marker=mark, edgecolor="white", linewidth=0.6, label=name)
ax.axhline(4, color="#52514e", lw=1, ls="--")
ax.text(5, 4.08, "4 ms: real time's limit", color="#52514e", fontsize=9)
ax.set(xlabel="Parcels on the line", ylabel="Time a step takes (ms)", xlim=(0, 640), ylim=(0, 6.2))
ax.set_title("Time a step takes as the line fills (1, 2 and 3 loops)", loc="left", fontsize=11)
ax.grid(axis="y", color="#e5e4e0", lw=0.7)
ax.set_axisbelow(True)
ax.spines[["top", "right"]].set_visible(False)
ax.legend(frameon=False, loc="lower right")
fig.tight_layout()
fig.savefig(here / "step_time.png")
