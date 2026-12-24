"""The search of tools/design_direct.py in four rounds (one run): stop with 2 kg, load, price as the colour; the reBot (square) and the three new arms (stars) -> search_rounds_direct.png"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

D = Path(__file__).resolve().parents[1] / "docs/design-validation"
d, n = json.load(open(D / "design_direct.json")), json.load(open(D / "new_arm.json"))
plt.rcParams.update({"font.family": "Arial", "font.size": 14, "axes.edgecolor": "#BFC3C8", "axes.spines.top": False, "axes.spines.right": False})
run = d["runs"][int(sys.argv[2]) if len(sys.argv) > 2 else 0]
cm = LinearSegmentedColormap.from_list("p", ["#A9CCF2", "#3B7DC4", "#0B2A55"])
f, ax = plt.subplots(1, 4, figsize=(13.2, 3.75), sharey=True, layout="constrained")
for a, (g, ids) in zip(ax, run["groups"].items()):
    P = [run["arms"][str(i)] for i in ids]
    ok = [p for p in P if p["allowed"]]
    no = [p for p in P if not p["allowed"]]
    s = a.scatter([p["stop"] for p in ok], [p["load"] for p in ok], c=[p["price"] for p in ok], cmap=cm, vmin=900, vmax=2400, s=62, edgecolor="white", lw=.7)
    a.plot(d["rebot"]["stop2_mm"], d["rebot"]["load_kg"], "s", ms=11, color="#1A1A1A", zorder=5)
    if not ok:
        a.text(.5, .5, "no arm\nrespects all limits", transform=a.transAxes, ha="center", va="center", color="#5F6368")
    if g == list(run["groups"])[-1]:
        for k, m in (("same price", "1"), ("strong", "2"), ("cheap", "3")):
            x, y = n[k]["stop"]["2"][1], n[k]["load_kg"]
            a.plot(x, y, "o", ms=17, color="#B01E2D", mec="white", mew=1.2, zorder=6)
            a.text(x, y, m, color="white", ha="center", va="center", fontsize=11, fontweight="bold", zorder=7)
    a.set(xlim=(55, 135), ylim=(1.8, 5), xlabel="stop with 2 kg (mm)")
    a.set_title(f"Round {g}: {len(ok)} of 96 allowed", fontsize=15, fontweight="bold")
    a.grid(color="#ECEEF0", lw=.8)
    a.set_axisbelow(True)
    print("round", g, "allowed", len(ok), "median price", np.median([p["price"] for p in ok]) if ok else None, "outside", sum(not (55 <= p["stop"] <= 135 and 1.8 <= p["load"] <= 5) for p in ok))
ax[0].set_ylabel("load at 0.6 m (kg)")
cb = f.colorbar(s, ax=ax, pad=.01, aspect=16)
cb.set_label("price of six motors ($)")
cb.outline.set_visible(False)
f.savefig(Path(sys.argv[1]) / "search_rounds_direct.png", dpi=170)
