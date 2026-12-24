"""Two charts of the search with three goals and limits (tools/design_six.py, the run that found design B):
  search_rounds.png   the group of 96 at four rounds: stop, load, and the price as the colour; arms that break a limit are grey crosses
  search_all.png      the last group on all its measures, one line per arm, the better end up, with the limits; the current arm and designs A, B, C marked
~/.venv/bin/python tools/search_charts.py docs/group-meeting/media"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager as fm  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

for f in ("arial.ttf", "arialbd.ttf"):
    if Path("/mnt/c/Windows/Fonts", f).exists():
        fm.fontManager.addfont(f"/mnt/c/Windows/Fonts/{f}")
        plt.rcParams["font.family"] = "Arial"
D = Path(__file__).resolve().parents[1] / "docs/design-validation"
OUT = Path(sys.argv[1])
INK, RED, GREY = "#1A1A1A", "#B01E2D", "#9AA0A6"
plt.rcParams.update({"font.size": 14, "axes.edgecolor": "#BFC3C8", "text.color": INK, "axes.labelcolor": INK, "axes.spines.top": False, "axes.spines.right": False})
O, F = json.loads((D / "design_six.json").read_text()), json.loads((D / "design_six_checked.json").read_text())["chosen"]
H = {**O["runs"][F["equal"]["seed"]], "limits": O["limits"]}
K = {k: i for i, k in enumerate(H["keys"])}
A = np.array([[np.nan if v is None else v for v in a] for a in H["arms"]], float)
now = O["today"]


def at(c):
    R = O["runs"][c["seed"]]
    i = next(int(i) for i, d in R["designs"].items() if d == c["design"])
    print("found in round", i // 96 + 1)
    return dict(zip(R["keys"], R["arms"][i]))


B, C = at(F["equal"]), at(F["stop first"])
cm = LinearSegmentedColormap.from_list("price", ["#A9CCF2", "#3B7DC4", "#0B2A55"])
fig, ax = plt.subplots(1, 4, figsize=(13.2, 3.75), sharey=True, layout="constrained")
for a, g in zip(ax, (0, 9, 29, len(H["groups"]) - 1)):
    P = A[H["groups"][g]]
    ok = P[:, K["violation"]] == 0
    a.scatter(P[~ok, K["stop_mm"]], P[~ok, K["load_kg"]], marker="x", s=34, color="#B9BDC2", lw=1.5)
    s = a.scatter(P[ok, K["stop_mm"]], P[ok, K["load_kg"]], c=P[ok, K["price"]], cmap=cm, vmin=1000, vmax=1800, s=62, edgecolor="white", lw=.7)
    a.plot(now["stop_mm"], now["load_kg"], "s", ms=10, color=INK)
    if g == len(H["groups"]) - 1:
        a.plot(B["stop_mm"], B["load_kg"], "*", ms=21, color=RED, mec="white", mew=1)
    a.set(xlim=(8, 62), ylim=(0, 4), xticks=(10, 20, 30, 40, 50, 60), xlabel="distance to stop (mm)")
    a.set_title(f"Round {g + 1}: {int(ok.sum())} of 96 allowed", fontsize=15, fontweight="bold")
    a.grid(color="#ECEEF0", lw=.8)
    a.set_axisbelow(True)
    print("round", g + 1, "allowed", int(ok.sum()), "off the chart", int(np.sum(~((P[:, K["stop_mm"]] <= 62) & (P[:, K["load_kg"]] <= 4)))), "best load", np.nanmax(P[ok, K["load_kg"]]) if ok.any() else None, "best stop", np.nanmin(P[ok, K["stop_mm"]]) if ok.any() else None)
print("median price", [float(np.median(A[H["groups"][g], K["price"]])) for g in (0, 9, 29, len(H["groups"]) - 1)])
ax[0].set_ylabel("load at 0.6 m (kg)")
cb = fig.colorbar(s, ax=ax, pad=.01, aspect=16)
cb.set_label("price of six motors ($)")
cb.outline.set_visible(False)
fig.savefig(OUT / "search_rounds.png", dpi=170)

AX = [("load_kg", "Load\n(kg)", 1, "{:.1f}", 2.0), ("stop_mm", "Distance\nto stop (mm)", -1, "{:.0f}", None), ("price", "Price of six\nmotors ($)", -1, "{:,.0f}", None), ("reach_level_m", "Longest\nreach (m)", 1, "{:.3f}", .75), ("push_hard_n", "Smallest force\nit feels (N)", -1, "{:.1f}", H["limits"]["push"]), ("arm_kg", "Weight of\nthe arm (kg)", -1, "{:.1f}", H["limits"]["kg"])]
Adesign = dict(load_kg=3.0, stop_mm=20.47, price=1533.6, reach_level_m=.786, push_hard_n=5.93, arm_kg=4.82)     # design A in the same coarse score (tools/design_task.py prints it)
G = A[H["groups"][-1]]
L = {"Current arm": (now, INK), "Design A": (Adesign, "#1F5FBF"), "Design C": (C, "#C77700"), "Design B": (B, RED)}
fig, a = plt.subplots(figsize=(13.2, 5.0), layout="constrained")
rng = [(2.0, 3.8), (12, 39), (800, 2100), (.745, .795), (4.9, 6.1), (4.0, 4.9)]
for j, (k, *_) in enumerate(AX):
    v = np.r_[G[:, K[k]], [x[0][k] for x in L.values()]]
    print(k, "of the lines", v.min(), v.max())
    bad = not (rng[j][0] <= v.min() and v.max() <= rng[j][1])
    if bad:
        print("OUTSIDE", k)
u = lambda j, v: (v - rng[j][0]) / (rng[j][1] - rng[j][0]) if AX[j][2] > 0 else (rng[j][1] - v) / (rng[j][1] - rng[j][0])  # noqa: E731
xs = range(len(AX))
for r in G:
    a.plot(xs, [u(j, r[K[k]]) for j, (k, *_) in enumerate(AX)], color="#C9CDD2", lw=1, alpha=.75, zorder=1)
for n, (d, c) in L.items():
    a.plot(xs, [u(j, d[k]) for j, (k, *_) in enumerate(AX)], color=c, lw=4.2 if n == "Design B" else 2.8, marker="o", ms=8, label=n, zorder=4 if n == "Design B" else 3)
for j, (k, lab, sgn, fmt, lim) in enumerate(AX):
    a.plot([j, j], [0, 1], color=INK, lw=1.3, zorder=2)
    top, bot = (rng[j][1], rng[j][0]) if sgn > 0 else (rng[j][0], rng[j][1])
    a.text(j, 1.03, fmt.format(top), ha="center", va="bottom", fontsize=14, fontweight="bold")
    a.text(j, -.03, fmt.format(bot), ha="center", va="top", fontsize=14)
    a.text(j, 1.14, lab, ha="center", va="bottom", fontsize=15, fontweight="bold")
    if lim is not None and 0 <= u(j, lim) <= 1:
        a.plot([j - .1, j + .1], [u(j, lim)] * 2, color=RED, lw=3, zorder=5)
        a.text(j + .12, u(j, lim), "limit", color=RED, va="center", fontsize=13, fontweight="bold")
    print(k, rng[j], "limit at", None if lim is None else round(u(j, lim), 2))
a.set(xlim=(-.35, 5.35), ylim=(-.12, 1.42))
a.axis("off")
a.annotate("", (-.3, .98), (-.3, .02), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2))
a.text(-.34, .5, "better", rotation=90, ha="right", va="center", fontsize=15, fontweight="bold")
fig.legend(loc="outside lower center", ncol=4, frameon=False, fontsize=15)
fig.savefig(OUT / "search_all.png", dpi=170)
