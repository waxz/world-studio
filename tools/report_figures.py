"""Figures of research/report, drawn from the recorded raw data in research/experiments (no simulation).

Run:  wsl -e bash -lc 'cd ~/dev/world-studio && OMP_NUM_THREADS=1 ~/.venv/bin/python tools/report_figures.py'
Prints the numbers (with 95 % bootstrap ranges) that the report quotes."""
import json
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.ticker
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

ROOT = Path(__file__).resolve().parents[1]
EXP, OUT = ROOT / "research/experiments", ROOT / "research/report/figures"
BLACK, BLUE, ORANGE, GREEN, PINK, GREY = "#222222", "#0072B2", "#D55E00", "#009E73", "#CC79A7", "#8A8F98"  # Okabe and Ito
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "path",
                     "axes.titlesize": 9.5, "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False})
JOB = EXP / "20261223-134224_report-job-tasks/raw"


def save(fig, name):
    fig.savefig(OUT / f"{name}.svg", bbox_inches="tight", pad_inches=.03, metadata={"Date": None})
    plt.close(fig)


def paired(a, b, q, n=2000):
    """Change (%) of the q-percentile of b against a; the same poses are drawn for both (paired bootstrap)."""
    r, k = np.random.default_rng(1), len(a)
    i = r.integers(0, k, (n, k))
    x = 100 * (np.percentile(b[i], q, axis=1) / np.percentile(a[i], q, axis=1) - 1)
    return 100 * (np.percentile(b, q) / np.percentile(a, q) - 1), *np.percentile(x, [2.5, 97.5])


REACH, RANK, TOUCH = (EXP / f"{r}/raw" for r in ("20261223-131612_report-equal-reach", "20261223-131505_report-brake-ranking", "20261223-131443_report-touch"))
G = " (lengths as now)"


def distributions():
    """Load and stop over the tool tasks, today's arm and the base side with losses, at 100 and 85 % torque."""
    outer, zone = pd.read_csv(JOB / "outer.csv"), pd.read_csv(JOB / "tasks.csv")
    fig, ax = plt.subplots(1, 2, figsize=(6.6, 3.0), sharey=True)
    for arm, c in (("reBot RS", BLACK), ("base side, losses", ORANGE)):
        for x, t, col in ((ax[0], outer, "load_{}_kg"), (ax[1], zone, "stop_{}_mm")):
            for share, ls in ((100, "-"), (85, "--")):
                v = np.sort(t[t.arm == arm][col.format(share)].to_numpy())
                x.plot(v, 100 * np.arange(1, len(v) + 1) / len(v), color=c, ls=ls, lw=1.6, label=f"{'today' if c == BLACK else 'base side, losses'}, {share} % torque")
    ax[0].axvline(2, color=GREY, lw=.8); ax[0].text(1.85, 60, "2 kg", color="#555", fontsize=7.5, ha="right")
    ax[0].axhline(10, color=GREY, lw=.8, ls=":"); ax[1].axhline(90, color=GREY, lw=.8, ls=":")
    ax[0].text(7.9, 12, "10 % line: load $P$", color="#555", fontsize=7.5, ha="right"); ax[1].text(248, 84.5, "90 % line: $d_{90}$", color="#555", fontsize=7.5, ha="right")
    ax[0].set(xlim=(0, 8), xlabel="load the arm can move (kg)", ylabel="share of the tasks below (%)", title="Load, 0.55 to 0.65 m", ylim=(0, 100))
    ax[1].set(xlim=(0, 250), xlabel="stopping distance with 2 kg (mm)", title="Stop from 1 m/s, 0.3 to 0.65 m")
    fig.tight_layout(rect=(0, .07, 1, 1)); fig.legend(*ax[1].get_legend_handles_labels(), ncol=4, loc="lower center", fontsize=7.4); save(fig, "distributions")


def floor():
    """Stop of each arm at 85 and 100 % torque beside the floor of the gains (unlimited torque)."""
    z = pd.read_csv(JOB / "tasks.csv")
    rows = [("reBot RS", "today"), ("on the upper arm", "motor on the upper arm (A)"), ("base side", "motor on the base side (B)"), ("base side, losses", "B with losses"), ("base, losses, motor 4 J4340P", "B with losses, motor 4 J4340P")]
    fig, ax = plt.subplots(1, 2, figsize=(6.8, 2.7), sharey=True)
    for x, q, t in ((ax[0], 50, "Typical task (median)"), (ax[1], 90, "90 % of the tasks")):
        for i, (a, n) in enumerate(rows):
            g = z[z.arm == a]
            f, s, e = (np.percentile(g[c], q) for c in ("stop_floor_mm", "stop_100_mm", "stop_85_mm"))
            x.plot([f, e], [-i, -i], color="#C9CDD2", lw=2, zorder=1)
            for v, m, c, l in ((f, "|", BLACK, "floor of the gains"), (s, "o", BLUE, "100 % torque"), (e, "D", ORANGE, "85 % torque")):
                x.scatter(v, -i, marker=m, s=90 if m == "|" else 34, c=c, lw=2 if m == "|" else 0, zorder=3, label=l if i == 0 else None)
        x.set(xlim=(0, 185), xlabel="stopping distance with 2 kg (mm)", title=t, ylim=(-4.6, .6)); x.grid(axis="x", color="#ECEEF0", lw=.7); x.set_axisbelow(True)
    ax[0].set_yticks([-i for i in range(5)], [n for _, n in rows]); ax[0].tick_params(axis="y", length=0)
    fig.tight_layout(rect=(0, .08, 1, 1)); fig.legend(*ax[0].get_legend_handles_labels(), ncol=3, loc="lower center", fontsize=8); save(fig, "floor")


def ranking():
    """Every design's stop under two rules: only the brake model changed (left), only the load changed (right)."""
    t = pd.read_csv(RANK / "designs.csv")
    fig, ax = plt.subplots(1, 2, figsize=(6.6, 3.1))
    for x, a, b, la, lb, ti in ((ax[0], "brake_mm", "controller_mm", "proportional brake, 2 kg (mm)", "position controller, 2 kg (mm)", "Only the brake model changed"), (ax[1], "brake_empty_mm", "brake_mm", "proportional brake, empty hand (mm)", "proportional brake, 2 kg (mm)", "Only the load changed")):
        for s, c, m, l in (("random", GREY, "o", "random designs"), ("good", BLUE, "^", "last groups of the search")):
            g = t[t.set == s]
            r = np.corrcoef(g[a].rank(), g[b].rank())[0, 1]
            x.scatter(g[a], g[b], s=13, c=c, marker=m, lw=0, alpha=.75, label=f"{l}: {r:.2f}")
        x.set(xscale="log", yscale="log", xlabel=la, ylabel=lb, title=ti)
        for ax_ in (x.xaxis, x.yaxis):
            ax_.set_major_locator(matplotlib.ticker.FixedLocator([10, 20, 50, 100, 200, 500])); ax_.set_major_formatter(matplotlib.ticker.ScalarFormatter()); ax_.set_minor_locator(matplotlib.ticker.NullLocator())
        x.legend(fontsize=7.4, title="rank correlation", title_fontsize=7.4, loc="lower right", handletextpad=.1)
    fig.tight_layout(); save(fig, "ranking")


def stop_map():
    """The stop over the work space, from the maps of docs/design-validation/stop_map.json."""
    from matplotlib.colors import BoundaryNorm, ListedColormap
    D = json.load(open(ROOT / "docs/design-validation/stop_map.json"))["current arm"]["cells"]
    C, N = ListedColormap(["#DCE9F4", "#8FBBDA", "#2F7EBC", "#08306B"]), BoundaryNorm([0, 30, 50, 100, 1e6], 4)
    fig, A = plt.subplots(1, 3, figsize=(6.8, 2.6), sharey=True)
    for a, c, t in zip(A, D, ("empty hand", "1 kg", "2 kg")):
        Z = {}
        for i, j, v, n in c: Z.setdefault((i // 2, j // 2), []).append((v, n))
        g = np.full((max(k[1] for k in Z) + 1, max(k[0] for k in Z) + 1), np.nan)
        for (i, j), v in Z.items(): g[j, i] = np.average([x[0] for x in v], weights=[x[1] for x in v])
        a.pcolormesh(np.arange(g.shape[1] + 1) * .06, np.arange(g.shape[0] + 1) * .06, np.ma.masked_invalid(g), cmap=C, norm=N, edgecolors="white", linewidth=.3)
        a.set(aspect="equal", xlabel="distance (m)", xlim=(0, .9), ylim=(0, 1.08), title=t)
    A[0].set_ylabel("height (m)")
    h = [plt.Rectangle((0, 0), 1, 1, fc=C(i)) for i in range(4)]
    fig.tight_layout(rect=(0, .09, 1, 1)); fig.legend(h, ["below 30 mm", "30 to 50 mm", "50 to 100 mm", "above 100 mm"], ncol=4, loc="lower center", fontsize=8)
    save(fig, "stop_map")


def rounds():
    """Allowed arms of the last search after 20 and 80 rounds (seed 1 of 3)."""
    D = json.load(open(ROOT / "docs/design-validation/design_direct.json")); run = D["runs"][0]; b = D["rebot"]
    pick = json.load(open(ROOT / "docs/design-validation/new_arm.json"))
    fig, ax = plt.subplots(1, 2, figsize=(6.6, 2.9), sharex=True, sharey=True)
    for x, g in zip(ax, ("20", "80")):
        A = [run["arms"][str(i)] for i in run["groups"][g]]; A = [a for a in A if a["allowed"]]
        s = x.scatter([a["stop"] for a in A], [a["load"] for a in A], c=[a["price"] for a in A], cmap="cividis_r", vmin=900, vmax=3000, s=20, lw=.3, ec="#555")
        x.scatter(b["stop2_mm"], b["load_kg"], marker="s", c=ORANGE, s=42, zorder=4); x.annotate("reBot", (b["stop2_mm"], b["load_kg"]), (5, -11), textcoords="offset points", fontsize=8, color=ORANGE)
        x.set(xlabel="stop with 2 kg, $d_{90}$ (mm)", title=f"Round {g}: {len(A)} of 96 arms allowed")
        print("round", g, "allowed", len(A))
    ax[0].set_ylabel("load $P$ (kg)"); fig.tight_layout(rect=(0, 0, .9, 1)); cb = fig.colorbar(s, cax=fig.add_axes((.91, .2, .018, .65))); cb.set_label("price of six motors (USD)", fontsize=8)
    save(fig, "rounds")


def simulators():
    t = pd.read_csv(EXP / "20261224-014050_isaac-mujoco-equation/raw/stops.csv")
    fig, ax = plt.subplots(1, 2, figsize=(6.6, 3.0))
    for (case, g), c, m in zip(t.groupby("case", sort=False), (BLACK, GREY, BLUE, GREEN, ORANGE), "os^Dv"):
        ax[0].scatter(g.mujoco_mm, g.isaac_mm, s=9, c=c, marker=m, lw=0, alpha=.75, label=case)
        ax[1].scatter(g.isaac_mm, g.equation_vs_isaac_pct, s=9, c=c, marker=m, lw=0, alpha=.75)
    top = 1.05 * t.isaac_mm.max()
    ax[0].plot([0, top], [0, top], color="#555", lw=.8); ax[1].axhline(0, color="#555", lw=.8)
    ax[0].set(xlabel="stop in MuJoCo (mm)", ylabel="stop in Isaac Sim (mm)", title="Two simulators", xlim=(0, top), ylim=(0, top))
    ax[1].set(xlabel="stop in Isaac Sim (mm)", ylabel="equation minus Isaac Sim (%)", title="Our short equation", xlim=(0, top))
    ax[0].legend(fontsize=7.5, markerscale=1.8, handletextpad=.2, loc="upper left")
    fig.tight_layout(); save(fig, "simulators")
    e = t.isaac_vs_mujoco_pct.abs(), t.equation_vs_isaac_pct.abs()
    print("stops", len(t), "| Isaac vs MuJoCo |%| p95, max", np.percentile(e[0], 95).round(2), e[0].max().round(2), "| equation vs Isaac p95, max", np.percentile(e[1], 95).round(2), e[1].max().round(2))


def box(ax, x, y, w, h, title, body, c, fill="white", fs=7.):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=.12", fc=fill, ec=c, lw=1.3, zorder=1))
    ax.text(x + w / 2, y + h - .17, title, ha="center", va="top", fontsize=fs + .8, weight="bold", color=c)
    ax.text(x + w / 2, y + h - .72, body, ha="center", va="top", fontsize=fs, color="#222", linespacing=1.3)


def arrow(ax, a, b, c="#444", ls="-", rad=0.):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=10, color=c, lw=1.2, ls=ls, connectionstyle=f"arc3,rad={rad}", shrinkA=0, shrinkB=0))


def pipeline():
    fig, ax = plt.subplots(figsize=(7.6, 4.3)); ax.set(xlim=(0, 13.6), ylim=(0.5, 8.6)); ax.axis("off")
    box(ax, .1, 5.2, 3.0, 2.7, "1 Variables", "6 motors (17 types)\n4 lengths\n+ motor place with\n   base-side reaction\n+ spring", BLUE)
    box(ax, 3.6, 5.2, 3.0, 2.7, "2 Arm model", "mass, inertia, gravity\ncoupling matrix G\nspring torque\nlosses and friction", BLUE)
    box(ax, 7.1, 5.2, 3.0, 2.7, "3 Metrics", "load and stop,\nlimits at the motors,\nmany poses;\nfelt push, press,\nprice", BLUE)
    box(ax, 10.6, 5.2, 2.9, 2.7, "4 Search", "keep, mix and\nchange the best\narms (NSGA-II),\nseveral seeds", BLUE)
    for x in (3.1, 6.6, 10.1): arrow(ax, (x, 6.5), (x + .5, 6.5))
    ax.plot([12.05, 12.05, 1.6], [7.9, 8.08, 8.08], color="#444", lw=1.2); arrow(ax, (1.6, 8.08), (1.6, 7.9))
    ax.text(6.85, 8.12, "next round of arms", ha="center", va="bottom", fontsize=7.6, color="#444")
    box(ax, 10.6, 1.9, 2.9, 2.3, "5 Check finalists", "new, larger pose sets,\nfull MuJoCo stops,\nIsaac Sim, collisions", GREEN)
    box(ax, 7.1, 1.9, 3.0, 2.3, "6 Try to refute", "hand design, equal\nreach, all arms of\na part, errors drawn", GREEN)
    box(ax, 3.6, 1.9, 3.0, 2.3, "7 Bench test", "one joint with belt,\nlinkage and spring:\nloss, play, stiffness,\nfriction", ORANGE, "#FFF6EF")
    box(ax, .1, 1.9, 3.0, 2.3, "8 Real arm", "one change; the\nprediction is written\ndown before the\nmeasurement", ORANGE, "#FFF6EF")
    arrow(ax, (12.05, 5.2), (12.05, 4.2))
    for x in (10.6, 7.1, 3.6): arrow(ax, (x, 3.05), (x - .5, 3.05))
    arrow(ax, (5.1, 4.2), (5.1, 5.2), ORANGE, "--"); ax.text(5.25, 4.7, "measured values replace assumed ones", va="center", fontsize=7.6, color=ORANGE)
    for x, c, s in ((.2, BLUE, "search loop"), (3.7, GREEN, "calculated checks"), (7.9, ORANGE, "hardware, not done yet")):
        ax.plot([x, x + .5], [.95, .95], color=c, lw=3); ax.text(x + .7, .95, s, va="center", fontsize=7.8)
    save(fig, "pipeline")


def positioning():
    cols = ["motor type", "link length", "motor place", "spring", "wall, section", "controller gains", "stop or settling time", "felt push", "price", "arm built, tested"]
    rows = [("Park and Asada 1993, 1994 (a)", [0, 2, 2, 0, 0, 2, 2, 0, 0, 2]), ("Ravichandran et al. 2006 (a)", [0, 2, 0, 0, 0, 2, 0, 0, 0, 0]), ("Vermeulen and Wisse 2010 (a)", [0, 0, 0, 1, 0, 0, 0, 0, 0, 2]),
            ("Zhou, Bai and Hansen 2012", [2, 2, 0, 0, 0, 0, 0, 0, 0, 1]), ("Zhou and Bai 2015", [2, 2, 0, 0, 2, 0, 0, 0, 0, 1]), ("Gulec and Ertugrul 2023 (a)", [2, 0, 0, 0, 2, 0, 0, 0, 0, 0]),
            ("Mohammad et al. 2024", [0, 2, 0, 0, 0, 0, 0, 2, 0, 0]), ("Marchal et al. 2024 (a)", [0, 0, 0, 2, 0, 0, 0, 0, 0, 2]), ("Gingras et al. 2025", [1, 1, 1, 0, 0, 0, 0, 0, 0, 1]), ("Bahari et al. 2026", [2, 2, 2, 0, 0, 0, 0, 0, 2, 0]),
            ("our searches so far", [2, 2, 2, 0, 2, 0, 2, 2, 2, 0]), ("planned here", [2, 2, 2, 2, 0, 0, 2, 2, 2, 1])]
    n = len(rows) - 2
    fig, ax = plt.subplots(figsize=(6.8, 4.1))
    for i, (name, v) in enumerate(rows):
        y = -i - (.5 if i >= n else 0); c = ORANGE if i >= n else BLUE
        ax.text(-.7, y, name, ha="right", va="center", fontsize=8, weight="bold" if i >= n else "normal")
        ax.plot([-.5, len(cols) - .5], [y - .5] * 2, color="#E3E5E8", lw=.6)
        for j, s in enumerate(v):
            if s == 2: ax.scatter(j, y, s=58, c=c, zorder=3)
            elif s == 1: ax.scatter(j, y, s=58, fc="white", ec=c, lw=1.5, zorder=3)
            else: ax.scatter(j, y, s=4, c="#B8BDC4", zorder=3)
    for j, s in enumerate(cols): ax.text(j, .75, s, ha="left", va="bottom", fontsize=7.6, rotation=38, rotation_mode="anchor")
    ax.set(xlim=(-4.9, 10.8), ylim=(-12.1, 3.0)); ax.axis("off"); save(fig, "positioning")


if __name__ == "__main__":
    distributions(); floor(); ranking(); stop_map(); rounds(); simulators(); pipeline(); positioning()
