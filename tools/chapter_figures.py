"""The figures of research/arm-codesign/4a, 4b, 4c from the saved results."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

R = Path(__file__).resolve().parents[1]
D, M = R / "docs/design-validation", R / "research/arm-codesign/media"
J = lambda n: json.loads((D / n).read_text())  # noqa: E731
BLUE, RED, GREY, INK = "#1F5FA8", "#B01E2D", "#B9BEC6", "#222222"
plt.rcParams.update({"font.family": "Arial", "font.size": 11, "axes.spines.top": False, "axes.spines.right": False})


def mounts():
    f, ax = plt.subplots(1, 2, figsize=(10, 4.3), layout="constrained")
    L, c, F = 1.0, .24, .95
    for a, base in zip(ax, (False, True)):
        for t1, col, al in ((np.radians(75), GREY, .55), (np.radians(20), "#8A9099", 1)):
            t2 = np.radians(-25)                                               # the forearm keeps its direction in both poses
            A, B = np.zeros(2), L * np.array([np.cos(t1), np.sin(t1)])
            T = B + F * np.array([np.cos(t2), np.sin(t2)])
            a.plot(*np.c_[A, B, T], color=col, lw=13, solid_capstyle="round", solid_joinstyle="round", alpha=al * .75, zorder=1)
            if base:
                cr = c * np.array([np.cos(t2 + 1.9), np.sin(t2 + 1.9)])
                a.plot(*np.c_[A, A + cr], color=RED, lw=4, alpha=al, zorder=4), a.plot(*np.c_[B, B + cr], color=RED, lw=4, alpha=al, zorder=4)
                a.plot(*np.c_[A + cr, B + cr], color=RED, lw=2.5, alpha=al, zorder=3)
                a.plot(*np.c_[A + cr, B + cr], "o", color="white", mec=RED, mew=2, ms=8, alpha=al, zorder=5)
            else:
                n = .1 * np.array([-np.sin(t1), np.cos(t1)])
                for s in (1, -1):
                    a.plot(*np.c_[A + s * n, B + s * n], color=BLUE, lw=2.5, alpha=al, zorder=3)
                k = A + .1 * np.array([np.cos(t2 - t1 + 1.2), np.sin(t2 - t1 + 1.2)])
                a.plot(*np.c_[A, k], color=BLUE, lw=3, alpha=al, zorder=5)
            a.plot(*B, "o", color=INK, ms=7, alpha=al, zorder=6)
        a.plot(0, 0, "o", color=INK, ms=9, zorder=7)
        a.fill_between([-.35, .35], -.42, -.3, color="#D5D8DC")
        a.plot([0, 0], [-.3, -.02], color="#D5D8DC", lw=16, zorder=0)
        a.set(xlim=(-.5, 2.0), ylim=(-.45, 1.3), aspect="equal")
        a.axis("off")
        a.set_title("B  Motor on the base side: the red crank\nkeeps its direction when only the upper arm moves" if base else "A  Motor on the upper arm: its blue mark\nturns when only the upper arm moves", fontsize=12, loc="left", color=RED if base else BLUE, fontweight="bold")
    f.savefig(M / "linkage_mounts.png", dpi=150)


def springs():
    S = J("spring_model.json")["size"]
    f, ax = plt.subplots(1, 2, figsize=(10, 3.9), sharey=True, layout="constrained")
    for a, g, t, mk in ((ax[0], False, "reBot RS", "fitted to the arm"), (ax[1], True, "Elbow motor on the base side", "fitted to the arm")):
        X = [s for s in S if s["base_side"] == g]
        k = [s["K"] for s in X]
        a.plot(k, [s["full_worst"] for s in X], "-o", color=RED, lw=2, ms=6)
        a.plot(k, [s["empty_worst"] for s in X], "-o", color=BLUE, lw=2, ms=6)
        a.axhline(11, color="#666", lw=1, ls="--")
        a.text(*((k[-1], 11.3) if g else (0, 9.4)), "all day: 11 N m", ha="right" if g else "left", color="#555", fontsize=10)
        a.text(k[0] + .2, X[0]["full_worst"] + (1 if g else -.2), "  with 2 kg", color=RED, fontweight="bold", va="bottom")
        a.text(k[0] + (-.2 if g else .2), 3.2 if g else X[0]["empty_worst"] + .6, "empty hand" if g else "  empty hand", color=BLUE, fontweight="bold")
        a.axvline(X[3]["K"], color="#CCC", lw=1, zorder=0)
        a.text(X[3]["K"] + .1, .3, " " + mk, color="#777", fontsize=9.5)
        a.set_title(t, loc="left", fontweight="bold", fontsize=12)
        a.set_xlabel("torque of the shoulder spring (N m)")
        a.grid(axis="y", color="#ECEEF0")
        a.set_ylim(0, 30)
    ax[0].set_ylabel("largest holding torque of\nthe shoulder motor (N m)")
    f.savefig(M / "spring_size.png", dpi=150)


def seven():
    S = J("seven_joints.json")
    f, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained", gridspec_kw=dict(width_ratios=[1.5, 1]))
    for i, (n, t) in enumerate((("reBot, 7 joints, RS00", "7 joints, small motor\n(RS00, 14 N m)"), ("reBot, 7 joints, RS06", "7 joints, strong motor\n(RS06, 36 N m)"))):
        lo, mid, hi = (S[n][k]["p50"] for k in ("least", "start", "best"))
        ax[0].plot([lo, hi], [i, i], color=BLUE, lw=9, solid_capstyle="round", alpha=.35)
        ax[0].plot(mid, i, "o", color=BLUE, ms=11)
        for v, w, ha in ((lo, "worst elbow", "right"), (hi, "best elbow", "left")):
            ax[0].text(v + (.15 if ha == "left" else -.15), i, f"{w}\n{v:.1f} kg", ha=ha, va="center", fontsize=10)
        ax[0].text(mid, i + .2, f"random {mid:.1f}", ha="center", fontsize=10, color=BLUE)
    ax[0].set_yticks([0, 1], ["7 joints, small motor\n(RS00, 14 N m)", "7 joints, strong motor\n(RS06, 36 N m)"])
    ax[0].set(xlim=(.7, 9.2), ylim=(-.5, 1.6), xlabel="load at the same tool pose, typical task (kg)")
    ax[0].set_title("The elbow position decides the load", loc="left", fontweight="bold", fontsize=12)
    r = S["reach"]
    ax[1].bar([0, 1], [r["six_pct"], r["seven_pct"]], color=[GREY, BLUE], width=.55)
    for x, v in enumerate((r["six_pct"], r["seven_pct"])):
        ax[1].text(x, v + .7, f"{v:.0f} %", ha="center", fontweight="bold")
    ax[1].set_xticks([0, 1], ["reBot,\n6 joints", "reBot,\n7 joints"])
    ax[1].set(ylim=(0, 34), yticks=[])
    ax[1].spines["left"].set_visible(False)
    ax[1].set_title("Random tool poses it can reach", loc="left", fontweight="bold", fontsize=12)
    f.savefig(M / "seven_joints.png", dpi=150)


mounts(), springs(), seven()
