"""The figures of a drive-design study (worldstudio/study.py), drawn from results.json alone: a bar chart of the key metrics per condition and the trapped
hand's force against time (equation against simulation). Journal style (serif text, panel letters, captions in the report), colour-blind safe
(Okabe-Ito, a fixed order)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

STYLE = {"font.family": "serif", "font.serif": ["STIXGeneral", "DejaVu Serif"], "mathtext.fontset": "stix", "font.size": 8.5, "axes.titlesize": 8.5, "axes.labelsize": 8.5,
         "xtick.labelsize": 7.5, "ytick.labelsize": 7.5, "legend.fontsize": 7.5, "axes.linewidth": 0.7, "xtick.direction": "out", "ytick.direction": "out",
         "xtick.major.width": 0.7, "ytick.major.width": 0.7, "lines.linewidth": 1.4, "savefig.dpi": 200}

INK = {"all_qdd": "#0072B2", "hybrid": "#E69F00", "all_high": "#009E73"}
PALETTE = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#56B4E9", "#CC79A7", "#8c564b", "#555555"]     # Okabe-Ito, fixed order
GRID = "#d0d0d0"
_ROLE: dict = {}
_LABEL: dict = {}


def _col(name: str) -> str:
    if name in _ROLE:
        return _ROLE[name]
    return INK["hybrid"] if name.startswith("hybrid") else "#999999"


def _style(ax, grid="both"):
    if grid:
        ax.grid(True, axis=grid, color=GRID, lw=0.5, alpha=0.8)
        ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def _letter(ax, i, text):
    ax.set_title(f"({'abcdefghijklmnopqrstuvwxyz'[i]}) {text}", loc="left", fontsize=8.5)


def draw_all(res: dict, folder: Path) -> dict:
    from worldstudio.study import METRICS

    folder = Path(folder)
    R = res["roles"]
    trio, shown = R["between"], R["shown"]
    _ROLE.clear()
    _LABEL.clear()
    _LABEL.update(res.get("labels") or {})
    if trio:
        _ROLE.update({trio[0]: INK["all_qdd"], trio[1]: INK["hybrid"], trio[2]: INK["all_high"]})
    rest = [c for c in PALETTE if c not in _ROLE.values()]
    for a in [x for x in shown if x not in _ROLE]:
        _ROLE[a] = rest.pop(0) if rest else "#555555"
    figs = {}
    with plt.rc_context(STYLE):
        _draw(res, folder, figs, shown, trio, METRICS)
    return {k: v for k, v in figs.items() if v}


# the key metrics of the bar figure: (key, short title, unit, higher is better)
KEY = [("moment_hardest", "Twist to back-drive the tool", "N·m", False),
       ("monitor_push", "Force for the monitor to trip", "N", False), ("clamp_peak", "Peak force on a trapped hand", "N", False),
       ("clamp_left", "Force left after the stop", "N", False), ("drive_mass", "Drive mass", "kg", False)]


def _draw(res, folder, figs, shown, trio, METRICS):
    ver = res.get("verification") or {}
    best_c, best_gap = None, -1.0
    for c in [x["name"] for x in res["spec"]["conditions"]]:
        by = {r["arch"]: r for r in res["runs"] if r["condition"] == c}
        sel = [by[a] for a in shown if a in by]
        if len(sel) >= 2:
            figs[f"bars_{c}"] = _bars(sel, c, folder)
        tr = [(r["arch"], r["clamp_traces"][0]) for r in ver.get("runs", []) if r["condition"] == c and r.get("clamp_traces")]
        if tr:
            pk = [t["peak"] for _, t in tr if t.get("peak")]
            gap = (max(pk) - min(pk)) / max(pk) if pk else 0.0
            if gap > best_gap:
                best_c, best_gap = (c, tr), gap
    runs_c = {c: [r for a in shown for r in res["runs"] if r["condition"] == c and r["arch"] == a] for c in [x["name"] for x in res["spec"]["conditions"]]}
    if all(r.get("payload_by_pose") for rs in runs_c.values() for r in rs) and any(runs_c.values()):
        figs["reach"] = _reach(runs_c, folder, res["spec"]["dynamic"]["accel"])
    if best_c:     # one trace figure: the condition where the designs differ most
        figs["clamp"] = _clamp(best_c[1], best_c[0], folder)


def _save(fig, path: Path) -> str:
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return f"figures/{path.name}"


def _lab(r) -> str:
    from worldstudio.study import arch_label

    return _LABEL.get(r["arch"]) or arch_label(r["arch"], r.get("k"))


def _name(a) -> str:
    return _LABEL.get(a, a)


def _f3(x):
    return "–" if x is None else f"{x:.3g}"


def _bars(runs, cond, folder):
    """The key metrics, one panel each: a horizontal bar per design (its median over the poses) with the value at its end; the best value in bold."""
    keys = [x for x in KEY if all(r["metrics"].get(x[0]) is not None for r in runs)]
    cols = 3
    rows_n = int(np.ceil(len(keys) / cols))
    n = len(runs)
    fig, axes = plt.subplots(rows_n, cols, figsize=(7.2, rows_n * (0.26 * n + 0.75)), sharey=True)
    axes = np.atleast_2d(axes)
    yy = np.arange(n)[::-1]
    for i, (ax, (k, title, unit, up)) in enumerate(zip(axes.flat, keys)):
        v = np.array([r["metrics"][k] for r in runs], dtype=float)
        best = v.max() if up else v.min()
        ax.barh(yy, v, height=0.68, color=[_col(r["arch"]) for r in runs], edgecolor="white", linewidth=0.8)
        top = v.max() if v.max() > 0 else 1.0
        for y, x in zip(yy, v):
            tie = abs(x - best) <= 0.01 * max(abs(best), 1e-12) and np.ptp(v) > 0.01 * top
            ax.text(x + 0.02 * top, y, f"{x:.3g}", va="center", ha="left", fontsize=7, fontweight="bold" if tie else "normal", color="#222222")
        ax.set_xlim(0, top * 1.28)
        ax.set_yticks(yy)
        ax.set_yticklabels([_lab(r) for r in runs])
        ax.set_ylim(-0.6, n - 0.4)
        ax.tick_params(axis="y", length=0)
        _letter(ax, i, f"{title}\n({unit}, {'higher' if up else 'lower'} is better)")
        ax.title.set_fontsize(7.5)
        _style(ax, grid="x")
        ax.spines["left"].set_visible(False)
    for ax in list(axes.flat)[len(keys):]:
        ax.axis("off")
    fig.tight_layout(h_pad=1.0, w_pad=1.2)
    return _save(fig, folder / f"bars_{cond}.png")


def _reach(runs_c, folder, accel):
    """The payload over the reach, one panel per condition: per design the 10th percentile of the poses at each reach (the rated payload, a line) and the
    band up to their median; reach in bins of equal width."""
    conds = [c for c, rs in runs_c.items() if rs]
    allr = np.concatenate([np.asarray(r["payload_by_pose"]["reach"]) for c in conds for r in runs_c[c]])
    edges = np.linspace(allr.min(), allr.max() + 1e-9, 9)
    mid = 0.5 * (edges[:-1] + edges[1:])
    fig, axes = plt.subplots(1, len(conds), figsize=(3.6 * len(conds), 2.8), sharey=True, squeeze=False)
    ls = ["-", (0, (5, 2)), (0, (1, 1.5)), "-.", (0, (3, 1, 1, 1))]
    for i, (ax, c) in enumerate(zip(axes[0], conds)):
        for j, r in enumerate(runs_c[c]):
            x = np.asarray(r["payload_by_pose"]["reach"])
            v = np.asarray(r["payload_by_pose"]["peak"], float)
            p10, med = [], []
            for lo, hi in zip(edges[:-1], edges[1:]):
                sel = (x >= lo) & (x < hi)
                p10.append(np.percentile(v[sel], 10) if sel.sum() >= 5 else np.nan)
                med.append(np.median(v[sel]) if sel.sum() >= 5 else np.nan)
            col = _col(r["arch"])
            ax.fill_between(mid, p10, med, color=col, alpha=0.13, lw=0)
            ax.plot(mid, p10, ls=ls[j % len(ls)], marker="o", ms=3, color=col, label=_lab(r))
        ax.set_xlabel("reach (m)")
        if i == 0:
            ax.set_ylabel(f"payload at {accel:g} m/s² (kg)")
        ax.set_ylim(bottom=0)
        if len(conds) > 1:
            _letter(ax, i, c)
        _style(ax)
    axes[0][0].legend(frameon=False, loc="upper right")
    fig.tight_layout()
    return _save(fig, folder / "reach.png")


def _clamp(traces, cond, folder):
    """The trapped hand at one pose: force against time, the closed-form equation (line) and the MuJoCo simulation of the whole arm (markers), per design;
    ticks where the monitor trips (▽) and where the stop acts (▼)."""
    fig, ax = plt.subplots(figsize=(5.2, 3.0))
    dashes = ["-", (0, (5, 2)), (0, (1, 1.5)), "-.", (0, (3, 1, 1, 1, 1, 1))]
    for i, (a, t) in enumerate(traces):
        c = _col(a)
        ax.plot(1e3 * np.asarray(t["equation"]["t"]), t["equation"]["F"], color=c, lw=1.4, ls=dashes[i % len(dashes)], label=_name(a), zorder=2 + i)
        ax.plot(1e3 * np.asarray(t["simulation"]["t"]), t["simulation"]["F"], "o", ms=2.6, color=c, mfc="none", mew=0.7)
        for key, mk in (("t_detect", "v"), ("t_stop", "v")):
            if t.get(key) is not None and t[key] <= t["equation"]["t"][-1] * 1.5:
                ax.plot([1e3 * t[key]], [0], mk, ms=5, color=c, mfc="white" if key == "t_detect" else c, clip_on=False, zorder=4)
    ax.plot([], [], "-", color="#555555", label="equation")
    ax.plot([], [], "o", ms=2.6, color="#555555", mfc="none", label="simulation (MuJoCo)")
    ax.set_xlabel("time from contact (ms)")
    ax.set_ylabel("force on the hand (N)")
    ax.set_ylim(bottom=0)
    ax.set_xlim(left=0)
    ax.legend(frameon=False, loc="lower right", ncol=1)
    _style(ax)
    fig.tight_layout()
    return _save(fig, folder / "clamp.png")
