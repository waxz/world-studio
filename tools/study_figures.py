"""Figures of report versions 7 and 8 (files v7_*.svg; version 6 files v6_*.svg are kept), drawn from recorded raw data only (nothing is calculated anew except shares and percentiles).
Run: wsl -e bash -lc 'cd /mnt/c/Users/axdev/dev/world-studio; OMP_NUM_THREADS=1 PYTHONPATH=tools ~/.venv/bin/python tools/study_figures.py'"""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

ROOT = Path(__file__).resolve().parents[1]
EXP, OUT, REQ = ROOT / "research/experiments", ROOT / "research/report/figures", ROOT / "research/requirements"
BLACK, BLUE, ORANGE, GREEN, PINK, GREY, SKY = "#222222", "#0072B2", "#D55E00", "#009E73", "#CC79A7", "#8A8F98", "#A9D3EE"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "path", "axes.titlesize": 9.5, "axes.titleweight": "bold", "axes.titlelocation": "left", "legend.frameon": False})
raw = lambda run, t: pd.read_csv(EXP / run / "raw" / f"{t}.csv")  # noqa: E731
DEMAND, EXAMPLE, RANK, CASE = "20261223-145538_study-demand", "20261223-152311_study-example", "20261223-152013_study-ranking", "20261223-161432_study-case-bench"
REACH, SETREACH, HAND, SKETCH = "20261223-163034_study-reach-single", "20261223-163124_study-reach-sets", "20261223-162623_study-byhand", "20261223-163806_study-sketch"


def save(fig, name):
    fig.savefig(OUT / f"v7_{name}.svg", bbox_inches="tight", pad_inches=.03, metadata={"Date": None})
    plt.close(fig)


def chain():
    S = [("1 Introduction", "Application areas\nand barriers", "problem statement"), ("2 Requirements", "Mass, distance,\nforce, cycle time", "requirement table"), ("3 Existing arms", "Comparison with\nthe requirements", "market gaps"), ("4 Case definition", "Baseline arm, tasks\nand limits", "requirements R1-R6"),
         ("5 Formulation", "From task to\njoint demand", "limits per motor"), ("6 Related work", "Known solutions\nand open questions", "design variables"), ("7-8 Calculation", "Effect of each design\nchange", "configurations"), ("9-10 Validation", "Claim and tests on\nhardware", "test of the claim")]
    fig, ax = plt.subplots(figsize=(8.4, 3.6))
    ax.set(xlim=(0, 13.7), ylim=(.35, 6.4))
    ax.axis("off")
    P = [(i * 3.45, 3.75) for i in range(4)] + [(i * 3.45, .75) for i in range(4)]
    for k, ((t, q, o), (x, y)) in enumerate(zip(S, P)):
        c = ORANGE if k == 7 else BLUE if k < 4 else GREEN
        ax.add_patch(FancyBboxPatch((x, y), 2.95, 2.0, boxstyle="round,pad=0,rounding_size=.12", fc="#FFF6EF" if k == 7 else "white", ec=c, lw=1.4))
        ax.text(x + .12, y + 1.72, t, fontsize=8.2, weight="bold", color=c, va="center")
        ax.text(x + .12, y + 1.02, q, fontsize=7.6, va="center")
        ax.text(x + .12, y + .27, "output: " + o, fontsize=6.8, va="center", color="#555")
    ar = lambda a, b, **k: ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=10, lw=1.2, color=k.get("c", "#444"), ls=k.get("ls", "-"), connectionstyle=k.get("cs", "arc3")))  # noqa: E731
    for y in (4.75, 1.75):
        for i in range(3):
            ar((i * 3.45 + 2.95, y), (i * 3.45 + 3.45, y))
    ax.plot([11.8, 11.8, 1.5], [3.75, 3.35, 3.35], color="#444", lw=1.2)
    ar((1.5, 3.35), (1.5, 2.75))
    ax.plot([13.3, 13.55, 13.55, 13.3], [1.75, 1.75, 6.1, 6.1], color=ORANGE, lw=1.2, ls="--")
    ax.plot([13.3, 1.5], [6.1, 6.1], color=ORANGE, lw=1.2, ls="--")
    ar((1.5, 6.1), (1.5, 5.75), c=ORANGE)
    ax.text(7.2, 6.16, "measurements and workplace visits replace assumptions (planned)", ha="center", va="bottom", fontsize=7.6, color=ORANGE)
    save(fig, "chain")


def items():
    rd = lambda f: csv.DictReader(open(ROOT / f"research/papers/requirements/olist_{f}.csv", encoding="utf8"))  # noqa: E731
    W = {r["product_id"]: float(r["product_weight_g"]) / 1e3 for r in rd("products") if r["product_weight_g"]}
    m = np.sort([W[r["product_id"]] for r in rd("order_items") if r["product_id"] in W])
    print("items", len(m), "median %.2f, <= 2 kg %.1f %%, <= 5 kg %.1f %%" % (np.median(m), 100 * (m <= 2).mean(), 100 * (m <= 5).mean()))
    fig, ax = plt.subplots(figsize=(5.4, 2.5))
    s = m[(m > .03)]
    ax.plot(s, 100 * np.searchsorted(m, s, side="right") / len(m), color=BLUE, lw=2)
    ax.set(xscale="log", xlim=(.05, 30), ylim=(0, 102), xlabel="mass of the item, kg (declared by the seller)", ylabel="items up to this mass, %")
    for x in (.7, 2, 5):
        y = 100 * (m <= x).mean()
        ax.plot([x, x, .05], [0, y, y], color=GREY, lw=.8, ls=":")
        ax.plot(x, y, "o", color=ORANGE, ms=5)
        ax.annotate(f"{x:g} kg: {y:.0f} %", (x, y), xytext=(7, -10), textcoords="offset points", fontsize=8.5)
    ax.set_xticks([.1, .3, 1, 3, 10, 30], ["0.1", "0.3", "1", "3", "10", "30"])
    save(fig, "items")


def robots():
    R = pd.read_csv(REQ / "robots.csv")
    for c in ("payload_rated_kg", "reach_mm", "price", "mass_kg"):
        R[c] = pd.to_numeric(R[c], errors="coerce")
    R = R[R.payload_rated_kg.notna() & R.reach_mm.notna()]
    fig, ax = plt.subplots(figsize=(7.4, 4.0))
    for f, c, mk, l in ((R.price.isna(), "white", "o", "price not found"), (R.price >= 10000, GREY, "o", "10,000 or more"), ((R.price >= 5000) & (R.price < 10000), SKY, "s", "5,000 to 10,000"), (R.price < 5000, BLUE, "D", "below 5,000")):
        ax.scatter(R.reach_mm[f] / 1e3, R.payload_rated_kg[f], s=30, c=c, marker=mk, ec=BLACK, lw=.6, label=f"{l} ({f.sum()})", zorder=3)
    for r, k, t in ((.65, 2, "small parts"), (.65, 3, "case 1: items up to 2 kg"), (.65, 1.5, "small lathe, 0.5 kg"), (.65, 4.5, "case 2: lifting cell"), (.65, 6, "items up to 5 kg"), (1.0, 4.5, "two machines, 3.5 kg"), (1.44, 11.6, "grocery cases")):
        ax.plot(r, k, "*", color=ORANGE, ms=12, zorder=5, mec="white", mew=.6)
        if r == .65:
            ax.plot([.455, r], [k, k], color=ORANGE, lw=.7, zorder=2)
            ax.text(.45, k, t, ha="right", va="center", fontsize=8, color=ORANGE)
        else:
            ax.annotate(t, (r, k), xytext=(7, 6 if r > 1.2 else -22), textcoords="offset points", va="center", fontsize=8, color=ORANGE)
    for i, t, d in (("rebot_b601_rs", "reBot RS", (.93, 1.45)), ("fairino_fr5", "Fairino FR5", (1.06, 6.7)), ("i2rt_bigyam", "BIG YAM", (1.22, 4.6))):
        r = R[R.id == i].iloc[0]
        ax.annotate(t, (r.reach_mm / 1e3, r.payload_rated_kg), xytext=d, fontsize=8, color=BLUE, arrowprops=dict(arrowstyle="-", color=BLUE, lw=.7, shrinkB=3))
    ax.set(yscale="log", xlim=(0, 1.85), ylim=(.2, 25), xlabel="published reach, m (definitions differ by up to about 0.1 to 0.18 m)", ylabel="published or required payload, kg")
    ax.set_yticks([.25, .5, 1, 2, 3, 5, 10, 20], ["0.25", "0.5", "1", "2", "3", "5", "10", "20"])
    ax.grid(color="#E8E9EC", lw=.6)
    ax.legend(title="price, EUR or USD", loc="lower right", fontsize=8, title_fontsize=8)
    print("robots drawn", len(R))
    save(fig, "robots")


def cases():
    """Case study of chapter 3: payload against own mass, and the distance to keep from a person."""
    run = "20261224-013733_study-case-arms"
    r, d = raw(run, "ratio"), raw(run, "separation")
    R = pd.read_csv(REQ / "robots.csv")
    for c in ("payload_rated_kg", "mass_kg"):
        R[c] = pd.to_numeric(R[c], errors="coerce")
    R = R[R.payload_rated_kg.notna() & R.mass_kg.notna()]
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.6, 3.5), gridspec_kw=dict(width_ratios=(1.25, 1), wspace=.62))
    a.scatter(R.mass_kg, R.payload_rated_kg, s=12, c="#D5D8DD", zorder=2, label="other arms of the data set")
    for k, c, m in (("conventional", ORANGE, "s"), ("collaborative", BLUE, "o"), ("light, open", GREEN, "D")):
        q = r[r.kind == k]
        a.scatter(q.mass_kg, q.payload_kg, s=42, c=c, marker=m, ec="white", lw=.8, zorder=4, label=k)
    for f in (.1, .3, 1.0):
        x = np.array([.6, 100])
        a.plot(x, f * x, color="#B9BDC5", lw=.7, ls="--", zorder=1)
        y = .27 if f < 1 else .75
        a.text(y / f * 1.05, y, f"{f:g}", fontsize=7.5, color="#666", ha="left", va="top")
    for n, t, o, h in (("FANUC LR Mate 200iD", "LR Mate", (2, 7), "center"), ("ABB IRB 1200-5/0.9", "IRB 1200", (0, -13), "center"), ("Universal Robots UR5e", "UR5e, FR5,\nCRX-5iA", (-7, 2), "right"),
                       ("reBot B601-RS", "reBot RS", (0, -14), "center"), ("OpenArm 2.0", "OpenArm\n(1 minute)", (-7, -3), "right"), ("PAROL6", "PAROL6", (7, -3), "left"), ("AR4", "AR4", (7, -3), "left")):
        q = r[r.arm == n].iloc[0]
        a.annotate(t, (q.mass_kg, q.payload_kg), xytext=o, textcoords="offset points", ha=h, fontsize=8, zorder=5)
    a.set(xscale="log", yscale="log", xlim=(.6, 100), ylim=(.2, 30), xlabel="own mass of the arm, kg", ylabel="published payload, kg", title="a) Payload and own mass")
    a.set_xticks([1, 2, 5, 10, 20, 50], ["1", "2", "5", "10", "20", "50"])
    a.set_yticks([.25, .5, 1, 2, 5, 10, 20], ["0.25", "0.5", "1", "2", "5", "10", "20"])
    a.minorticks_off()
    a.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(.5, -.2), ncol=2, handletextpad=.3, columnspacing=1)
    N = [("FANUC LR Mate 200iD", "LR Mate, 5.6 m/s"), ("Fairino FR5", "FR5, 2.9 m/s"), ("FANUC CRX-5iA", "CRX-5iA, 1.0 m/s"), ("Universal Robots UR5e", "UR5e, 2.7 m/s"), ("reBot B601-RS", "reBot RS"), ("OpenArm 2.0", "OpenArm"), ("PAROL6", "PAROL6")]
    for i, (n, t) in enumerate(N):
        q, x = d[d.arm == n].iloc[0], 0
        if np.isnan(q.total_m):
            b.text(.03, i, "no stopping data found", va="center", fontsize=8, color="#555", style="italic")
            continue
        for k, c, l in (("person_m", SKY, "person walks"), ("before_stop_m", GREY, "arm, before braking"), ("stopping_m", ORANGE, "arm, while braking")):
            b.barh(i, q[k], left=x, height=.56, color=c, ec="white", lw=1.2, label=l if i == 0 else None)
            x += q[k]
        b.text(x + .04, i, f"{x:.1f} m", va="center", fontsize=8)
    b.set_yticks(range(len(N)), [t for _, t in N])
    b.tick_params(axis="y", length=0)
    b.spines["left"].set_visible(False)
    b.set_ylim(len(N) - .4, -.6)
    b.set(xlim=(0, 2.7), xlabel="distance, m", title="b) Distance from a person")
    b.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(.4, -.2), ncol=2, handletextpad=.4, columnspacing=1)
    save(fig, "cases")


def pose():
    p, e = raw(EXAMPLE, "parts"), raw(EXAMPLE, "example")
    print(p.to_string(), e[["step", "hand"]].to_string())
    fig, ax = plt.subplots(figsize=(6.6, 2.9))
    xt, zt = .6, 0.0
    ln = e[e["quantity"].str.contains("of the load")]["sum"].iloc[0]
    zt = float(ln.split("+")[1].split("^")[0])
    zt = min((zt, -zt), key=lambda z: abs(z - p.z_m.iloc[-1]))
    P = p[p.x_m > .03]
    ax.axhline(0, color="#DDD", lw=.8, zorder=0)
    ax.plot(0, 0, "o", ms=13, mfc="white", mec=BLACK, mew=1.6, zorder=4)
    ax.scatter(p.x_m, p.z_m, s=190 * p.mass_kg + 12, color=BLUE, alpha=.55, zorder=3, ec=BLUE)
    ax.scatter(xt, zt, s=190 * 2, color=ORANGE, alpha=.7, zorder=3, ec=ORANGE)
    for x, z, m, c in list(zip(p.x_m, p.z_m, p.mass_kg, [BLUE] * len(p))) + [(xt, zt, 2.0, ORANGE)]:
        ax.annotate("", (x, z - .045 - .05 * m), (x, z), arrowprops=dict(arrowstyle="-|>", color=c, lw=1.1), zorder=5)
    lab = {0: "2.0 kg", 1: "1.0 kg", 2: "0.7 kg", 5: "0.5 kg"}
    for i, t in lab.items():
        ax.annotate(t, (p.x_m[i], p.z_m[i]), xytext=(0, 13), textcoords="offset points", ha="center", fontsize=8, color=BLUE)
    ax.annotate("load 2 kg", (xt, zt), xytext=(0, 15), textcoords="offset points", ha="center", fontsize=8.5, color=ORANGE)
    ax.annotate("shoulder axis\n(joint 2)", (0, 0), xytext=(-12, 22), textcoords="offset points", ha="right", fontsize=8.5)
    y = -.23
    ax.annotate("", (0, y), (xt, y), arrowprops=dict(arrowstyle="<|-|>", color=ORANGE, lw=1))
    ax.text(xt / 2 + .03, y - .012, "lever arm of the load: 0.60 m", ha="center", va="top", fontsize=8.5, color=ORANGE)
    ax.set(xlim=(-.17, .68), ylim=(-.28, .16), aspect="equal")
    ax.axis("off")
    save(fig, "pose")


def demand():
    j, p = raw(DEMAND, "joints"), raw(HAND, "parts")
    x = np.arange(6)
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.4, 2.75), constrained_layout=True)
    low = np.zeros(6)
    for c, col, l in (("weight", GREY, "weight of the arm"), ("load", BLUE, "3 kg at the tool"), ("accel", GREEN, "acceleration")):
        v = p[c].abs().where(p[c].abs() > .05, 0)
        a.bar(x, v, .55, bottom=low, color=col, label=l, ec="white", lw=.6)
        low += v
    for i, v in enumerate(low):
        if v > 1:
            a.text(i, v + .6, f"{v:.1f}", ha="center", fontsize=8)
    a.plot(x, p.allowed, "_", ms=24, mew=2, color=ORANGE, label="available, 85 % of peak")
    a.set(title="Outer target pose: torque, N m", xticks=x, ylim=(0, 46))
    a.set_xticklabels([f"J{i}" for i in range(1, 7)])
    a.legend(fontsize=7.4, ncol=2, loc="upper right", columnspacing=1)
    b.bar(x - .19, j.use_rated_pct, .38, color=BLUE, label="with 2 kg")
    b.bar(x + .19, j.heat_empty_pct, .38, color=GREY, label="without load")
    b.axhline(100, color=ORANGE, lw=1.5)
    b.text(5.45, 102, "rated torque", ha="right", va="bottom", color=ORANGE, fontsize=8)
    for i, (u, v) in enumerate(zip(j.use_rated_pct, j.heat_empty_pct)):
        b.text(i - .19, u + 2, f"{u:.0f}", ha="center", fontsize=7.5)
    b.set(title="Typical cycle: effective torque, % of rated", xticks=x, ylim=(0, 135))
    b.set_xticklabels([f"J{i}" for i in range(1, 7)])
    b.legend(fontsize=8, loc="upper right", bbox_to_anchor=(1, .72))
    save(fig, "demand")


NAME = {"spring": "spring at the shoulder", "J2 N13.5": "shoulder gear 9 → 13.5", "bars": "elbow motor on base side, linkage", "J2 J8009P": "larger shoulder motor", "belt": "elbow motor on base side, belt", "wrist": "wrist motors at the elbow", "upper": "elbow motor on upper arm", "walls": "walls 30 % thinner", "J4 N12.5": "wrist motor 4: gear 10 → 12.5", "J3 AKE80-8": "other elbow motor"}


def ranking():
    r = raw(RANK, "ranking").set_index("change")
    print(list(r.index))
    keys = [k for k in r.index if k in NAME or "upper" in k or k.startswith("walls")]
    keys = sorted(keys, key=lambda k: r.load[k])
    fig, A = plt.subplots(1, 3, figsize=(7.6, 3.0), sharey=True, constrained_layout=True)
    for ax, c, t, col in zip(A, ("load", "cycle_typical", "stop"), ("Payload, %", "Continuous payload, %", "Stopping distance, %"), (BLUE, GREEN, ORANGE)):
        for i, k in enumerate(keys):
            ax.plot([r[c + "_lo"][k], r[c + "_hi"][k]], [i, i], color=col, lw=3, alpha=.35, solid_capstyle="butt")
            ax.plot(r[c][k], i, "o", color=col, ms=5)
        ax.axvline(0, color=BLACK, lw=.8)
        ax.set_title(t)
        ax.grid(axis="x", color="#E8E9EC", lw=.6)
    A[0].set_yticks(range(len(keys)), [NAME.get(k, "elbow motor on upper arm" if "upper" in k else k) for k in keys], fontsize=8)
    A[2].set_xlabel("lower is better", fontsize=8)
    A[0].set_xlabel("higher is better", fontsize=8)
    A[1].set_xlabel("higher is better", fontsize=8)
    save(fig, "ranking")


SETS = (("reBot", "baseline", GREY), ("spring + J4 J4340P + J1 RS00", "set A", BLUE), ("wrist + spring + J4 J4340P + J1 RS00", "set B", GREEN))


def heat():
    c = raw(CASE, "cases").set_index("change")
    T = (0, 6, 15, 20)
    fig, A = plt.subplots(1, 2, figsize=(7.6, 2.9), sharey=True, constrained_layout=True)
    for ax, pre, t in zip(A, ("stay_ok_", "ok_"), ("Idle in the last pose", "Idle in a low-torque pose")):
        for k, (n, l, col) in enumerate(SETS):
            y = [c[f"{pre}{i}"][n] for i in T]
            b = ax.bar(np.arange(4) * 1.25 + (k - 1) * .36, y, .33, color=col, label=l)
            ax.bar_label(b, fmt="%.0f", fontsize=7, padding=1)
        ax.set(xticks=np.arange(4) * 1.25, ylim=(0, 112), yticks=(0, 25, 50, 75, 100))
        ax.set_title(t, pad=9)
        ax.set_xticklabels(["5 s", "6 s", "15 s", "20 s"])
        ax.set_xlabel("cycle time per item")
    A[0].set_ylabel("stations within\nrated torque, %")
    fig.legend(*A[0].get_legend_handles_labels(), fontsize=8, loc="outside lower center", ncol=3)
    save(fig, "heat")


def mount():
    r = raw(REACH, "shares").set_index("change")
    H = {0: "as sold, base at the table"} | {h: f"base +{h / 100:.1f} m" for h in (10, 20, 30, 40, 50, 60)}
    x = [0, 10, 20, 30, 40, 50, 60]
    fig, ax = plt.subplots(figsize=(5.2, 2.5))
    for c, col, l in (("down", GREEN, "tool down"), ("deg45", SKY, "45° down"), ("forward", BLUE, "forward"), ("all", BLACK, "all")):
        ax.plot(x, [r[c][H[h]] for h in x], "o-", color=col, lw=2.2 if c == "all" else 1.4, ms=4, label=l)
    ax.set(xlabel="base height above the table, cm", ylabel="target poses reached, %", ylim=(0, 90), xticks=x)
    ax.legend(fontsize=8, loc="center left", bbox_to_anchor=(1, .5))
    save(fig, "mount")


def repair():
    """Tool-down places 0.30 to 0.50 m: with any jaw angle, with a given one (mean of six), with every one of the six."""
    g = {h: raw(f"20261223-{t}_study-jaw-grid-{h}", "grid").set_index("mount") for h, t in ((20, "165833"), (30, "165947"), (40, "170057"))}
    n = lambda h, b, j, f, w="": g[h].loc[f"base +{h / 100:.1f}, gripper {b} deg, J6 {j}, links x {f}{w}"]  # noqa: E731
    rows = [("original gripper, base 0.2 m", n(20, 0, "before", "1.0")), ("base 0.4 m", n(40, 0, "before", "1.0")), ("base 0.4 m, links × 1.3", n(40, 0, "before", 1.3)), None,
            ("gripper 90°, base 0.3 m (rotated mount)", n(30, 90, "before", "1.0")), ("as above, joints 4 and 5 to ±120°", n(30, 90, "before", "1.0", ", J4, J5 +-120 deg")), ("gripper 60° with motor 6 behind it, base 0.3 m", n(30, 60, "behind", "1.0")), None,
            ("gripper 75°, base 0.3 m, links × 1.3 (long mount)", n(30, 75, "before", 1.3)), ("gripper 90°, base 0.3 m, seventh motor", n(30, 90, "extra", "1.0"))]
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    for i, q in enumerate(rows):
        if q is None:
            continue
        l, r = q
        ax.barh(-i + .2, r.R6a, .36, color=SKY)
        ax.barh(-i - .2, r.R6b, .36, color=GREEN if r.R6b >= 90 else GREY)
        ax.plot(r.every, -i - .2, "D", color=BLACK, ms=4.5, mec="white", mew=.6, zorder=5)
        ax.text(102, -i, f"{r.R6a:.0f}", va="center", ha="left", fontsize=8, color=BLUE)
        ax.text(108, -i, f"{r.R6b:.1f}" if 89 < r.R6b < 90 else f"{r.R6b:.0f}", va="center", ha="left", fontsize=8, weight="bold")
        ax.text(116, -i, f"{r.every:.0f}", va="center", ha="left", fontsize=8)
        print(l, r.round(1).to_dict())
    ax.plot([90, 90], [-len(rows) + .5, .5], color=ORANGE, lw=1.4, zorder=4)
    ax.text(90, .62, "required: 90 %", ha="right", fontsize=8, color=ORANGE)
    for x, t, c in ((102, "any", BLUE), (108, "spec.", BLACK), (116, "all six", BLACK)):
        ax.text(x, .62, t, ha="left", fontsize=7, color=c)
    ax.set_yticks([-i for i, q in enumerate(rows) if q], [q[0] for q in rows if q], fontsize=8.5)
    ax.set(xlim=(0, 123), ylim=(-len(rows) + .4, 1.2), xticks=(0, 20, 40, 60, 80, 100), xlabel="target poses reached with the tool down, 0.30 to 0.50 m, %")
    H = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (SKY, GREY, GREEN)] + [plt.Line2D([], [], marker="D", ls="", color=BLACK, ms=4.5)]
    ax.legend(H, ["arbitrary jaw angle", "specified jaw angle", "requirement met", "all six angles"], fontsize=8, loc="upper left", bbox_to_anchor=(-.62, -.17), ncol=4)
    save(fig, "repair")


def sketch():
    p = raw(SKETCH, "points")
    N = ("base", "j2", "j3", "j4", "j5", "j6", "tool")
    fig, A = plt.subplots(1, 2, figsize=(7.0, 3.1), sharey=True, constrained_layout=True)
    r, h = .45, .35
    for ax, (a, t) in zip(A, (("as sold, base +0.2 m", "Original gripper: not reached"), ("gripper 90 deg, base +0.3 m", "Gripper rotated by 90°: reached"))):
        ax.axhline(0, color=BLACK, lw=1)
        ax.set_title(t)
        q = p[(p.arm == a) & (p.radius_m == (r if "90" in a else .32))].iloc[0]
        P = np.array([[q["x" + n], q["z" + n]] for n in N])
        ax.plot([P[0, 0]] * 2, [0, P[0, 1]], color="#CCC", lw=9, solid_capstyle="butt")
        ax.plot([P[0, 0], P[0, 0], P[1, 0]], [P[0, 1], P[1, 1], P[1, 1]], color=GREY, lw=5)
        ax.plot(P[1:6, 0], P[1:6, 1], "-", color=BLUE, lw=4, solid_joinstyle="round")
        ax.plot(P[1:6, 0], P[1:6, 1], "o", mfc="white", mec=BLUE, ms=6)
        ax.plot(P[5:, 0], P[5:, 1], color=GREEN, lw=4)
        ax.plot(r, h, "*", color=ORANGE, ms=13, zorder=6)
        ax.annotate("target", (r, h), xytext=(10, -3), textcoords="offset points", color=ORANGE, fontsize=8.5)
        if "90" not in a:
            ax.annotate("maximum distance at\nthis height: 0.32 m", (.32, .35), xytext=(.33, .1), fontsize=8, color="#555", arrowprops=dict(arrowstyle="-", color="#999", lw=.7))
        ax.set(aspect="equal", xlim=(-.2, .68), ylim=(-.02, .78), xlabel="distance from the base axis, m")
    A[0].set_ylabel("height above the table, m")
    save(fig, "sketch")


if __name__ == "__main__":
    for f in (chain, items, robots, cases, pose, demand, ranking, heat, mount, repair, sketch):
        f()
