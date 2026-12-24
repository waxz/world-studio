"""Recorded run of the due diligence report (research/due-diligence): evidence count, field reliability, handling time, price against stand-still.   python tools/study_diligence.py
All inputs are published values (diligence_arms.csv, diligence_evidence.csv) or marked ASSUMED."""
import csv

import matplotlib
import numpy as np

import exprec

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

REQ = exprec.ROOT / "research/requirements"
ARMS, EVID, FIG = REQ / "diligence_arms.csv", REQ / "diligence_evidence.csv", exprec.ROOT / "research/due-diligence/figures"
EUR, HOUR = 1.0678, 100.0                                          # USD per EUR; USD per hour of stand-still (ASSUMED)
RELY = [(1e4, .15), (1e4, .62), (2e4, .02), (2e4, .39), (5e3, .38)]  # hours, probability of no failure (two abstracts, same kind of plant data)
PRICE = {"reBot B601-RS": 1799, "Fairino FR5": 4900 * EUR, "FANUC LR Mate (estimate)": 17500, "UR7e": 30619 * EUR}
WAY, KUKA = 2 * (25 + 305 + 25) / 1000, 60 / 150                    # m there and back, s for one cycle
BLUE, ORANGE, GREEN, INK, MUTED = "#0072B2", "#E69F00", "#009E73", "#222222", "#666666"
EVENTS = [(1961, "Unimate at\nGeneral Motors", 0), (1973, "KUKA Famulus,\nASEA IRB 6", 0), (1995, "DLR light arm I", 1), (2004, "DLR arm III\nlicensed to KUKA", 1), (2008, "First UR5\nsold", 1), (2013, "KUKA\nLBR iiwa", 1), (2015, "ABB YuMi,\nFANUC CR-35iA", 1),
          (2016, "ISO/TS 15066", 2), (2018, "Rethink\ncloses", 1), (2021, "ABB GoFa,\nSWIFTI", 1), (2023, "PAROL6\nfiles", 3), (2024, "SO-100,\nOpenArm", 3), (2025, "ISO 10218\nrevised", 2), (2025.9, "reBot\nfiles", 3)]


def pictures(A):
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "path"})
    names, col = ["Industrial", "Collaborative", "Rules", "Open"], [ORANGE, BLUE, MUTED, GREEN]
    pos = lambda y: (y - 1958) / 32 * 2.6 if y < 1990 else 2.6 + (y - 1990) / 36.5 * 9.4  # noqa: E731  # two scales, break shown
    f, a = plt.subplots(figsize=(7.2, 3.3))
    for k, n in enumerate(names):
        a.axhline(-k, color="#DDDDDD", lw=1, zorder=0)
        a.text(-.45, -k, n, ha="right", va="center", color=INK, weight="bold")
        for j, (y, t, _) in enumerate([e for e in EVENTS if e[2] == k]):
            up = j % 2 == 0
            a.plot(pos(y), -k, "o", ms=7, color=col[k], mec="white")
            side = {2023: "right", 2025.9: "left", 2021: "left"}.get(y, "center")
            a.text(pos(y) + {"right": .1, "left": -.1, "center": 0}[side], -k + (.13 if up else -.13), f"{int(y)} {t}", ha=side, va="bottom" if up else "top", fontsize=6.6, color=INK, linespacing=1.05)
    a.axvline(2.6, color="#BBBBBB", lw=.8, ls=":")
    a.text(2.6, -3.62, "scale changes at 1990", ha="center", fontsize=6.5, color=MUTED)
    a.set(xlim=(-.4, 12.7), ylim=(-3.7, .6))
    a.axis("off")
    f.tight_layout()
    f.savefig(FIG / "timeline.svg")
    f, ax = plt.subplots(1, 3, figsize=(7.2, 2.5))
    kind = {"industrial": ORANGE, "collaborative": BLUE, "open": GREEN}
    for a, (key, title) in zip(ax, (("reach_m", "Reach, m"), ("own", "Own mass per kg of rated payload, kg"), ("repeatability_mm", "Repeatability, mm (small is better)"))):
        for i, m in enumerate(("FANUC", "ABB", "KUKA")):
            p, q = [r for r in A if r["maker"] == m]
            a.plot([p[key], q[key]], [i, i], color="#BBBBBB", lw=2, zorder=1)
            for r in (p, q):
                a.plot(r[key], i, "o", ms=8, color=kind[r["kind"]], mec="white", zorder=2)
        for r in [r for r in A if r["maker"] == "open"]:
            a.plot(r[key], 3, "D", ms=6.5, color=GREEN, mec="white")
        a.set(yticks=range(4), yticklabels=["FANUC", "ABB", "KUKA", "Open arms"] if a is ax[0] else [""] * 4, ylim=(3.5, -.5), xlim=(0, None))
        a.set_title(title, fontsize=8, loc="left")
        a.grid(axis="x", color="#EEEEEE")
        a.tick_params(length=0)
    f.legend(handles=[plt.Line2D([], [], ls="", marker=m, color=c, label=n) for n, c, m in (("industrial", ORANGE, "o"), ("collaborative", BLUE, "o"), ("open (five arms; repeatability of three)", GREEN, "D"))], loc="lower center", ncol=3, frameon=False)
    f.tight_layout(rect=(0, .09, 1, 1))
    f.savefig(FIG / "changes.svg")


if __name__ == "__main__":
    with exprec.run("study-diligence", question="What do published values say about industrial, collaborative and open arms: reliability, handling time, price against stand-still?",
                    inputs=[ARMS, EVID, exprec.ROOT / "tools/study_diligence.py"], settings=dict(usd_per_eur=EUR, standstill_usd_h=HOUR)) as x:
        E = list(csv.DictReader(open(EVID, encoding="utf-8")))
        kinds = [k for k in dict.fromkeys(e["class"] for e in E) if k != "all"]
        rows = [(k, d, g, sum(e["class"] == k and e["direction"] == d and e["grade"] == g for e in E)) for k in kinds for d in ("strength", "limitation") for g in "ABCDN"]
        x.table("evidence", dict(zip(("arm_class", "direction", "grade", "claims"), map(list, zip(*rows)))))
        for k in kinds:
            print(f"{k:16s}", {d: "".join(f"{g}{n} " for a, b, g, n in rows if a == k and b == d and n) for d in ("strength", "limitation")})
        h, p = np.array(RELY).T
        x.table("reliability", dict(hours=h, probability=p, mtbf_h=-h / np.log(p)), about=dict(mtbf_h="mean time between failures at a constant failure rate, as the papers assume"))
        print("MTBF h", np.round(-h / np.log(p)))
        v = np.array([.25, 1., 2.])
        x.table("handling", dict(speed_m_s=v, least_time_s=WAY / v, times_kuka=WAY / v / KUKA), about=dict(least_time_s="way of 0.71 m at constant speed, no time to speed up or to grip"))
        print("way", WAY, "least time", WAY / v, "against", KUKA, "=", WAY / v / KUKA)
        n, c = list(PRICE), np.array(list(PRICE.values()))
        x.table("price", dict(arm=n, usd=c, more_than_rebot_usd=c - c[0], standstill_h=(c - c[0]) / HOUR), about=dict(standstill_h="hours of stand-still that use up the price advantage of the reBot"))
        print({k: (round(q), round((q - c[0]) / HOUR)) for k, q in PRICE.items()})
        A = [{k: (float(q or "nan") if k.endswith(("kg", "_m", "_mm")) else q) for k, q in r.items()} for r in csv.DictReader(open(ARMS, encoding="utf-8"))]
        for r in A:
            r["own"] = r["mass_kg"] / r["payload_kg"]
        x.table("arms", {k: [r[k] for r in A] for k in A[0]})
        print({r["name"]: round(r["own"], 1) for r in A})
        x.finding("Published values only. The price of an hour of stand-still is ASSUMED. The handling times are lower limits for the slower speeds.")
        pictures(A)
