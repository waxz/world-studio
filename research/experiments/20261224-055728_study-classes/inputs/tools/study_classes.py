"""Recorded run: strengths and limits of all surveyed arms, by class and one by one, from published values only.   python tools/study_classes.py [tables]
Fixed rules turn the numbers of research/requirements/robots.csv into marks, so that no arm is judged by opinion."""
import csv
import statistics as st
import sys

import exprec

P = exprec.ROOT / "research/requirements/robots.csv"
EUR = 1.0678
OPEN_QDD = "openarm2 rebot_b601_rs rebot_b601_dm berkeley_blue armada mevion".split()
CLASSES = dict(conv="Conventional arms", cobot="Established cobots", low="Low-cost cobots", light="Light research arms", qdd="Open QDD arms", step="Open stepper and servo arms", hum="Humanoid arms")
GROUP = dict(classic_industrial="conv", industrial_cobot="cobot", lowcost_cobot="low", research_qdd="light", open_source="step", humanoid_arm="hum")
# arms for which the documents read state for how long, or that continuously, a payload can be held (field payload_condition)
DURATION = dict(kinova_gen3="2 kg continuous", galaxea_a1x="3 kg continuous at 0.6 m", openarm2="4.1 kg for 1 min", berkeley_blue="2 kg for about 2 min", raipal="5 kg for 25 min")
NEED = (3.0, .65)
LIGHT = 10.0


def num(s):
    try:
        return float(s)
    except ValueError:
        return None


def load():
    A = []
    for r in csv.DictReader(open(P, encoding="utf-8")):
        i = r["id"]
        mk, nm = r["maker"].split(" (")[0].split()[0].strip(","), r["name"].split(" (")[0]
        a = dict(id=i, name=nm if mk.lower() in nm.lower() or r["group"] == "open_source" or i.startswith(("rebot", "openarm", "raipal", "ur", "franka", "igus")) else f"{mk} {nm}", cls="qdd" if i in OPEN_QDD else GROUP[r["group"]], kg=num(r["payload_rated_kg"]), m=(num(r["reach_mm"]) or 0) / 1000 or None, mass=num(r["mass_kg"]), rep=num(r["repeatability_mm"]),
                 stop=r["stop_data"].strip().startswith("yes"), hold=DURATION.get(i, ""), price=num(r["price"]), hw="hardware" in r["open_source"] or i == "ar4")
        if i == "unitree_g1":
            a["price"] = None   # price of the whole robot
        if a["price"] and r["currency"] == "EUR":
            a["price"] *= EUR
        a["ratio"] = a["kg"] / a["mass"] if a["kg"] and a["mass"] else None
        a["need"] = None if a["kg"] is None or a["m"] is None else a["kg"] >= NEED[0] and a["m"] >= NEED[1]
        s, w = [], []
        if a["mass"] is not None:
            (s if a["mass"] <= LIGHT else w).append("L" if a["mass"] <= LIGHT else "l")
        if a["need"] is not None:
            (s if a["need"] else w).append("C" if a["need"] else "c")
        if a["rep"] is not None and a["rep"] <= .05:
            s.append("R")
        if a["rep"] is not None and a["rep"] >= .5:
            w.append("r")
        (s if a["stop"] else w).append("S" if a["stop"] else "s")
        (s if a["hold"] else w).append("T" if a["hold"] else "t")
        if a["price"] and a["price"] < 5000:
            s.append("P")
        if a["price"] and a["price"] > 20000:
            w.append("p")
        if a["hw"]:
            s.append("O")
        a["plus"], a["minus"] = s, w
        A.append(a)
    return A


def med(A, k):
    v = [a[k] for a in A if a[k] is not None]
    return (st.median(v), len(v)) if v else (None, 0)


def classes(A):
    out = []
    for c in CLASSES:
        B = [a for a in A if a["cls"] == c]
        pr = sorted(a["price"] for a in B if a["price"])
        out.append(dict(cls=c, n=len(B), kg=med(B, "kg"), m=med(B, "m"), mass=med(B, "mass"), ratio=med(B, "ratio"), rep=med(B, "rep"), price=(pr[0], pr[-1], len(pr)) if pr else None, case1=(sum(a["need"] is True for a in B), sum(a["need"] is not None for a in B)), stop=sum(a["stop"] for a in B), hold=sum(bool(a["hold"]) for a in B), hw=sum(a["hw"] for a in B)))
    return out


f = lambda v, d=1: "–" if v is None else f"{v:,.{d}f}".rstrip("0").rstrip(".") if d else f"{v:,.0f}"  # noqa: E731


def tables(A):
    cl = []
    for c in classes(A):
        k = lambda q, d: f(c[q][0], d) + (f" ({c[q][1]})" if c[q][1] else "")  # noqa: E731
        p = "–" if not c["price"] else f"{c['price'][0]:,.0f} (1)" if c["price"][2] == 1 else f"{c['price'][0]:,.0f}–{c['price'][1]:,.0f} ({c['price'][2]})"
        cl.append(f"[{CLASSES[c['cls']]}], [{c['n']}], [{k('kg', 1)}], [{k('m', 2)}], [{k('mass', 1)}], [{k('ratio', 2)}], [{p}], [{c['case1'][0]} of {c['case1'][1]}], [{c['stop']}], [{c['hold']}], [{c['hw']}],")
    al = []
    for c, t in CLASSES.items():
        al.append(f"table.cell(colspan: 11, fill: rgb(\"#eef1f4\"))[*{t}*],")
        for a in [a for a in A if a["cls"] == c]:
            al.append(f"[{a['name']}], [{f(a['kg'], 2)}], [{f(a['m'], 2)}], [{f(a['mass'], 1)}], [{f(a['ratio'], 2)}], [{f(a['rep'], 3)}], [{f(a['price'], 0)}], [{'yes' if a['stop'] else '–'}], [{a['hold'] or '–'}], [{' '.join(a['plus']) or '–'}], [{' '.join(a['minus']) or '–'}],")
    o = exprec.ROOT / "research/report/v8/class_rows.typ"
    o.write_text("// written by tools/study_classes.py tables; do not edit\n" + "".join(f"#let {n} = (\n" + "\n".join(v) + "\n)\n" for n, v in (("class-rows", cl), ("arm-rows", al))), encoding="utf-8", newline="\n")


def figure(A):
    import matplotlib
    matplotlib.use("svg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "svg.fonttype": "path", "svg.hashsalt": "s"})
    G = [("conventional", ("conv",), "#7a5195", "s"), ("cobots", ("cobot", "low"), "#2a78d6", "o"), ("light research arms and humanoid arms", ("light", "hum"), "#c98500", "^"), ("open arms", ("qdd", "step"), "#1a8f6a", "D")]
    fig, ax = plt.subplots(figsize=(7, 3.9))
    ax.axvspan(.5, LIGHT, ymin=0, color="#f1f4ee", zorder=0)
    ax.axhline(NEED[0], color="#777", lw=.8, ls="--")
    ax.text(62, 2.86, "case 1: 3 kg", ha="right", va="top", color="#555")
    ax.text(.56, 21, "own mass of 10 kg or less", color="#555", va="center")
    for t, c, col, mk in G:
        B = [a for a in A if a["cls"] in c and a["kg"] and a["mass"]]
        for full in (0, 1):
            Q = [a for a in B if a["stop"] == bool(full)]
            ax.scatter([a["mass"] for a in Q], [a["kg"] for a in Q], s=34, marker=mk, facecolor=col if full else "white", edgecolor=col, lw=1.2, zorder=3)
        ax.scatter([], [], s=34, marker=mk, facecolor="white", edgecolor=col, lw=1.2, label=t)
    ax.scatter([], [], s=34, marker="o", facecolor="#444", edgecolor="#444", label="filled: stopping data published")
    N = dict(rebot_b601_rs=("reBot B601-RS", 1.05, 2.0), i2rt_bigyam=("BIG YAM", 2.6, 6.2), openarm2=("OpenArm 2.0", 1.9, 4.2), realman_rm65=("RM65", 5.2, 9.5), raipal=("RAIPAL", 8.2, 13), kinova_gen3=("Kinova Gen3", 7.0, 1.25), mecademic_meca500=("Meca500", 4.2, .3), fairino_fr5=("Fairino FR5", 26, 1.5), so101=("SO-101", .8, .72), ar4=("AR4", 13.5, 1.6))
    for a in A:
        if a["id"] in N:
            t, tx, ty = N[a["id"]]
            ax.annotate(t, (a["mass"], a["kg"]), xytext=(tx, ty), fontsize=7.5, ha="center", va="center", arrowprops=dict(arrowstyle="-", lw=.6, color="#888", shrinkA=0, shrinkB=3))
    ax.set(xscale="log", yscale="log", xlim=(.5, 70), ylim=(.15, 28), xlabel="own mass, kg", ylabel="published payload, kg")
    ax.set_xticks([.5, 1, 2, 5, 10, 20, 50], ["0.5", "1", "2", "5", "10", "20", "50"])
    ax.set_yticks([.2, .5, 1, 2, 5, 10, 20], ["0.2", "0.5", "1", "2", "5", "10", "20"])
    ax.minorticks_off()
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.16), ncol=3, frameon=False, fontsize=8)
    fig.savefig(exprec.ROOT / "research/report/figures/v8_classes.svg", bbox_inches="tight", metadata={"Date": None})


if __name__ == "__main__":
    A = load()
    if sys.argv[1:] == ["tables"]:
        tables(A)
        figure(A)
        sys.exit()
    with exprec.run("study-classes", question="Which strengths and limits do the published values of all surveyed arms show, by class?", inputs=[P, exprec.ROOT / "tools/study_classes.py"], settings=dict(need=NEED, light=LIGHT, eur=EUR, duration=DURATION)) as x:
        x.table("arms", {k: [a[k] for a in A] for k in ("id", "cls", "kg", "m", "mass", "ratio", "stop", "hold", "need")})
        for c in classes(A):
            print(c)
        L = [a for a in A if a["mass"] and a["mass"] <= LIGHT]
        print("light arms", len(L), "| with payload and reach", sum(a["need"] is not None for a in L), "| case 1", [a["id"] for a in L if a["need"]], "| payload 3 kg or more", [a["id"] for a in L if a["kg"] and a["kg"] >= 3], "| stop", [a["id"] for a in L if a["stop"]], "| duration", [a["id"] for a in L if a["hold"]], "| both", [a["id"] for a in L if a["hold"] and a["stop"]])
        H = [a for a in A if a["mass"] and a["mass"] > LIGHT]
        print("heavier arms", len(H), "| case 1", sum(a["need"] is True for a in H), "| stop", sum(a["stop"] for a in H), "| duration", sum(bool(a["hold"]) for a in H), "| lightest with case 1", sorted((a["mass"], a["id"]) for a in H if a["need"])[:3])
        print("mass unknown", sum(a["mass"] is None for a in A), "| all: stop", sum(a["stop"] for a in A), "duration", [a["id"] for a in A if a["hold"]], "open hardware", [a["id"] for a in A if a["hw"]], "open hardware and case 1", [a["id"] for a in A if a["hw"] and a["need"]])
        x.finding("Published values only. A missing value means not found in the documents read, not absent.")
