"""Every line of four open arms' parts lists, mapped to a step of the cookbook's design workflow; the lists against the design files; and the numbers behind the new rules (gripper, power, belts, clamps).
    python tools/bom_coverage.py"""
import json
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

import exprec

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "research/papers/cad_files"
RB, PA, SO = CAD / "rebot/hardware/reBot_B601_RS/README.md", CAD / "parol6/BOM/README.md", CAD / "so101/bom/README.md"
OA = CAD / "openarm_v2/openarm-hardware-2.0.0/OpenArm 2.0/OpenArm 2.0 BOM.xlsx"
# element: (step of the workflow, chapter label of the cookbook, version 3, version 4). yes: a rule with a number or a check; partly: named, or a general rule only; no: not mentioned
E = {
    "motor with built-in gear": (4, "need", "yes", "yes"),
    "stepper motor": (4, "need", "no", "yes"),
    "separate gearbox": (4, "need", "partly", "yes"),
    "belt and pulleys": (4, "need", "partly", "yes"),
    "shaft coupler": (4, "need", "no", "yes"),
    "joint bearing": (8, "joint", "yes", "yes"),
    "structural part, metal": (7, "make", "yes", "yes"),
    "structural part, printed": (7, "make", "yes", "yes"),
    "cover, filler, handle": (7, "make", "partly", "yes"),
    "screw, nut, insert, spacer": (8, "joint", "yes", "yes"),
    "dowel pin": (8, "joint", "yes", "yes"),
    "glue": (8, "joint", "yes", "yes"),
    "end stop of a joint": (8, "joint", "no", "yes"),
    "gripper": (1, "around", "no", "yes"),
    "air and vacuum parts": (9, "around", "no", "partly"),
    "cable and connector": (9, "joint", "partly", "yes"),
    "cable holder": (9, "joint", "yes", "yes"),
    "power supply and mains": (9, "around", "no", "yes"),
    "driver and control board": (9, "around", "no", "partly"),
    "reference switch": (9, "around", "partly", "yes"),
    "emergency stop and button": (9, "around", "partly", "yes"),
    "cooling": (9, "around", "no", "yes"),
    "camera": (9, "around", "no", "partly"),
    "computer connection": (9, "around", "no", "partly"),
    "fixing to the table": (9, "around", "partly", "yes"),
    "tool for assembly": (11, "asm", "yes", "yes"),
}
# first match wins: (arm pattern, text pattern, element). The text is "section / name / specification / file"
RULES = [(re.compile(a), re.compile(t, re.I), e) for a, t, e in [
    ("reBot", r"blank plug|wiring harness clip|cable fixing|back cable", None), ("reBot", r"power supply bom|consumables|about power|shell|output port|power cord|ac wiring|iec inlet|xt30 to xt60|printed parts bom", "power supply and mains"),
    ("reBot", r"brushless motor", "motor with built-in gear"), ("reBot", r"can-usb|separation bor", "driver and control board"), ("reBot", r"clamp|base platform", "fixing to the table"),
    ("reBot", r"finger|slider|rack|silicone|linear rail|/ gear /|gripper", "gripper"), ("reBot", r"\bbearing / ", "joint bearing"), ("reBot", r"upper limit", "end stop of a joint"),
    ("reBot", r"/ screw /", "screw, nut, insert, spacer"), ("reBot", r"cable", "cable and connector"), ("reBot", r"screwdriver", "tool for assembly"), ("reBot", r"filler|cover|handle|joint metal disc", "cover, filler, handle"),
    ("reBot", r"3d printed", "structural part, printed"), ("reBot", r"cnc machined", "structural part, metal"),
    ("OpenArm", r"motors? /|motors /", "motor with built-in gear"), ("OpenArm", r"head camera.*bolt|integration.*bolt|bolt|screw|post", "screw, nut, insert, spacer"), ("OpenArm", r"camera|usb", None), ("OpenArm", r"pin g6", "dowel pin"),
    ("OpenArm", r"end efector", "gripper"), ("OpenArm", r"bearing|resin washer", "joint bearing"), ("OpenArm", r"J\d_[A-Z]", "structural part, metal"),
    ("PAROL6", r"screws and nuts|brass insert", "screw, nut, insert, spacer"), ("PAROL6", r"/ gearbox", "separate gearbox"), ("PAROL6", r"/ stepper", "stepper motor"), ("PAROL6", r"belt /|pulley|tension bearing", "belt and pulleys"),
    ("PAROL6", r"coupler / shaft", "shaft coupler"), ("PAROL6", r"/ bearing \d", "joint bearing"), ("PAROL6", r"pneumatic gripper / mhz", "gripper"), ("PAROL6", r"pneumatic|vacuum|suction|solenoid|4mm to 6mm", "air and vacuum parts"),
    ("PAROL6", r"thermal paste|noctua", "cooling"), ("PAROL6", r"estop|on/off|jst ph", "emergency stop and button"), ("PAROL6", r"limit switch|inductive", "reference switch"), ("PAROL6", r"power supply", "power supply and mains"),
    ("PAROL6", r"control board \||tmc5160|parol control", "driver and control board"), ("PAROL6", r"stlink|usb", "computer connection"), ("PAROL6", r"connector", "cable and connector"), ("PAROL6", r"dowel", "dowel pin"), ("PAROL6", r"epoxy", "glue"),
    ("SO-101", r"servo", "motor with built-in gear"), ("SO-101", r"control board|mounting_plate", "driver and control board"), ("SO-101", r"usb", "computer connection"), ("SO-101", r"power supply", "power supply and mains"),
    ("SO-101", r"clamp", "fixing to the table"), ("SO-101", r"screwdriver", "tool for assembly"), ("SO-101", r"jaw|wrist_roll_follower", "gripper"), ("SO-101", r"\.stl", "structural part, printed"),
]]
SPLIT = {"reBot": lambda t: "cable holder" if re.search("clip|fixing|back cable", t, re.I) else "cable and connector", "OpenArm": lambda t: "camera"}


def clean(s):
    s = re.sub(r"<[^>]*>|!\[[^\]]*\]\([^)]*\)", " ", s)
    return re.sub(r"\s+", " ", re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", s)).replace("`", "").replace("**", "").strip()


def tables(path):
    """(heading, header cells, row cells) of every markdown table row"""
    head, H, was = "", None, False
    for l in path.read_text(encoding="utf8").splitlines():
        if l.startswith("#"):
            head = clean(l.lstrip("# "))
        if l.strip().startswith("|"):
            c = [clean(q) for q in l.strip().strip("|").split("|")]
            if not was:
                H = c
            elif not all(re.fullmatch(r":?-+:?", q) for q in c):
                yield head, H, c
        was = l.strip().startswith("|")


def number(s):
    m = re.search(r"\d+", str(s))
    return int(m[0]) if m else None


def lines():
    """arm, section, item, specification, quantity"""
    for h, H, c in tables(RB):
        q = next((i for i, k in enumerate(H) if k in ("Qty", "Quantity")), None)
        if q is None or "Step" in H:
            continue
        n = {k: v for k, v in zip(H, c)}
        yield "reBot", h, c[0], n.get("File Name") or n.get("Specification / Model") or n.get("Specification") or "", number(c[q])
    for h, H, c in tables(PA):
        q = H.index("Quantity")
        yield "PAROL6", h, c[0], " ".join(c[1:q]) + " " + (c[q + 1] if q + 1 < len(c) and h in ("Bearings", "Motors", "Pulleys") else ""), number(c[q])
    for h, H, c in tables(SO):
        if h == "Parts for One Follower Arm:" and c[0] != "Total":
            yield "SO-101", h, c[0], "", number(c[1])
        elif h in ("Common Parts", "Follower‑Specific Parts") or h.startswith("Follower") and H[0] == "Part":
            yield "SO-101", h, c[0], "", 1
    import openpyxl
    for s in openpyxl.load_workbook(OA, read_only=True, data_only=True):
        h = ""
        for r in s.iter_rows(values_only=True):
            r = [v for v in r if v is not None]
            if len(r) == 1:
                h = str(r[0])
            elif r and isinstance(r[0], (int, float)):
                yield "OpenArm", h, str(r[1]), str(r[2]), number(r[3])


def element(arm, text):
    for a, t, e in RULES:
        if a.pattern == arm and t.search(text):
            return e or SPLIT[arm](text)
    raise ValueError(f"no element for {arm}: {text}")


def against_cad(L):
    """reBot and OpenArm: quantity in the list against pieces in the assembly file"""
    out = []
    R = {r["name"]: r["count"] for r in json.loads((CAD / "_parsed/rebot_rs.json").read_text(encoding="utf8"))}
    seen = Counter()
    for a, h, n, s, q in L:
        if a == "reBot" and re.search(r"\.ste?p", s):
            seen[re.split(r"\.ste?p", s)[0].replace("RSM6-RORATOR", "RSM6-RORATOR").strip()] += q
    for k in sorted(set(seen) | {k for k in R if k[:2] in ("1-", "2-")}):
        out.append(("reBot", k, seen.get(k, 0), R.get(k, 0)))
    b = {"6-BEARING-F6803ZZ-OD26ID17H5": 3, "6-THRUST-BEARING-OD78ID55H5": 1, "9-M-RS06": 3, "9-M-RS00": 4, "5-GEAR-1M16C": 1, "6-SLIDER": 2, "6-RAIL-170": 1}
    out += [("reBot", k, v, R.get(k, 0)) for k, v in b.items()]
    screws = {"KM3*7": "7-KM3-7", "KA3*12": "7-KA3-12", "HM3-8": "7-HM3-8", "HM3-30": "7-HM3-30", "HM4-8": "7-HM4-8", "HM4-16": "7-HM4-16", "HM4-70": "7-HM4-70", "KM3*16": "7-KM3-16", "HM3-6": "7-HM3-6", "HM3-26": "7-HM3-26"}
    for a, h, n, s, q in L:
        if a == "reBot" and n == "Screw":
            k = next(k for k in screws if s.startswith(k + "mm"))
            out.append(("reBot", "screw " + k, q, R.get(screws[k], 0)))
    O = {re.sub(r"_+simplified$", "", r["name"]): 0 for r in json.loads((CAD / "_parsed/openarm.json").read_text(encoding="utf8"))}
    for r in json.loads((CAD / "_parsed/openarm.json").read_text(encoding="utf8")):
        O[re.sub(r"_+simplified$", "", r["name"])] += r["count"]
    T = Counter()
    for a, h, n, s, q in L:
        if a == "OpenArm" and h in ("Arm (Right and Left)", "End efector (Right and Left)") and re.fullmatch(r"(CBE|SCB|CBSTNR|MSGS|FL|MR|B68)[\w-]+", s):
            T[s] += q
    out += [("OpenArm", k, v, next((c for o, c in O.items() if o.strip().rstrip("_ ") == k), 0)) for k, v in T.items()]
    return out


def holding_power(load, share, n=6000):
    """copper loss of reBot's motors while it stands still, W: 3 I^2 R of the phases = 1.5 I^2 R(line to line), I effective; the current between the maker's rated and peak points"""
    import pinocchio as pin
    m = pin.buildModelFromUrdf(str(ROOT / "examples/rebot_b601_rs/model/rebot_b601_rs.urdf"))
    f = m.frames[m.getFrameId("gripper_end")]
    m.appendBodyToJoint(f.parentJoint, pin.Inertia(max(load, 1e-9), np.zeros(3), np.zeros((3, 3))), f.placement)
    d, rng = m.createData(), np.random.default_rng(4)
    rated, peak = np.array([11] * 3 + [5] * 3), np.array([36] * 3 + [14] * 3)
    Ir, Ip, R = np.array([10.1] * 3 + [3.3] * 3), np.array([40.3] * 3 + [11.] * 3), np.array([.23] * 3 + [1.5] * 3)
    Q = rng.uniform(m.lowerPositionLimit, m.upperPositionLimit, (n, m.nq))
    best = []

    def one(q):
        t = np.abs(pin.computeGeneralizedGravity(m, d, q)[:6])
        I = np.where(t <= rated, t / rated * Ir, Ir + (t - rated) / (peak - rated) * (Ip - Ir))
        pin.forwardKinematics(m, d, q)
        w = np.hypot(*(d.oMi[f.parentJoint].act(f.placement.translation) - d.oMi[2].translation)[:2])
        return w, (1.5 * I ** 2 * R), t
    V = [one(q) for q in Q]
    far = Q[np.argsort([-v[0] for v in V])[:20]]
    for s in np.geomspace(.3, .003, 40):
        T = np.concatenate([far, np.clip(far.repeat(6, 0) + rng.normal(0, s, (120, m.nq)), m.lowerPositionLimit, m.upperPositionLimit)])
        far = T[np.argsort([-one(q)[0] for q in T])[:20]]
    V += [one(q) for q in far]
    w = np.array([v[0] for v in V])
    P, t = np.array([v[1] for v in V]), np.array([v[2] for v in V])
    ok = (t <= peak).all(1)
    k = np.flatnonzero(ok & (np.abs(w / w.max() - share) < (.01 if share == 1 else .03)))
    return P[k].sum(1), P[k].max(1)


def main():
    L = list(lines())
    rows = defaultdict(list)
    for a, h, n, s, q in L:
        e = element(a, f"{h} / {n} / {s}")
        step, label, v3, v4 = E[e]
        for k, v in dict(arm=a, section=h, item=n, specification=s.strip()[:90], quantity=q if q is not None else "", element=e, step=step, chapter=label, version_3=v3, version_4=v4).items():
            rows[k].append(v)
    with exprec.run("bom-coverage", question="Is every line of four open arms' parts lists covered by a step of the cookbook's design workflow?", inputs=[RB, PA, SO, OA], settings=dict(arms=["reBot B601-RS", "OpenArm 2.0", "PAROL6", "SO-101"])) as x:
        x.table("lines", rows, about=dict(version_3="yes: rule with a number or a check; partly: only named or general; no: not mentioned; judged by the author of the book"))
        C = Counter(zip(rows["element"], rows["arm"]))
        A = ["reBot", "OpenArm", "PAROL6", "SO-101"]
        x.table("elements", dict(element=list(E), step=[v[0] for v in E.values()], chapter=[v[1] for v in E.values()], **{a: [C[e, a] for e in E] for a in A}, version_3=[v[2] for v in E.values()], version_4=[v[3] for v in E.values()]), note="number of list lines, not pieces")
        for a in A:
            n = [i for i, b in enumerate(rows["arm"]) if b == a]
            f = lambda v: ", ".join(f"{w} {sum(rows[v][i] == w for i in n)}" for w in ("yes", "partly", "no"))
            x.finding(f"{a}: {len(n)} lines; version 3: {f('version_3')}; version 4: {f('version_4')}")
        x.finding(f"all: {len(L)} lines; " + "; ".join(f"{v}: " + ", ".join(f"{w} {rows[v].count(w)}" for w in ("yes", "partly", "no")) for v in ("version_3", "version_4")))
        for e in E:
            x.finding(f"{e}: " + ", ".join(f"{a} {C[e, a]}" for a in A))
        D = against_cad(L)
        x.table("against_cad", dict(arm=[d[0] for d in D], part=[d[1] for d in D], in_list=[d[2] for d in D], in_assembly=[d[3] for d in D], difference=[d[2] - d[3] for d in D]), note="screws of reBot are listed with a plus sign (spares included)")
        for d in D:
            if d[2] != d[3]:
                x.finding(f"list against assembly, {d[0]} {d[1]}: list {d[2]}, assembly {d[3]}")
        T = defaultdict(list)
        for load in (0., 1., 2.5):
            for share in (.7, 1.):
                P, top = holding_power(load, share)
                for k, v in dict(load_kg=load, share=share, poses=len(P), median_W=np.median(P), max_W=P.max(), hottest_motor_W=top.max(), median_hottest_W=np.median(top), max_A_48V=P.max() / 48).items():
                    T[k].append(v)
        x.table("rebot_holding_power", T, units=dict(load_kg="kg", median_W="W", max_W="W", hottest_motor_W="W", max_A_48V="A"), note=f"copper loss only, 20 C winding; rated operation: RS06 {1.5 * 10.1 ** 2 * .23:.0f} W, RS00 {1.5 * 3.3 ** 2 * 1.5:.0f} W per motor, with the maker's cooling plate; supply in the list: 600 W")
        for i in range(len(T["share"])):
            x.finding("reBot holding: " + ", ".join(f"{k} {v[i]:.3g}" for k, v in T.items()))
        g = 9.81
        B = dict(check=[], value=[], unit=[])
        for k, v, u in [("reBot finger force at rated torque, two racks", 5 / (2 * .008), "N"), ("reBot finger force at peak torque", 14 / (2 * .008), "N"),
                        ("PAROL6 gripper: load at 34 N and 20 times the weight", 34 / 20 / g, "kg"), ("PAROL6 gripper: load at 34 N and 10 times the weight", 34 / 10 / g, "kg"),
                        ("PAROL6 belt pull, joint 1 (96 teeth)", 2.829 / (96 * .003 / 2 / np.pi), "N"), ("PAROL6 belt pull, joint 3 (42 teeth)", 5.537 / (42 * .003 / 2 / np.pi), "N"), ("PAROL6 belt pull, joints 4 and 5 (48 teeth)", 1.224 / (48 * .003 / 2 / np.pi), "N"),
                        ("reBot clamp force for 38.9 N m on a base of 0.15 m, factor 2", 2 * 38.9 / .15, "N"),
                        ("reBot main cable: voltage drop, 1.4 m, 0.82 mm2, 10 A", .0175 * 2 * 1.4 / .82 * 10, "V"), ("SO-101: six servos at stall", 6 * 2.5, "A")]:
            B["check"].append(k), B["value"].append(float(v)), B["unit"].append(u)
            x.finding(f"{k}: {v:.3g} {u}")
        x.table("checks", B)


if __name__ == "__main__":
    sys.exit(main())
