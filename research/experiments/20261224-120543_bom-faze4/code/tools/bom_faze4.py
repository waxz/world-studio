"""A fifth open arm (Faze4) against the unchanged cookbook version 4: every line of its parts list, the list against the building guide and the print files, joint torque, and the loads in its printed cycloidal gearboxes.
    python tools/bom_faze4.py"""
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import openpyxl
import pypdf
import trimesh

import bom_coverage as bc
import exprec

D = bc.CAD / "faze4"
M = D / "Faze4-Robotic-arm-master"
BOM, GUIDE, URDF = M / "BOM_7_11_2023.xlsx", M / "Assembly instructions 3.1.pdf", M / "URDF_FAZE4/urdf/Final_light_assembly_URDF.urdf"
STL = D / "STL_V2/STL_V2/STL"
# (workflow step, chapter, version 4 as it was, version 5)
E = {k: (v[0], v[1], v[3], v[3]) for k, v in bc.E.items()}
E["own gearbox: printed parts"] = (4, "cyclo", "partly", "yes")          # version 4 only names the type in the table of gears
E["own gearbox: rollers and their bearings"] = (4, "cyclo", "no", "yes")
E["cable guide inside the arm"] = (9, "joint", "yes", "yes")
RULES = [(re.compile(t, re.I), e) for t, e in [
    (r"^(ball b.*(3x8x4|3x10x4|5x10x4)|j\d ring (rollers|spacers)|joint \d ring spacers?|joint \d output spacers)", "own gearbox: rollers and their bearings"),
    (r"cyclo|eccentric|^joint [2345] output shaft", "own gearbox: printed parts"), (r"^ball b", "joint bearing"),
    (r"pulley|belt", "belt and pulleys"), (r"nema 14.*gearbox", "stepper motor"), (r"nema", "stepper motor"), (r"sensor'?$|limit switch|limit trigger|switch trigger", "reference switch"),
    (r"pneumatic|m12 nuts", "air and vacuum parts"), (r"screw|nuts|insert", "screw, nut, insert, spacer"), (r"gripper", "gripper"), (r"lid$|wrist cover|switch cover$", "cover, filler, handle"), (r"wires$", "cable guide inside the arm"),
    (r"", "structural part, printed")]]


def lines():
    s = openpyxl.load_workbook(BOM, data_only=True).worksheets[0]
    head = ""
    for r in range(1, s.max_row + 1):
        c, d, e = (s.cell(r, k).value for k in (3, 4, 5))
        if c and str(c).endswith(":") and not str(c).startswith("Total"):
            head = str(c)[:-1]
        elif c and not re.match("Total|Some|diameter|Type|Name", str(c)):
            q = e if head == "Screws" else d
            yield head, " ".join(str(c).split()), int(q)
    for r in range(7, s.max_row + 1):
        if s.cell(r, 7).value:
            yield "3D printed", " ".join(str(s.cell(r, 7).value).split()), int(s.cell(r, 8).value)


def kind(t):
    """one key for a screw, nut, insert or bearing"""
    b = re.search(r"\d+x\d+x\d+", t)
    if b:
        return b[0]
    d = re.search(r"M\d+", t)[0]
    if re.search("nut", t, re.I):
        return d + " nut"
    if "insert" in t:
        return d + " insert"
    return f"{d}x{re.search(r'M[0-9]+ *([0-9]+)', t)[1]}" + (" set" if "set" in t else "")


ROW = re.compile(r"((?:[Bb]all bearing )?(?:M\d+ ?[\d -]*(?:mm)?(?: ?HEX| ?IMBUS| ?brass| ?set)*[a-z M\-\d()]*?(?:screws?|nuts?|inserts)(?: \(usually included with sensor\))?|\d+x\d+x\d+(?: or 3x10x4)?(?: ball bearing)?)) (\d+) (\d)(?!\d)")


def guide():
    """quantities of the building guide, summed over its steps; a row of the guide is: name, quantity, position"""
    C, opt = Counter(), Counter()
    for i, p in enumerate(pypdf.PdfReader(GUIDE).pages[3:], 4):
        t = " ".join(p.extract_text().split())
        for n, q, _ in ROW.findall(t):
            if "Return" in n or n.startswith("M2 screw and"):
                n = "M3 4mm set screw"
            if "M12 nuts" in n:
                n = "M12 nuts"
            k = kind(re.sub(r"(M\d+) HEX", r"\1", n).replace("20 -25", "20"))
            (opt if i == 16 and (int(q) == 4 or (int(q) == 2 and "15mm" in n)) else C)[k] += int(q)
    C["20x27x4"] += 2                                     # note in the text of page 47, together with a second nut and set screw
    C["M3 nut"] += 1
    C["M3x4 set"] += 1
    return C, opt


def cyclo(T, z, e, R, pins, n=720):
    """largest force on one roller, N, and number of rollers in contact. A rigid disc on equal springs: the line of force of every roller passes the pitch point at e*(z+1) from the ring centre; only rollers with a positive lever carry.
    T: torque of one disc in N mm; z lobes; e eccentricity; R radius of the pin circle; pins really built"""
    worst, k = 0, 0
    for a in np.linspace(0, 2 * np.pi, n, endpoint=False):
        phi = 2 * np.pi * np.arange(pins) / pins - a
        P = np.stack([R * np.cos(phi), R * np.sin(phi)], 1)
        u = np.array([e * (z + 1), 0]) - P
        u /= np.linalg.norm(u, axis=1)[:, None]
        q = P - [e, 0]                                    # lever about the centre of the disc
        l = q[:, 0] * u[:, 1] - q[:, 1] * u[:, 0]
        l = np.clip(l, 0, None)
        F = T * l / (l ** 2).sum()
        if F.max() > worst:
            worst, k = F.max(), int((F > .05 * F.max()).sum())
    return worst, k


def gravity(scale):
    """gravity torque of joints 2, 3, 5 with the published model, N m: largest over poses; and the added torque per kg at the tool"""
    import pinocchio as pin
    m = pin.buildModelFromUrdf(str(URDF))
    for i in range(1, m.njoints):
        m.inertias[i] = pin.Inertia(m.inertias[i].mass * scale, m.inertias[i].lever, m.inertias[i].inertia * scale)
    d = m.createData()
    pin.seed(2)
    own = np.zeros(6)
    m2 = m.copy()
    m2.inertias[6] = pin.Inertia(m.inertias[6].mass + 1, m.inertias[6].lever * m.inertias[6].mass / (m.inertias[6].mass + 1), m.inertias[6].inertia)
    d2 = m2.createData()
    both = np.zeros(6)
    for _ in range(20000):
        q = pin.randomConfiguration(m2)
        both = np.maximum(both, abs(pin.computeGeneralizedGravity(m2, d2, q)))
        own = np.maximum(own, abs(pin.computeGeneralizedGravity(m, d, q)))
    return own, both


def main():
    L = list(lines())
    rows = defaultdict(list)
    for h, n, q in L:
        e = next(e for t, e in RULES if t.search(n))
        step, ch, a, b = E[e]
        for k, v in dict(arm="Faze4", section=h, item=n, quantity=q, element=e, step=step, chapter=ch, version_4=a, version_5=b).items():
            rows[k].append(v)
    with exprec.run("bom-faze4", question="Does cookbook version 4, written before this arm was looked at, cover every line of the parts list of Faze4?", inputs=[BOM, GUIDE, URDF], settings=dict(arm="Faze4", list="7 November 2023", guide="3.1")) as x:
        x.table("lines", rows)
        C, Q = Counter(rows["element"]), Counter()
        for e, q in zip(rows["element"], rows["quantity"]):
            Q[e] += q
        use = [e for e in E if C[e]]
        x.table("elements", dict(element=use, step=[E[e][0] for e in use], chapter=[E[e][1] for e in use], lines=[C[e] for e in use], pieces=[Q[e] for e in use], version_4=[E[e][2] for e in use], version_5=[E[e][3] for e in use]))
        for e in use:
            x.finding(f"{e}: {C[e]} lines, {Q[e]} pieces, version 4 {E[e][2]}, version 5 {E[e][3]}")
        for v in ("version_4", "version_5"):
            x.finding(f"{v}: {len(L)} lines: " + ", ".join(f"{w} {rows[v].count(w)}" for w in ("yes", "partly", "no")) + "; pieces: " + ", ".join(f"{w} {sum(q for q, s in zip(rows['quantity'], rows[v]) if s == w)}" for w in ("yes", "partly", "no")))
        b, p = sum(q for h, _, q in L if h != "3D printed"), sum(q for h, _, q in L if h == "3D printed")
        x.finding(f"sum of the list: bought {b} (list says 764), printed {p} (list says 197)")
        G, opt = guide()
        B = Counter()
        for h, n, q in L:
            if h != "3D printed" and re.search(r"M\d+ .*(screw|nuts|insert)|M\d+ nuts|\dx\d+x\d", n) and "Nema" not in n:
                B[kind(n)] += q
        keys = sorted(set(B) | set(G))
        x.table("list_against_guide", dict(part=keys, in_list=[B[k] for k in keys], in_guide=[G[k] for k in keys], optional_in_guide=[opt[k] for k in keys], difference=[B[k] - G[k] for k in keys]))
        x.finding("same in list and guide: " + ", ".join(f"{k} {B[k]}" for k in keys if B[k] == G[k]))
        for k in keys:
            if B[k] != G[k]:
                x.finding(f"list against guide, {k}: list {B[k]}, guide {G[k]}, optional {opt[k]}")
        norm = lambda s: " ".join(sorted(re.sub(r"[^a-z0-9]+", " ", s.lower().replace("j5", "joint 5").replace("j4", "joint 4").replace("spacers", "spacer").replace("rotating base", "rotatingbase")).split()))
        F = {norm(f.stem): f for f in STL.rglob("*.STL")}
        P = {norm(n): n for h, n, _ in L if h == "3D printed"}
        x.finding("in the list, no file with the same name: " + "; ".join(sorted(v for k, v in P.items() if k not in F)))
        x.finding("file, not in the list with the same name: " + "; ".join(sorted(f.stem for k, f in F.items() if k not in P)))
        big = max(((f.stem, *sorted(trimesh.load(f).extents)[::-1]) for f in STL.rglob("*.STL")), key=lambda t: t[1])
        x.finding(f"longest print: {big[0]} {big[1]:.0f} x {big[2]:.0f} x {big[3]:.0f} mm; printer needed by the maker 250 x 210 x 200")
        mass = sum(float(l.find("inertial/mass").get("value")) for l in ET.parse(URDF).getroot().iter("link"))
        x.finding(f"mass of the published model {mass:.2f} kg; the project states 14 to 15 kg")
        hold = np.array([1.16, 2.83, 1.26, .45, .45]) * [25, 27, 15, 11.846, 11]
        cur = np.array([1., 2.7 / 4, 2.2 / 2.8, 1.2 / 2, 1.2 / 2])
        T = defaultdict(list)
        for name, s in (("model as published", 1.), ("scaled to 14.5 kg", 14.5 / mass)):
            own, both = gravity(s)
            for j in range(5):
                for k, v in dict(masses=name, joint=j + 1, own_weight_Nm=own[j], with_1kg_Nm=both[j], motor_holding_times_ratio_Nm=hold[j], at_current_of_guide_Nm=hold[j] * min(cur[j], 1)).items():
                    T[k].append(v)
                x.finding(f"{name}, joint {j + 1}: own weight {own[j]:.2f}, with 1 kg {both[j]:.2f}, holding torque x ratio {hold[j]:.1f}, at the guide's current {hold[j] * min(cur[j], 1):.1f} N m")
            j2 = (hold[1] * cur[1] / 2 - own[1]) / (both[1] - own[1])
            x.finding(f"{name}: load at the flange with half of joint 2's holding torque in reserve, gear without friction: {j2:.2f} kg; joint 3: {(hold[2] * cur[2] / 2 - own[2]) / (both[2] - own[2]):.2f} kg")
        x.table("torque", T, note="gear without friction; the load sits at the flange; motor torque from the seller's names of the parts linked in the list")
        m = trimesh.load(STL / "Wrist/Joint 6 output shaft.STL")
        ax, H = int(np.argmin(m.extents)), defaultdict(list)
        for f in np.linspace(.03, .97, 40):
            o = m.bounds[0].copy()
            o[ax] += f * m.extents[ax]
            sec = m.section(np.eye(3)[ax], o)
            for P in sec.to_2D()[0].polygons_full if sec is not None else []:
                for i in P.interiors:
                    h = np.array(i.coords)
                    c = (h.max(0) + h.min(0)) / 2
                    H[round(float(np.ptp(h[:, 0])), 1)].append(round(float(P.exterior.distance(__import__("shapely").Point(c)) - np.ptp(h[:, 0]) / 2), 1))
        x.finding("holes in the joint 6 output shaft (12 inserts M3), diameter mm: number of sections, thinnest outer wall mm: " + "; ".join(f"{k}: {len(v)}, {min(v)}" for k, v in sorted(H.items())))
        O = defaultdict(list)
        for j, z, e, R, pins, per_pin, tq in ((1, 15, 1.2, 37.57, 16, 3, hold[0] / 25 * 15), (2, 27, 1.3, 42.58, 14, 3, hold[1]), (3, 15, 1.2, 37.57, 16, 3, hold[2]), (4, 11, 1.5, 32.1, 12, 2, hold[3] / 11.846 * 11), (5, 11, 1.5, 32.1, 12, 2, hold[4])):
            f, k = cyclo(tq * 1000 / 2, z, e, R, pins)
            K = e * (z + 1) / R
            f14 = cyclo(tq * 1000 / 2, z, e, R, z + 1)[0]
            for a, v in dict(joint=j, lobes=z, eccentricity_mm=e, pin_circle_mm=R, pins_built=pins, pins_full=z + 1, torque_Nm=tq, force_N=f, rollers_in_contact=k, force_all_pins_N=f14, rule_4T_N=4 * tq * 500 / (K * z * R), static_limit_N=179.).items():
                O[a].append(v)
            x.finding(f"cycloid joint {j}: {tq:.1f} N m, largest roller force {f:.0f} N on {k} rollers in contact, with all {z + 1} pins {f14:.0f} N, rule 4T/(K z R) {4 * tq * 500 / (K * z * R):.0f} N; K {K:.2f}; one bearing 3x8x4 holds 179 N at rest")
        x.table("cycloid", O, note="two discs share the torque equally; equal stiffness, no gaps; geometry from the STEP files of the discs")
        for n, tq, z in (("joint 1, 60 teeth", hold[0], 60), ("joint 4, 28 teeth", hold[3], 28), ("joint 5, 28 teeth", hold[4], 28)):
            x.finding(f"belt pull {n}: {2 * tq / (z * .005 / np.pi):.0f} N (HTD 5M, 10 mm wide)")


if __name__ == "__main__":
    sys.exit(main())
