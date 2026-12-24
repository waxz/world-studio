"""Four open robot arms (five models) as a test of the design cookbook: torque and payload rules against the makers' claims, making rules against the design files.
    python tools/study_open_arms.py        Units N, mm, kg, N m where named."""
import multiprocessing as mp
import re
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import numpy as np

import exprec

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "research/papers/cad_files"
G9 = 9.81
RS, DM, P6 = "examples/rebot_b601_rs/model/rebot_b601_rs.urdf", "examples/rebot_b601_dm/model/rebot_b601_dm.urdf", "examples/parol6/model/parol6_print.urdf"
OA, SO = "examples/robots/openarm_v2/openarm_v2_left.urdf", "research/papers/cad_files/so101/urdf/so101_new_calib.urdf"
# rated and peak: joint side, N m. reBot, OpenArm: motor makers' values. PAROL6: holding and moving current, 0.8 gear efficiency assumed (examples/parol6). SO-101: servo's rated load and stall torque, 7.4 V or 12 V.
# shoulder: number of the lifting joint; elbow, wrist: first body of the forearm / of the wrist; claims: (kg, share of the reach, condition)
ARMS = {
    "reBot B601-RS": dict(urdf=RS, tool="gripper_end", rated=[11] * 3 + [5] * 3, peak=[36] * 3 + [14] * 3, lift=2, wrist=4, claims=[(2.5, .7, "at 70 % of the reach, time not stated"), (5., None, "short test, distance not stated")]),
    "reBot B601-DM": dict(urdf=DM, tool="end_link", rated=[9] * 3 + [3] * 3, peak=[27] * 3 + [7] * 3, lift=2, wrist=4, claims=[(1.5, .7, "without gripper, at 70 % of the reach, time not stated")], off=("end_link", "finger_left_link", "finger_right_link")),
    "OpenArm 2.0": dict(urdf=OA, tool=("ee_base_link", (0, 0, -.170)), rated=[20, 20, 9, 9, 3, 3, 3], peak=[40, 40, 27, 27, 7, 7, 7], lift=2, wrist=5, claims=[(4.1, 1., "1 minute, stretched"), (6., 1., "a few seconds, stretched")]),
    "PAROL6": dict(urdf=P6, tool="tcp", rated=[1.98, 7.07, 4.43, .98, .98, .96], peak=[2.829, 8.84, 5.537, 1.224, 1.224, 1.088], lift=2, wrist=4, claims=[(.5, 1., "lower value, whole workspace"), (1., None, "upper value, condition not stated")]),
    "SO-101, 7.4 V": dict(urdf=SO, tool="gripper_frame_link", rated=[.49] * 5, peak=[1.91] * 5, lift=2, wrist=4, claims=[(.5, None, "shop value, no condition")]),
    "SO-101, 12 V": dict(urdf=SO, tool="gripper_frame_link", rated=[.98] * 5, peak=[2.94] * 5, lift=2, wrist=4, claims=[(.5, None, "shop value, no condition")]),
}
RESERVE, ACC = 1.3, 8.                                   # the cookbook's reserve and joint acceleration, rad/s2


def dynamics(job):
    name, a, n = job
    import pinocchio as pin
    tree = ET.parse(ROOT / a["urdf"])
    for l in tree.getroot().iter("link"):
        if l.get("name") in a.get("off", ()):                             # payload stated without the gripper
            l.find("inertial/mass").set("value", "1e-6")
            for t in l.find("inertial/inertia").attrib:
                l.find("inertial/inertia").set(t, "1e-9" if t in ("ixx", "iyy", "izz") else "0")
    m = pin.buildModelFromXML(ET.tostring(tree.getroot(), encoding="unicode"))
    k, off = (a["tool"], (0, 0, 0)) if isinstance(a["tool"], str) else a["tool"]
    f, nj = m.frames[m.getFrameId(k)], len(a["rated"])
    at = f.placement * pin.SE3(np.eye(3), np.array(off, float))
    loaded = m.copy()
    loaded.appendBodyToJoint(f.parentJoint, pin.Inertia(1., np.zeros(3), np.zeros((3, 3))), at)
    d, e, rng = m.createData(), loaded.createData(), np.random.default_rng(3)
    lo, hi = m.lowerPositionLimit, m.upperPositionLimit

    def one(q):
        g, g1 = pin.computeGeneralizedGravity(m, d, q)[:nj].copy(), pin.computeGeneralizedGravity(loaded, e, q)[:nj].copy()
        pin.forwardKinematics(m, d, q)
        p = d.oMi[f.parentJoint].act(at.translation)
        w = np.hypot(*(p - d.oMi[a["lift"]].translation)[:2])
        J, J1 = np.diag(pin.crba(m, d, q))[:nj].copy(), np.diag(pin.crba(loaded, e, q))[:nj].copy()
        return w, g, g1 - g, J, J1 - J

    Q = rng.uniform(lo, hi, (n, m.nq))
    Q[:, nj:] = 0
    # stretched poses are rare among random ones: start from the farthest and improve them by small random steps
    far = Q[np.argsort([-one(q)[0] for q in Q])[:20]]
    for s in np.geomspace(.3, .002, 60):
        T = np.concatenate([far, np.clip(far.repeat(12, 0) + rng.normal(0, s, (240, m.nq)), lo, hi)])
        T[:, nj:] = 0
        far = T[np.argsort([-one(q)[0] for q in T])[:20]]
    near = np.clip(far.repeat(100, 0) + rng.normal(0, .15, (2000, m.nq)), lo, hi)
    near[:, nj:] = 0
    Q = np.concatenate([Q, far, near])
    R = [one(q) for q in Q]
    w, g, b, J, Jb = (np.array(v) for v in zip(*R))
    reach, rated, peak = w.max(), np.array(a["rated"], float), np.array(a["peak"], float)

    def most(limit, A, B):
        """largest load per pose with |A + load B| <= limit in every joint; 0 if the arm alone is too heavy"""
        with np.errstate(divide="ignore", invalid="ignore"):
            x = np.where(np.abs(B) > 1e-9, (limit - A * np.sign(B)) / np.abs(B), np.inf)
        x = np.where(np.abs(A) > limit, 0, x)
        return x.min(1), x.argmin(1)

    hold, who = most(rated, g, b)
    short, why = most(peak, g, b)
    # moving: the acceleration of the joint itself, in the direction of gravity (worst case)
    s = np.where(g == 0, 1, np.sign(g))
    move, _ = most(peak / RESERVE, g + s * J * ACC, b + s * Jb * ACC)
    out = dict(arm=name, reach=reach * 1e3, mass=sum(i.mass for i in m.inertias[1:]) + m.inertias[0].mass)
    for tag, share in (("100", 1.), ("70", .7)):
        S = np.flatnonzero(np.abs(w / reach - share) < (.01 if share == 1 else .02))
        out |= {f"hold_{tag}": hold[S].min(), f"hold_best_{tag}": np.quantile(hold[S], .9), f"short_{tag}": short[S].min(), f"move_{tag}": move[S].min(), f"joint_{tag}": int(who[S[hold[S].argmin()]]) + 1, f"peak_joint_{tag}": int(why[S[short[S].argmin()]]) + 1, f"poses_{tag}": len(S)}
    # the shoulder's torque in the farthest pose: load, arm, wrist; and the estimate with every body's mass halfway between its joint and the next
    q, L = far[0], a["lift"]
    pin.forwardKinematics(m, d, q)
    P = [d.oMi[j].translation.copy() for j in range(m.njoints)]
    tip = d.oMi[f.parentJoint].act(at.translation)
    P0, own, rough, wrist = P[L], 0., 0., 0.
    out_dir = (tip - P0) * [1, 1, 0] / np.linalg.norm((tip - P0)[:2])
    for j in range(L, m.njoints):
        c = d.oMi[j].act(m.inertias[j].lever)
        end = P[j + 1] if j + 1 < min(m.njoints, nj + 1) else tip
        t = m.inertias[j].mass * G9 * ((c - P0) @ out_dir)
        own += t
        wrist += t if j >= a["wrist"] else 0
        rough += m.inertias[j].mass * G9 * (((P[j] + end) / 2 if j <= nj else tip) - P0) @ out_dir
    kg = a["claims"][0][0]
    out |= dict(claim_kg=kg, load_Nm=kg * G9 * reach, own_Nm=own, exact_Nm=abs(one(q)[1][L - 1]), rough_Nm=rough, wrist_share=wrist / own, factor=(own + kg * G9 * reach) / (kg * G9 * reach),
                wrist_kg=sum(m.inertias[j].mass for j in range(a["wrist"], m.njoints)), arm_kg=sum(m.inertias[j].mass for j in range(L, m.njoints)))
    return out


def play(b_deg, urdf, tool, nj, n=20000):
    """movement of the tool if every joint can turn freely by b_deg in total: 95 % radius sideways and largest, mm (random poses, every joint somewhere in its gap)"""
    import pinocchio as pin
    m = pin.buildModelFromUrdf(str(ROOT / urdf))
    d, rng, k = m.createData(), np.random.default_rng(5), m.getFrameId(tool)
    b, r = np.radians(np.array(b_deg)), []
    for _ in range(n):
        q = rng.uniform(m.lowerPositionLimit, m.upperPositionLimit)
        J = pin.computeFrameJacobian(m, d, q, k, pin.LOCAL_WORLD_ALIGNED)[:3, :nj] * 1e3
        r.append((np.linalg.norm(J @ (rng.choice([-.5, .5], nj) * b)), (np.linalg.norm(J, axis=0) * b).sum()))
    r = np.array(r)
    return np.quantile(r[:, 0], [.5, .95]), r[:, 1].max()


# ---------------------------------------------------------------- design files
def faces(shape):
    from cad_parts import (BRepAdaptor_Surface, GeomAbs_Cylinder, TopAbs_FACE, TopAbs_REVERSED, each, face_of)
    out = []
    for f in each(shape, TopAbs_FACE):
        f = face_of(f)
        a = BRepAdaptor_Surface(f)
        if a.GetType() != GeomAbs_Cylinder:
            continue
        c = a.Cylinder()
        D, p = c.Axis().Direction(), c.Axis().Location()
        D, p = np.array([D.X(), D.Y(), D.Z()]), np.array([p.X(), p.Y(), p.Z()])
        v = sorted((a.FirstVParameter(), a.LastVParameter()))
        s = np.sign(D[np.argmax(np.abs(D))])
        z = sorted(s * (p @ D + t) for t in v)
        D = D * s
        out.append(dict(inside=(f.Orientation() == TopAbs_REVERSED) == c.Position().Direct(), r=round(c.Radius(), 3), deg=np.degrees(abs(a.LastUParameter() - a.FirstUParameter())), z=z, axis=tuple(np.round(D, 2) + 0.), foot=tuple(np.round(p - D * (p @ D), 1) + 0.)))
    return out


def shapes(path):
    from cad_parts import (STEPCAFControl_Reader, TCollection_ExtendedString, TDF_LabelSequence, TDocStd_Document, XCAFDoc_DocumentTool, XCAFDoc_ShapeTool, name)
    doc, r = TDocStd_Document(TCollection_ExtendedString("x")), STEPCAFControl_Reader()
    r.SetNameMode(True)
    r.ReadFile(str(path))
    r.Transfer(doc)
    L = TDF_LabelSequence()
    XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).GetShapes(L)
    return {name(L.Value(i)): XCAFDoc_ShapeTool.GetShape_s(L.Value(i)) for i in range(1, L.Length() + 1) if XCAFDoc_ShapeTool.IsSimpleShape_s(L.Value(i))}


def geometry(job):
    """holes, inside corners and bends of the metal parts of one file"""
    from cad_parts import measure
    arm, path, keep = job
    H, C, B, P = [], [], [], []
    for part, s in shapes(path).items():
        if not re.search(keep, part) or "cover" in part or "RACK" in part:             # the rack is bought
            continue
        v = measure(s)
        F, thick = faces(s), 20 * v["volume_cm3"] / v["area_cm2"]              # mean thickness of a sheet: twice volume over surface, mm
        flat = min(v["size_mm"])
        # bends: an inside and an outside cylinder on one axis, their distance is the sheet's thickness, and the axis is longer than that
        bends = []
        for f in F:
            if f["inside"] and 20 < f["deg"] < 170:
                for g in F:
                    t = g["r"] - f["r"]
                    if not g["inside"] and g["axis"] == f["axis"] and np.allclose(g["foot"], f["foot"], atol=.25) and abs(g["deg"] - f["deg"]) < 6 and .5 <= t <= 6 and thick * .8 < t < thick * 1.35 and np.ptp(f["z"]) > 2 * t:
                        bends.append(dict(arm=arm, part=part, thickness_mm=round(t, 2), radius_mm=f["r"], ratio=f["r"] / t, angle_deg=round(f["deg"])))
                        f["bend"] = g["bend"] = True
                        break
        B += bends
        holes = defaultdict(lambda: [0., [], 0.])
        for f in F:
            if f["inside"]:
                h = holes[f["r"], f["axis"], f["foot"]]
                h[0] += f["deg"]
                h[1].append(f["z"])
        for (r, _, _), (deg, z, _) in holes.items():
            if deg < 300 or r > 12:
                continue
            runs = []                                       # one axis can carry holes in several flanges: join only pieces that touch
            for lo, hi in sorted(z):
                if runs and lo <= runs[-1][1] + .3:
                    runs[-1][1] = max(runs[-1][1], hi)
                else:
                    runs.append([lo, hi])
            H += [dict(arm=arm, part=part, diameter_mm=2 * r, depth_mm=round(hi - lo, 2), depth_over_d=(hi - lo) / (2 * r)) for lo, hi in runs]
        for f in F:
            if f["inside"] and not f.get("bend") and 30 < f["deg"] < 170 and f["r"] <= 12 and holes[f["r"], f["axis"], f["foot"]][0] < 300:
                C.append(dict(arm=arm, part=part, radius_mm=f["r"], depth_mm=round(np.ptp(f["z"]), 2), ratio=f["r"] / max(np.ptp(f["z"]), 1e-6)))
        P.append(dict(arm=arm, part=part, kind="bent sheet" if bends else "flat plate" if flat <= 6.05 else "milled block", mean_thickness_mm=round(thick, 2), smallest_size_mm=flat))
    return H, C, B, P


def printed(x):
    """printed upper arms: section, second moments, and the drop and stress they would have as solid PLA"""
    from study_cad_shapes import load, part_mesh, parts, second_moments, section
    so = next(r for r in parts("so101") if r["volume_cm3"] > 50 and any("Upper_arm" in t for t in r["places"][0]["trail"]))
    T = defaultdict(list)
    for arm, m, L, rest, kg in (("PAROL6", load(CAD / "parol6/STL/UPPER_ARM/Upper_arm.STL"), 180., 228., 1.), ("SO-101", part_mesh("so101", so), 116., 300., .5)):
        k = int(np.ptp(m.vertices, 0).argmax())
        I = []
        for at in np.linspace(.35, .65, 7):
            g = section(m, m.bounds[0] + np.ptp(m.vertices, 0) * at, np.eye(3)[k])
            A, Ix, Iy = second_moments(g)
            c = np.ptp(np.array(g.envelope.exterior.coords), 0) / 2
            I.append((A, min(Ix, Iy), max(Ix, Iy), max(c)))
        A, lo, hi, c = np.median(I, 0)
        F, E = kg * G9, 2300.
        # tip drop by the upper arm alone: its end moves and turns, the forearm (rest) carries the turn on
        drop = lambda I2: F / (E * I2) * (L ** 3 / 3 + L ** 2 * rest + L * rest ** 2)
        for k2, v in dict(arm=arm, load_kg=kg, length_mm=L, rest_mm=rest, area_mm2=A, I_min_mm4=lo, I_max_mm4=hi, drop_stiff_way_mm=drop(hi), drop_soft_way_mm=drop(lo), stress_MPa=F * (L + rest) * c / lo).items():
            T[k2].append(v)
    x.table("printed_links", T, units=dict(load_kg="kg", length_mm="mm", drop_stiff_way_mm="mm", drop_soft_way_mm="mm", stress_MPa="MPa"),
            about=dict(I_min_mm4="smaller second moment of the middle section (median of 7 sections)", drop_stiff_way_mm="drop of the tool by the upper arm alone, solid PLA with 2.3 GPa, loaded in its stiffer direction", stress_MPa="at the shoulder end, softer direction: upper bound"),
            note="solid material assumed; a real print with sparse filling is softer, so the drops are lower bounds")
    return T


def table(rows):
    return {k: [r[k] for r in rows] for k in rows[0]} if rows else {}


def main():
    n = 20000
    stl = [(p.stem, p) for p in sorted((CAD / "rebot/hardware/reBot_B601_RS/Metal_Parts").glob("*.st*p"))]
    jobs = [("reBot", p, ".") for _, p in stl] + [("OpenArm", CAD / "openarm_v2/openarm-hardware-2.0.0/OpenArm 2.0/OpenArm_2.0.STEP", r"^(J\d_[A-Z]|end-efector)")]
    with exprec.run("study-open-arms", question="Do the rules of the design cookbook hold on four published open arms?",
                    inputs=[ROOT / a["urdf"] for a in ARMS.values()][:5] + [p for _, p in stl] + [jobs[-1][1], ROOT / "research/requirements/open_arm_reports.csv"], settings=dict(poses=n, reserve=RESERVE, acceleration=ACC)) as x:
        with mp.Pool(14) as pool:
            dyn = pool.map_async(dynamics, [(k, a, n) for k, a in ARMS.items()], chunksize=1)
            geo = pool.map_async(geometry, sorted(jobs, key=lambda j: j[0] != "OpenArm"), chunksize=1)
            pl = {k: pool.apply_async(play, v) for k, v in {"SO-101, 0.5 deg": ([.5] * 5, SO, "gripper_frame_link", 5), "SO-101, 1 deg": ([1.] * 5, SO, "gripper_frame_link", 5),
                  "PAROL6, gearboxes of joints 2, 3, 6": ([0, 20 / 60, 20 / 60 / 1.105, 0, 0, 15 / 60], P6, "tcp", 6)}.items()}
            D, G = dyn.get(), geo.get()
            pl = {k: v.get() for k, v in pl.items()}
        x.table("torque", table(D), units=dict(reach="mm", mass="kg", hold_100="kg", hold_70="kg", load_Nm="N m", own_Nm="N m", rough_Nm="N m"),
                about=dict(hold_100="largest load held without time limit (rated torque in every joint), worst pose at full reach", hold_70="same at 70 % of the reach", hold_best_70="load that the best tenth of the poses at 70 % allows", joint_100="joint that limits it",
                           short_100="same with peak torque", move_100="cookbook rule: peak/1.3 against holding plus 8 rad/s2", factor="shoulder torque with the maker's load over the load's part alone", rough_Nm="own weight's torque if each body's mass is put halfway between its joint and the next",
                           exact_Nm="own weight's torque from the model", wrist_share="part of the own weight's torque caused by the wrist and gripper"),
                note="reach: horizontal distance from the lifting joint's axis to the tool")
        rows = []
        for (k, a), d in zip(ARMS.items(), D):
            for kg, share, cond in a["claims"]:
                t = "70" if share == .7 else "100"
                rows.append(dict(arm=k, claim_kg=kg, condition=cond, compared_at=t + " %" + ("" if share else " (assumed)"), hold_kg=d["hold_" + t], short_kg=d["short_" + t], move_kg=d["move_" + t], claim_over_hold=kg / d["hold_" + t] if d["hold_" + t] > 0 else np.inf, claim_over_short=kg / d["short_" + t] if d["short_" + t] > 0 else np.inf))
        x.table("claims", table(rows), units=dict(claim_kg="kg", hold_kg="kg", short_kg="kg", move_kg="kg"), about=dict(claim_kg="maker's or shop's value"))
        x.table("play", dict(case=list(pl), median_mm=[v[0][0] for v in pl.values()], p95_mm=[v[0][1] for v in pl.values()], largest_sum_mm=[v[1] for v in pl.values()]), units=dict(median_mm="mm", p95_mm="mm"),
                about=dict(median_mm="distance of the tool from its middle place, every joint at one end of its free play, random poses", largest_sum_mm="all joints' plays added, worst pose"))
        H, C, B, P = (sum((g[i] for g in G), []) for i in range(4))
        for t, r in (("holes", H), ("corners", C), ("bends", B), ("parts", P)):
            x.table(t, table(r))
        S = []
        for arm in ("reBot", "OpenArm"):
            h, c, b, p = ([q for q in r if q["arm"] == arm] for r in (H, C, B, P))
            block = {q["part"] for q in p if q["kind"] == "milled block"}
            cm = [q for q in c if q["part"] in block]
            m3 = [q for q in h if 2.4 <= q["diameter_mm"] <= 2.62]
            m4 = [q for q in h if 3.28 <= q["diameter_mm"] <= 3.35]
            S.append(dict(arm=arm, parts=len(p), blocks=len(block), sheets=len({q["part"] for q in b}), holes=len(h), deep_holes=sum(q["depth_over_d"] > 4 for q in h), deepest=max(q["depth_over_d"] for q in h),
                          corners=len(cm), corners_below_third=sum(q["ratio"] < 1 / 3 for q in cm), corner_smallest=min((q["ratio"] for q in cm), default=np.nan), corner_median=np.median([q["ratio"] for q in cm]) if cm else np.nan,
                          bends=len(b), bend_smallest=min((q["ratio"] for q in b), default=np.nan), bend_median=np.median([q["ratio"] for q in b]) if b else np.nan,
                          m3_threads=len(m3), m3_depth_median=np.median([q["depth_mm"] / 3 for q in m3]) if m3 else np.nan, m3_below_2d=sum(q["depth_mm"] < 6 for q in m3), m4_threads=len(m4), m4_depth_median=np.median([q["depth_mm"] / 4 for q in m4]) if m4 else np.nan, m4_below_2d=sum(q["depth_mm"] < 8 for q in m4)))
        x.table("making", table(S), about=dict(deep_holes="holes deeper than 4 diameters", corners="inside corners of milled blocks", corners_below_third="radius below a third of the depth", bend_smallest="smallest inside bend radius over thickness",
                m3_threads="holes of 2.4 to 2.62 mm: the drill for an M3 thread (taken as threads)", m3_depth_median="depth over 3 mm", m4_threads="holes of 3.28 to 3.35 mm, taken as M4 threads"), note="different holes and corners in the design files, each part counted once")
        T = printed(x)
        import json
        Z = []
        for arm, f, half in (("reBot", "rebot_rs", 1), ("OpenArm", "openarm", 2)):
            N = defaultdict(int)
            for q in json.loads((CAD / f"_parsed/{f}.json").read_text(encoding="utf8")):
                if (k := re.match(r"(?:7-[HK][MA]|CBE|SCB|CBSTNR)(\d)-(\d+)", q["name"])) and k[1] != "6":       # M6: the stand
                    N[k[1], k[2]] += q["count"] / half
            Z += [dict(arm=arm, screw=f"M{a}", length_mm=int(b), pieces=v) for (a, b), v in sorted(N.items(), key=lambda t: (t[0][0], int(t[0][1])))]
        x.table("screws", table(Z), units=dict(length_mm="mm"), note="from the assembly files, one arm; stand and nuts left out")
        for r in rows:
            x.finding(f"{r['arm']}: claim {r['claim_kg']} kg ({r['condition']}); held for ever {r['hold_kg']:.2f} kg, for seconds {r['short_kg']:.2f} kg, moving {r['move_kg']:.2f} kg at {r['compared_at']}")
        for d in D:
            x.finding(f"{d['arm']}: reach {d['reach']:.0f} mm; shoulder {d['own_Nm']:.1f} N m from the arm, {d['load_Nm']:.1f} from the load: factor {d['factor']:.2f}; halfway estimate {d['rough_Nm'] / d['own_Nm'] - 1:+.0%}; wrist {d['wrist_share']:.0%} of the arm's part; limited by joint {d['joint_100']}")
        for s in S:
            x.finding(", ".join(f"{k} {v:.3g}" if isinstance(v, float) else f"{k} {v}" for k, v in s.items()))
        for k, v in pl.items():
            x.finding(f"play {k}: median {v[0][0]:.1f}, 95 % {v[0][1]:.1f}, largest {v[1]:.1f} mm")
        for i, a in enumerate(T["arm"]):
            x.finding(f"printed upper arm {a}: drop {T['drop_stiff_way_mm'][i]:.2f} to {T['drop_soft_way_mm'][i]:.2f} mm, stress below {T['stress_MPa'][i]:.1f} MPa")


if __name__ == "__main__":
    sys.exit(main())
