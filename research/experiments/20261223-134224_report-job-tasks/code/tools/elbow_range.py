"""Which elbow angles does the job need, and what does that mean for a belt or a linkage on the elbow motor?
1  Tool places (reach 0.3 to 0.65 m, height 0 to 0.7 m, 4 cm cells) that the arm can reach with the elbow kept in a window: the smallest window for 90, 95 and 99 % of the places the
   whole joint range reaches, for the tool pointing down, 45 degrees down and forward (each within 15 degrees), and for all three together: a task is a place and a direction.
   With the tool's direction free a very small window is enough (the wrist moves the tool), which no real job allows. The angle: between the upper arm and the elbow-wrist line, 0 = straight.
2  The force in the bar of a 1:1 linkage (two equal cranks of 40 mm, their angle set so that the window's middle is at 90 degrees): T / (r sin), against the belt's T / r (pulley 30 mm).
3  Design B with a linkage instead of the belt (assumed: 0.10 kg, 2 % loss, 0.05 N m friction; the belt: 0.05 kg, 5 %, 0.1 N m).
PYTHONPATH=robotnode/src:linkmsg/src python tools/elbow_range.py  ->  docs/design-validation/elbow_range.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contact_design as cd  # noqa: E402
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402

CELL, ZONE, TOP, RP, RC, SG = .04, (.3, .65), .7, .030, .040, -1.0
STRAIGHT = 162.3                                       # q3 (deg) with the wrist's axis on the upper arm's line: measured on the model (its check is printed)


def bends(d):
    """The bend at the elbow (deg, signed, 0 = straight) for q3 = 0 .. 180: from the model (joints 2, 3, 4); the offset at the elbow keeps its size, so the lengths matter a little."""
    off = np.degrees(np.arctan2(.072746, .228 * d["lf"]))
    return 180 - off


def places(a):
    d, seed, n = a
    kin, rng = cd.model(d), np.random.default_rng(seed)
    lo, hi, c = np.maximum(kin.lower, -np.pi), np.minimum(kin.upper, np.pi), bends(d)
    out = []
    for q in rng.uniform(lo, hi, (n, 6)):
        q[0] = 0
        p = kin.tip_pose(q)[0]
        r, z = float(np.hypot(p[0], p[1])), float(p[2])
        if ZONE[0] <= r <= ZONE[1] and 0 <= z <= TOP:
            t = SG * kin.jacobian(q)[3:, 5]                      # the tool's axis is joint 6's; forward: away from the base (x, joint 1 being 0)
            u = np.degrees(np.arctan2(-t[2], t[0] * np.sign(p[0]))) if abs(t[1]) < .26 else 999
            k = next((n for n, g in (('down', 90), ('45 down', 45), ('forward', 0)) if abs(u - g) <= 15), None)
            if k:
                out.append((c - np.degrees(q[2]), int((r - ZONE[0]) / CELL), int(z / CELL), k))
    return out


def window(P, share):
    """The smallest window of elbow bends (5 degree steps) that still reaches this share of the places."""
    cells = {x[1:] for x in P}
    A = {}
    for x in P:
        A.setdefault(x[1:], set()).add(int(x[0] // 5))
    best = None
    ks = range(-5, 34)
    for w in range(1, 40):
        for k in ks:
            if np.mean([any(k <= y < k + w for y in A[c]) for c in cells]) >= share:
                best = (k * 5, (k + w) * 5)
                break
        if best:
            return best


def linkage_loads(a):
    d, zone = a
    import motor_check  # noqa: F401  (the corrected motor data are in the library)
    old_d, old_l = do.drives, do.lumps

    def drives(x):
        v = old_d(x)
        if x["elbow_at"] == "shoulder":
            for k in ("rated", "peak", "eta"):
                v[2][k] *= .98 / .95
            v[2]["fr"] -= .05
        return v

    def lumps(x):
        L = old_l(x)
        if x["elbow_at"] == "shoulder":
            L["link2"] = L["link2"][:-1] + [(.10, L["link2"][-1][1], do.rod(.10, .23))]
        return L
    r0 = dt.evaluate(d, 600, 3000)
    do.drives, do.lumps = drives, lumps
    r1 = dt.evaluate(d, 600, 3000)
    return {k: (r0[k], r1[k]) for k in ("load_kg", "stop_mm", "push_hard_n")}


if __name__ == "__main__":
    k = cd.model(do.BUILT)
    SGN = float(np.sign(k.jacobian(np.array([0, 3.14, 2.831, .309, 0, 0]))[3, 5]))       # stretched out, the tool points forward (+x)
    print("joint 6 axis sign", SGN)
    assert SGN == SG
    B = json.load(open(do.OUT / "design_six_checked.json"))["chosen"]["equal"]["design"]
    out = {}
    with ProcessPoolExecutor(28) as ex:
        for n, d in (("current arm", do.BUILT), ("design B", B)):
            P = [x for c in ex.map(places, [(d, s, 24000) for s in range(224)]) for x in c]
            W = {}
            for lab, Q in ((k, [x for x in P if k in ("all", x[3])]) for k in ("down", "45 down", "forward", "all")):
                W[lab] = {f"{s:.2f}": window(Q, s) for s in (.9, .95, .99)}
                print(n, lab, "samples", len(Q), "places", len({x[1:] for x in Q}), {k: (v, v[1] - v[0]) for k, v in W[lab].items()}, flush=True)
            out[n] = dict(windows=W, range=[bends(d) - 180, bends(d)])
        L = ex.submit(linkage_loads, (B, None)).result()
    T = 36 * .95
    F = {"belt": T / RP} | {f"linkage, {w} deg": T / .95 * .98 / (RC * np.cos(np.radians(w / 2))) for w in (60, 90, 120, 150, 170)}
    out |= dict(force_n=F, design_b_belt_linkage=L)
    print("force (N)", {k: round(v) for k, v in F.items()}, "design B belt, linkage", {k: np.round(v, 2).tolist() for k, v in L.items()})
    # the stretch at the RS06's peak, design B's upper arm (213 mm): a pretensioned Gates AT5HF belt, 25 mm wide, steel cords (specific stiffness 287,775 N, allowable tension 1,151 N,
    # gates.com data sheet), both strands; an aluminium bar 10 x 10 mm, its bearings taken as rigid; the tool 0.55 m from the elbow
    Lu = .236 * B["lu"]
    kb, kl = 2 * 287775 / Lu * RP ** 2, 70e9 * 1e-4 / Lu * RC ** 2
    half = np.radians(125 / 2)
    out["stretch"] = {n: dict(k=k, deg=float(np.degrees(t / k)), tool_mm=float(550 * t / k)) for n, k, t in (("belt", kb, T), ("bar, middle", kl, T / .95 * .98), ("bar, end of 125 deg", kl * np.cos(half) ** 2, T / .95 * .98))}
    F["linkage, 125 deg"], F["linkage, middle"] = float(T / .95 * .98 / RC / np.cos(half)), T / .95 * .98 / RC
    print("stretch", {k: {a: round(b, 3) for a, b in v.items()} for k, v in out["stretch"].items()}, "force", {k: round(v) for k, v in F.items()})
    (do.OUT / "elbow_range.json").write_text(json.dumps(out, indent=1), newline="\n")
