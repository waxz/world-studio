"""Recorded run of the case study in chapter 3: conventional, collaborative and light open arms on the same measures.   python tools/study_case_arms.py
1. payload per own mass; 2. the distance to keep from a person (speed and separation monitoring, ISO/TS 15066, as in Marvel and Norcross 2017), from the makers' stopping data;
3. what a hand feels: apparent mass and the force that moves the unpowered arm, reBot against UR5e (the calculation of tools/drive_compare.py with today's motor data)."""
import csv

import numpy as np

import contact_design as cd
import design_optimize as do
import exprec
from robotnode import drive_arch as da
from robotnode.control.kinematics import Kinematics
from robotnode.design_tests import even_poses

CASES = exprec.ROOT / "research/requirements/case_arms.csv"
UR = exprec.ROOT / "examples/robots/ur5e/ur5e.urdf"
WALK, REACT, POSES = 1.6, .1, 300        # m/s (ISO 13855), s (ASSUMED), poses
num = lambda s: float(s) if s else np.nan  # noqa: E731

if __name__ == "__main__":
    with exprec.run("study-case-arms", question="How do conventional, collaborative and light open arms differ in payload per own mass, in the distance to keep from a person, and at the hand?",
                    inputs=[CASES, UR, exprec.ROOT / "tools/study_case_arms.py"], settings=dict(walk_m_s=WALK, reaction_s=REACT, poses=POSES)) as x:
        A = list(csv.DictReader(open(CASES, encoding="utf-8")))
        kg, own = (np.array([num(a[k]) for a in A]) for k in ("payload_kg", "mass_kg"))
        x.table("ratio", dict(arm=[a["name"] for a in A], kind=[a["class"] for a in A], payload_kg=kg, mass_kg=own, payload_per_mass=kg / own))
        for a, r in zip(A, kg / own):
            print(f"{a['name']:24s} payload per own mass {r:.3f}")
        reach, w, t, ang, way = (np.array([num(a[k]) for a in A]) for k in ("reach_m", "base_speed_rad_s", "base_time_s", "base_angle_rad", "base_path_m"))
        v = np.where(np.array([a["id"] for a in A]) == "crx5ia", 1.0, w * reach)
        s = np.where(np.isnan(way), ang * reach, way)
        person, react = WALK * (REACT + t), v * REACT
        total = person + react + s
        x.table("separation", dict(arm=[a["name"] for a in A], speed_m_s=v, stop_s=t, person_m=person, before_stop_m=react, stopping_m=s, total_m=total),
                about=dict(person_m="walked by the person until the arm stands still", before_stop_m="moved by the arm during the reaction time", stopping_m="moved by the arm while stopping", total_m="empty: no stopping data found"))
        for a, *z in zip(A, v, t, person, react, s, total):
            print(f"{a['name']:24s}", " ".join(f"{q:6.3f}" for q in z))
        # the hand
        d = do.drives(do.BUILT)
        col = lambda k: np.array([q[k] for q in d], float)  # noqa: E731
        J = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
        arms = {"reBot B601-RS": (cd.model(do.BUILT), col("jref"), da.backdrive_torque(col("fr"), col("N"), col("eta"), .02)),
                # Clochiatti 2024: motor + gear inertia (table IV), friction with the power flowing back (table VI), gear 101; wrists: inertia Porcelli 2020, friction not known
                "UR5e": (Kinematics(UR, J, "tool0"), np.array([17.31e-5, 15.31e-5, 18.68e-5, 2.07e-5, 2.07e-5, 2.07e-5]) * 101 ** 2, np.array([.071, .113, .083]) * 101)}
        rows = []
        for n, (kin, j, B) in arms.items():
            rng = np.random.default_rng(1)
            for q in even_poses(kin, POSES, 1):
                u = rng.normal(size=3)
                u /= np.linalg.norm(u)
                a = kin.jacobian(q)[:3].T @ u
                M = kin.mass_matrix(q)
                rows.append((n, 1 / (a @ np.linalg.solve(M + np.diag(j), a)), 1 / (a @ np.linalg.solve(M, a)), float(np.min(B / np.maximum(np.abs(a[:len(B)]), 1e-9)))))
        x.table("hand", {k: [r[i] for r in rows] for i, k in enumerate(("arm", "apparent_kg", "links_only_kg", "push_n"))}, about=dict(apparent_kg="mass felt at the tool in a random direction, rotors included", links_only_kg="without rotors", push_n="force that moves the unpowered arm"))
        for k, u in (("apparent_kg", "kg"), ("links_only_kg", "kg"), ("push_n", "N")):
            x.metric(k + "_median", "hand", k, "median", by="arm", unit=u, label=k)
        for n in arms:
            print(n, [round(float(np.median([r[i] for r in rows if r[0] == n])), 3) for i in (1, 2, 3)])
        x.finding("Stops of different kinds and speeds: the distances show orders of size, they are no ranking. Reaction time ASSUMED. The hand values are calculated, not measured.")
