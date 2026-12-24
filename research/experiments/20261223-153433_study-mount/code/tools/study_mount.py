"""Where should the base stand? Share of the job's places and tool directions that the reBot reaches when its base is put higher or lower than the table (nothing else changes).
PYTHONPATH=robotnode/src:linkmsg/src python tools/study_mount.py --job tools/study_job_light.yaml"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import study_core as sc

import exprec

H, N = (-.2, 0.0, .2, .4, .6), 1000


def solve(a):
    h, part = a
    kin, T, out = sc.cd.model(sc.REBOT), sc.job_tasks(N), []
    for i in part:
        p = T[i][0] - [0, 0, h]
        out.append((h, i, T[i][4], T[i][2], T[i][3], bool(sc.rj.postures(kin, p, T[i][1], np.random.default_rng([5, i]), 12))))
    return out


if __name__ == "__main__":
    with exprec.run("study-mount", question="How much of the job does the arm reach, and does the height of its base matter?", inputs=[sc.do.BASE, sc.JOBFILE], settings=dict(job=sc.JOB, base_heights_m=H, tasks=N)) as x:
        with ProcessPoolExecutor(8) as ex:
            R = [r for o in ex.map(solve, [(h, range(i, min(i + 25, N))) for h in H for i in range(0, N, 25)]) for r in o]
        A = dict(zip(("base_m", "task", "direction", "radius_m", "height_m", "reached"), map(np.array, zip(*R))))
        A["reached"] = A["reached"].astype(int)
        x.table("reach", A, about=dict(base_m="height of the arm's base over the lowest place", task="number of the task", direction="tool direction", radius_m="distance from the base axis", height_m="height of the place", reached="1: at least one posture within the joint ranges"))
        x.metric("reached", "reach", "reached", "mean", by="base_m", label="Share reached", better="higher")
        for h in H:
            s = A["base_m"] == h
            f = lambda c: 100 * A["reached"][s & c].mean()  # noqa: E731
            print("base %+.1f m: all %4.1f %% | down %4.1f  45 down %4.1f  forward %4.1f | radius below 0.55 m %4.1f  beyond %4.1f | down below 0.55 m %4.1f, height below 0.3 m, down %4.1f" % (h, f(True), f(A["direction"] == "down"), f(A["direction"] == "45 down"), f(A["direction"] == "forward"), f(A["radius_m"] < .55), f(A["radius_m"] >= .55), f((A["direction"] == "down") & (A["radius_m"] < .55)), f((A["direction"] == "down") & (A["height_m"] < .3))))
