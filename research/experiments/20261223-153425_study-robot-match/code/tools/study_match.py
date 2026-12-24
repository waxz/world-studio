"""Recorded run of tools/robot_match.py: which surveyed arms do the published numbers not exclude for each real task? Gripper 0.5, 1.0 and 1.5 kg.   python tools/study_match.py"""
import numpy as np
import robot_match as rm

import exprec

R = exprec.ROOT / "research/requirements"
if __name__ == "__main__":
    with exprec.run("study-robot-match", question="Which existing arms can do which real task, by their published numbers?", inputs=[R / "robots.csv", R / "work_data.csv", exprec.ROOT / "tools/robot_match.py"], settings=dict(tasks={k: list(v) for k, v in rm.TASKS.items()}, gripper_kg=[.5, 1.0, 1.5])) as x:
        ok = [a for a in rm.arms if a["kg"] is not None and a["m"] is not None]
        print("arms", len(rm.arms), "| payload and reach", len(ok), "| price", sum(a["price"] is not None for a in rm.arms), "| no price", sum(a["price"] is None for a in rm.arms), "| payload, reach and price", sum(a["price"] is not None for a in ok), "| stopping data", sum(bool(a["stop"]) for a in rm.arms))
        rows = []
        for g in (.5, 1.0, 1.5):
            for r in rm.table(g):
                p = [a for a in rm.arms if rm.ok(a, r["task"])]
                pr = sorted(a["price"] for a in p if a["price"])
                rows.append(dict(task=r["task"], gripper_kg=g, need_kg=r["need_kg"], reach_m=r["reach_m"], arms=len(p), arms_with_price=len(pr), lowest_price=pr[0] if pr else np.nan, below_5000=len(r["below_5000"]), below_10000=r["below_10000"], up_to_10kg=len(r["light_10kg"]), names_below_5000=", ".join(r["below_5000"]) or "-", names_up_to_10kg=", ".join(r["light_10kg"]) or "-"))
                print({k: v for k, v in rows[-1].items()})
        x.table("match", {k: np.array([r[k] for r in rows]) for k in ["task"] + [k for k in rows[0] if k != "task"]} if False else {k: np.array([r[k] for r in sorted(rows, key=lambda r: r["task"])]) for k in rows[0]}, about=dict(task="real task", need_kg="object or push / 9.81, plus gripper", arms="arms that the published numbers do not exclude", lowest_price="lowest published price among them, EUR and USD mixed", up_to_10kg="of them with an own mass of 10 kg or less"))
        x.finding("A pass means: not excluded by published numbers. Reach 0.65 m and the gripper mass are ASSUMED. Payload definitions differ. Without a price nothing can be said about the price.")
