"""The second search (tools/design_task.py, seed 2, the one that found design B) once more, with the group of 96 kept after every round.
PYTHONPATH=robotnode/src:linkmsg/src python tools/search_history.py  ->  docs/design-validation/search_history.json"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import design_optimize as do  # noqa: E402
import design_task as dt  # noqa: E402

KEYS = ("load_kg", "stop_mm", "price", "reach_level_m", "push_hard_n", "arm_kg", "bend", "force_n")

if __name__ == "__main__":
    lim = json.load(open(do.OUT / "design_task.json"))["limits"]
    with ProcessPoolExecutor(min(28, os.cpu_count())) as ex:
        H = dt.search(2, ex, lim)
    S = [dt.score(r, lim) for _, r in H]
    pop, groups = list(range(96)), [list(range(96))]
    for g in range(1, len(H) // 96):                               # the program's own selection, replayed
        A = pop + list(range(96 * g, 96 * g + 96))
        rank, crowd = do.fronts([S[i] for i in A])
        pop = [A[i] for i in sorted(range(len(A)), key=lambda i: (rank[i], -crowd[i]))[:96]]
        groups.append(pop)
    arms = [[round(float(r[k]), 4) if r[k] is not None else None for k in KEYS] + [round(S[i][0], 4)] for i, (_, r) in enumerate(H)]
    ok = [sum(S[i][0] == 0 for i in g) for g in groups]
    print("allowed in the group by round", ok[::5], "designs", len(H), "motor sets in the last group", len({(H[i][0]["shoulder"], H[i][0]["elbow"], H[i][0]["wrist"]) for i in groups[-1]}))
    (do.OUT / "search_history.json").write_text(json.dumps(dict(keys=list(KEYS) + ["violation"], arms=arms, groups=groups, allowed=ok, limits=lim, designs=[H[i][0] for i in groups[-1]])), newline="\n")
