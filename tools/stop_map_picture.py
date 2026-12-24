"""The maps of the active stop over reach and height for three loads (docs/design-validation/stop_map.json) -> docs/group-meeting/media/stop_map.png"""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, ListedColormap

D = json.load(open("docs/design-validation/stop_map.json"))["current arm"]["cells"]
plt.rcParams.update({"font.family": "Arial", "font.size": 13})
f, A = plt.subplots(1, 3, figsize=(12, 4.1), sharey=True)
C, N = ListedColormap(["#F3C9CC", "#DD7F87", "#B01E2D", "#6E0F19"]), BoundaryNorm([0, 30, 50, 100, 1e6], 4)
for a, c, t in zip(A, D, ("empty hand", "1 kg", "2 kg")):
    Z = {}
    for i, j, v, n in c:
        Z.setdefault((i // 2, j // 2), []).append((v, n))
    G = np.full((max(k[1] for k in Z) + 1, max(k[0] for k in Z) + 1), np.nan)
    for (i, j), v in Z.items():
        G[j, i] = np.average([x[0] for x in v], weights=[x[1] for x in v])
    a.pcolormesh(np.arange(G.shape[1] + 1) * .06, np.arange(G.shape[0] + 1) * .06, np.ma.masked_invalid(G), cmap=C, norm=N, edgecolors="white", linewidth=.4)
    a.set(aspect="equal", xlabel="distance from the base (m)", xlim=(0, .9), ylim=(0, 1.08), xticks=[0, .2, .4, .6, .8], yticks=[0, .2, .4, .6, .8, 1])
    a.set_title(t, fontweight="bold", fontsize=15)
    a.spines[["top", "right"]].set_visible(False)
A[0].set_ylabel("height (m)")
f.tight_layout(w_pad=2)
f.savefig("docs/group-meeting/media/stop_map.png", dpi=170)
