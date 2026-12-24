"""The stop over the speed, and the maps of the highest speed that stops within 50 mm (docs/design-validation/stop_speed.json) -> docs/group-meeting/media/stop_speed.png"""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, ListedColormap

S = json.load(open("docs/design-validation/stop_speed.json"))
D, V = S["current arm"], S["speeds"]
plt.rcParams.update({"font.family": "Arial", "font.size": 13})
f, A = plt.subplots(1, 3, figsize=(12, 4.1))
a = A[0]
for m, c, t in (("0", "#9AA0A8", "empty"), ("1", "#1A1A1A", "1 kg"), ("2", "#B01E2D", "2 kg")):
    a.plot(V, D[m]["typical"], color=c, lw=2.6)
    a.text(1.53, D[m]["typical"][-1], t, color="#1A1A1A", va="center", fontsize=13, fontweight="bold")
a.axhline(50, color="#1A1A1A", lw=1, ls="--")
a.text(.02, 53, "50 mm", fontsize=12)
a.set(xlabel="speed of the tool (m/s)", ylabel="distance to stop (mm)", xlim=(0, 1.5), ylim=(0, 120), xticks=[0, .5, 1, 1.5])
a.set_title("typical position", fontweight="bold", fontsize=15)
C, N = ListedColormap(["#6E0F19", "#B01E2D", "#DD7F87", "#F3C9CC"]), BoundaryNorm([0, .5, .75, 1, 9], 4)
for a, m, t in ((A[1], "0", "highest speed, empty"), (A[2], "2", "highest speed, 2 kg")):
    Z = {}
    for r, z, v in D[m]["cells"]:
        Z.setdefault((int(r / .06), int(z / .06)), []).append(v)
    G = np.full((max(k[1] for k in Z) + 1, max(k[0] for k in Z) + 1), np.nan)
    for (i, j), v in Z.items():
        G[j, i] = np.median(v)
    a.pcolormesh(np.arange(G.shape[1] + 1) * .06, np.arange(G.shape[0] + 1) * .06, np.ma.masked_invalid(G), cmap=C, norm=N, edgecolors="white", linewidth=.4)
    a.set(aspect="equal", xlabel="distance from the base (m)", ylabel="height (m)", xlim=(0, .9), ylim=(0, 1.08), xticks=[0, .2, .4, .6, .8], yticks=[0, .2, .4, .6, .8, 1])
    a.set_title(t, fontweight="bold", fontsize=15)
for a in A:
    a.spines[["top", "right"]].set_visible(False)
f.tight_layout(w_pad=2.5)
f.savefig("docs/group-meeting/media/stop_speed.png", dpi=170)
for m in "02":
    c = np.array(D[m]["cells"])
    for lo in (.2, .45, .7):
        b = (c[:, 0] >= lo) & (c[:, 0] < lo + .05)
        print(m, "kg", lo, "m: highest speed, median", round(float(np.median(c[b, 2])), 2))
