"""The extension estimates as a picture: load and stop of each change against the reBot RS -> research/arm-codesign/media/extensions.png"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

R = Path(__file__).resolve().parents[1]
E = json.loads((R / "docs/design-validation/extension_estimates.json").read_text())
N = [("walls x 0.7", "Links 30 % lighter"), ("elbow motor at the shoulder", "Elbow motor on the upper arm,\nat the shoulder (belt)"), ("one spring, 27 % friction", "Shoulder spring, 27 % friction"), ("one spring, 5 % friction", "Shoulder spring, 5 % friction"),
     ("elbow motor on the base", "Elbow motor on the base side\n(parallelogram)"), ("base motor + spring, 5 %", "Base-side motor + spring"), ("7th joint's weight", "7th joint, its weight only")]
b = E["reBot RS"]
plt.rcParams.update({"font.family": "Arial", "font.size": 11})
f, ax = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True, layout="constrained")
for a, k, pm, t, good in ((ax[0], "load_kg", "pm_load", "Load it can move (more is better)", 1), (ax[1], "stop_load_mm", "pm_stop", "Stop distance with 2 kg (less is better)", -1)):
    v = [100 * (E[n][k] / b[k] - 1) for n, _ in N]
    e = [200 * ((E[n][pm] / E[n][k]) ** 2 + (b[pm] / b[k]) ** 2) ** .5 for n, _ in N]
    a.barh(range(len(N)), v, height=.62, color=["#1F5FA8" if x * good > 0 else "#B9BEC6" for x in v])
    a.errorbar(v, range(len(N)), xerr=e, fmt="none", ecolor="#444", elinewidth=1, capsize=2.5)
    for i, x in enumerate(v):
        a.text(x + (e[i] + 1.5) * (1 if x >= 0 else -1), i, f"{x:+.0f} %".replace("-", "−"), va="center", ha="left" if x >= 0 else "right", color="#222")
    a.axvline(0, color="#666", lw=1)
    a.set_title(t, fontsize=12, fontweight="bold", loc="left")
    a.set_yticks(range(len(N)), [x for _, x in N])
    a.set_xlim((-26, 74) if good > 0 else (-56, 20))
    a.set_xlabel("change against the reBot RS (%)")
    a.spines[["top", "right", "left"]].set_visible(False)
    a.tick_params(axis="y", length=0)
    a.grid(axis="x", color="#ECEEF0", lw=.8)
    a.set_axisbelow(True)
f.savefig(R / "research/arm-codesign/media/extensions.png", dpi=150)
