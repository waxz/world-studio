"""A line's real-time performance in MuJoCo and in Steel: the same world, the same settings, one simulator after the other.

    ~/.venv/bin/python tools/bench_line.py                              # examples/bench_long_line, both simulators, 1 loop
    ~/.venv/bin/python tools/bench_line.py --loops 1 2 3 --out F.json   # more parcels: the loop 1, 2 and 3 times side by side
    ~/.venv/bin/python tools/bench_line.py PROJECT --simulators steel --timestep 0.002
    ~/.venv/bin/python tools/bench_line.py examples/bench_library_line examples/bench_crafted_line    # one after the other, side by side

Each run is a process of its own (nothing else of it on the machine), in three stages:
  fill       as fast as it goes until --fill s of the line's time: a row every 5 s (the time a step takes as parcels come on)
  steady     as fast as it goes for --steady s: every scan's work timed (its median, 99 %, worst)
  real time  paced at x1 for --realtime s: did it keep up (at x1, and not late at the end: a slow spell caught up again
             shows in the lateness), how many scans took longer than their 4 ms, how late was it at most
and what it did, so that a fast simulator that carries the parcels wrongly shows: parcels, laps, the parcels' speed on the straight
belts against the belts', how deep they sink in, tilt, parcels fallen off, parcels inside one another. The parent measures the memory, and
the card's load (nvidia-smi: the whole card's, less what was used before).

The simulator's own loop is timed (robotnode line's step: physics, the scan with sources, chutes and sensors, the topics published). The
studio's page is another process and is not in it.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "robotnode/src"), str(REPO / "linkmsg/src")]
PITCH = 20.0   # m between the loops of --loops
MARK = "@@result@@"


def copies(project, n: int):
    """The project with its world n times side by side (names with _2, _3 ...; each source its own seed)."""
    import numpy as np

    first = list(project.world.assets)
    for k in range(1, n):
        for a in first:
            p = dict(a.params)
            if "seed" in p:
                p["seed"] = p["seed"] + k
            project.world.assets.append(dataclasses.replace(a, name=f"{a.name}_{k + 1}", pos=np.asarray(a.pos, float) + [0.0, PITCH * k, 0.0], params=p))
    return project


class Watch:
    """What the parcels do, looked at now and then (not in the timed work)."""

    def __init__(self, flow, steel: bool):
        import numpy as np

        self.np, self.f, self.steel = np, flow, steel
        self.belts = [b for u in flow.units.values() if (b := self.belt(u)) is not None]   # [(unit, length, half width, top)]
        self.last = None
        self.speed, self.sink, self.tilt, self.overlap, self.pairs, self.off = [], [], 0.0, 0.0, 0, set()
        self.falls, self.tipped = [], {}                   # where parcels fell or tipped over (over 20 deg), when first seen
        self.body = np.array([s["body"] for s in flow.parcels])
        self.half = np.array([s["half"] for s in flow.parcels], float)

    def belt(self, u):
        """A straight belt, the library's or one from files with nothing on it that moves: (unit, length, half width, top)."""
        if u.kind == "belt":
            return u, u.p["length"], u.p["width"] / 2, u.p["height"]
        if u.kind != "machine" or u.model["actuators"] or len(u.subs) != 1:
            return None
        parts = self.f.elements[u.id]["parts"]
        c = [(self.np.asarray(p["centre"], float), self.np.asarray(p["size"], float) / 2) for p in parts if p.get("role") == "surface" and p["type"] == "box"]
        lo, hi = (f([p + s * h for p, h in c], axis=0) for f, s in ((self.np.min, -1), (self.np.max, 1)))
        return u, float(hi[0]), float(hi[1]), float(hi[2])

    def poses(self):
        np = self.np
        if self.steel:
            X = self.f._X[self.body]
            q = X[:, [6, 3, 4, 5]]
            p = X[:, :3]
        else:
            p, q = self.f.d.xpos[self.body], self.f.d.xquat[self.body]
        on = np.array([bool(s["active"]) for s in self.f.parcels])
        return on, np.array(p, float), np.array(q, float)

    def look(self, t: float) -> None:
        np = self.np
        on, p, q = self.poses()
        w, x, y, z = q.T
        up = 1 - 2 * (x * x + y * y)                       # the parcel's z axis, its vertical part
        head = np.arctan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z))
        if on.any():
            self.tilt = max(self.tilt, float(np.degrees(np.arccos(np.clip(up[on], -1, 1))).max()))
        placed = np.zeros(len(p), int) - 1
        for i, (u, length, half, top) in enumerate(self.belts):
            lx = (p - u.t) @ u.R
            edge = min(1.0, length / 4)
            ok = on & (lx[:, 0] > edge) & (lx[:, 0] < length - edge) & (np.abs(lx[:, 1]) < half) & (lx[:, 2] > top - 0.05)
            placed[ok] = i
            self.sink += (top + self.half[ok, 2] - lx[ok, 2])[up[ok] > 0.9999].tolist()
        lean = np.degrees(np.arccos(np.clip(up, -1, 1)))
        self.tipped = {i: e for i, e in self.tipped.items() if on[i]}
        for i in np.flatnonzero(on & (lean > 20.0)).tolist():
            self.tipped.setdefault(i, {"t": round(t, 2), "at": np.round(p[i], 2).tolist()})
        for i in np.flatnonzero(on & (p[:, 2] < 0.15)).tolist():              # on the floor
            if i not in self.off:
                self.off.add(i)
                self.falls.append({"t": round(t, 2), "at": np.round(p[i], 2).tolist(), "parcel": self.f.parcels[i].get("name", i),
                                   "size": np.round(2 * self.half[i], 3).tolist(), "tipped": self.tipped.get(i)})
        if self.last is not None:
            t0, on0, p0, pl0 = self.last
            both = on & on0 & (placed >= 0) & (placed == pl0)
            for i in np.flatnonzero(both):
                u = self.belts[placed[i]][0]
                self.speed.append(float((p[i] - p0[i]) @ u.R[:, 0]) / (t - t0) / u.motors["belt"].actual)
        self.last = (t, on, p, placed)
        idx = np.flatnonzero(on)
        if len(idx) > 1:                                    # parcels inside one another: boxes seen from above (their overlap, separating axes)
            d = p[idx, None, :2] - p[None, idx, :2]
            r = np.linalg.norm(self.half[idx, :2], axis=1)
            dz = np.abs(p[idx, None, 2] - p[None, idx, 2]) < self.half[idx, None, 2] + self.half[None, idx, 2] - 0.005
            near = np.argwhere(np.triu((np.hypot(d[..., 0], d[..., 1]) < r[:, None] + r[None]) & dz, 1))
            for a, b in near:
                i, j = idx[a], idx[b]
                A = [np.array([[np.cos(h), np.sin(h)], [-np.sin(h), np.cos(h)]]) for h in (head[i], head[j])]
                depth = min(float(self.half[i, :2] @ np.abs(A[0] @ ax) + self.half[j, :2] @ np.abs(A[1] @ ax) - abs((p[j, :2] - p[i, :2]) @ ax))
                            for M in A for ax in M)
                if depth > 0:
                    self.overlap = max(self.overlap, depth)
                    self.pairs += depth > 0.005

    def result(self) -> dict:
        np = self.np
        s, k = np.array(self.speed or [np.nan]), np.array(self.sink or [np.nan])
        return {"speed_of_belt_median": round(float(np.median(s)), 4), "speed_of_belt_p5": round(float(np.percentile(s, 5)), 4),
                "sink_mm_median": round(float(np.median(k)) * 1e3, 3), "sink_mm_p99": round(float(np.percentile(k, 99)) * 1e3, 3),
                "tilt_deg_max": round(self.tilt, 2), "overlap_mm_max": round(self.overlap * 1e3, 1), "overlaps_over_5mm": int(self.pairs), "on_the_floor": len(self.off), "falls": self.falls[:20]}


def worker(a) -> dict:
    import numpy as np

    from robotnode.project import load_project

    t0 = time.perf_counter()
    project = copies(load_project(a.project[0]), a.loops[0])
    sim = a.simulators[0]
    line = {**(project.line or {}), "simulator": sim, "speed": 0}
    if a.timestep:
        line["timestep"] = a.timestep
    project.line = line
    steel = sim == "steel"
    if steel:
        from robotnode.flow.steel_line import SteelLineNode as Node
    else:
        from robotnode.flow.line import LineNode as Node
    say = lambda *x: print(*x, flush=True)  # noqa: E731
    node = Node(project, log=say)
    f = node.flow
    scan = node.dt * node.scan_steps
    clock = time.perf_counter
    contacts = f.contact_count if steel else (lambda: int(node.d.ncon))
    now = (lambda: node.time) if steel else (lambda: float(node.d.time))
    count = lambda: sum(1 for s in f.parcels if s["active"])  # noqa: E731

    def one() -> float:   # a scan: its steps, the flow, what is published
        s = clock()
        for _ in range(node.scan_steps):
            node.step()
        return clock() - s

    one()
    if steel:   # (its first steps compile the kernels and record the graph: with the build)
        for _ in range(8):
            one()
        node.flow.wp.synchronize()
    out = {"project": Path(a.project[0]).name, "simulator": sim, "loops": a.loops[0], "timestep_ms": node.dt * 1e3, "scan_ms": scan * 1e3, "build_s": round(clock() - t0, 2),
           "pool": len(f.parcels), "rows": []}
    say(f"@@stage@@ built {out['build_s']}")
    watch, look = Watch(f, steel), max(1, round(0.25 / scan))
    k = 0

    def stage(seconds: float, every: float | None = None, pace: bool = False):
        nonlocal k
        n = round(seconds / scan)
        work, late = np.zeros(n), np.zeros(n)
        node.take_parts()
        w0, mark, from_ = time.monotonic(), 0, clock()
        looked = 0.0
        for i in range(n):
            work[i] = one()
            k += 1
            if k % look == 0 and not pace:
                s = clock()
                watch.look(now())
                looked += clock() - s
            if pace:
                late[i] = time.monotonic() - (w0 + (i + 1) * scan)
                if late[i] < 0:
                    time.sleep(-late[i])
            if every and (i + 1) % round(every / scan) == 0:
                ms = work[mark:i + 1]
                parts = {p: round(v / ((i + 1 - mark) * node.scan_steps) * 1e3, 4) for p, v in node.take_parts().items()}
                row = {"t": round(now(), 1), "parcels": count(), "contacts": contacts(), "step_ms": round(float(ms.mean()) / node.scan_steps * 1e3, 4), "parts_ms": parts}
                out["rows"].append(row)
                say(f"  t {row['t']:6.1f}  parcels {row['parcels']:4d}  contacts {row['contacts']:5d}  {row['step_ms']:.3f} ms a step  x{node.dt * 1e3 / row['step_ms']:.2f}")
                mark = i + 1
        return work, late, clock() - from_ - looked, node.take_parts()

    stage(a.fill, every=5.0)
    say("@@stage@@ steady")
    n0 = count()
    work, _, wall, parts = stage(a.steady)
    n1 = count()
    ms = work * 1e3
    out["steady"] = {"parcels": round((n0 + n1) / 2), "contacts": contacts(), "step_ms_mean": round(float(ms.mean()) / node.scan_steps, 4),
                     **{f"scan_ms_p{p}": round(float(np.percentile(ms, p)), 3) for p in (50, 95, 99)}, "scan_ms_max": round(float(ms.max()), 3),
                     "speed": round(a.steady / wall, 3), "steps_s": round(a.steady / node.dt / wall),
                     "budget": round(float(ms.mean()) / (scan * 1e3), 3), "parcel_steps_s": round((n0 + n1) / 2 * a.steady / node.dt / wall),
                     "parts_ms": {p: round(v / (len(work) * node.scan_steps) * 1e3, 4) for p, v in parts.items()}}
    if steel:   # the card's own part: a step waited for (the loop above lets the card work while the processor goes on)
        g, h = [], []
        for _ in range(400):
            f.wp.synchronize()
            s = clock()
            for _ in range(node.scan_steps):
                f.step()
            f.wp.synchronize()
            m = clock()
            f.after_steps(scan)
            h.append(clock() - m)
            g.append((m - s) / node.scan_steps)
        out["steady"]["card_step_ms"] = round(float(np.median(g)) * 1e3, 4)
        out["steady"]["processor_scan_ms"] = round(float(np.median(h)) * 1e3, 4)
    out["behaviour"] = watch.result()
    say("@@stage@@ realtime")
    c0 = time.process_time()
    work, late, wall, _ = stage(a.realtime, pace=True)
    cpu = time.process_time() - c0
    lag = np.maximum(late * 1e3, 0)
    out["realtime"] = {"speed": round(a.realtime / wall, 4), "parcels": count(), "scans": len(work), "over_budget": int((work > scan).sum()),
                       "over_budget_pct": round(100 * float((work > scan).mean()), 2), "late_ms_p99": round(float(np.percentile(lag, 99)), 2),
                       "late_ms_max": round(float(lag.max()), 2), "late_ms_end": round(float(lag[-1]), 2), "cpu_pct": round(100 * cpu / wall, 1),
                       "keeps_up": bool(a.realtime / wall > 0.995 and lag[-1] < 50)}
    st = f.state()["units"]
    out["counts"] = {"time_s": round(now(), 1), "spawned": sum(u.get("spawned", 0) for u in st.values()),
                     "laps": sum(u.get("edges", 0) for u in st.values() if u.get("kind") == "ir_sensor"),
                     "chute": sum(u.get("count", 0) for u in st.values() if u.get("kind") == "chute"),
                     "chutes": {k: u.get("count", 0) for k, u in st.items() if u.get("kind") == "chute"}}
    say(MARK + json.dumps(out))
    node.close()
    return out


def smi(q: str) -> list[float]:
    try:
        r = subprocess.run(["nvidia-smi", f"--query-gpu={q}", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=5)
        return [float(x) if x.strip().replace(".", "").isdigit() else 0.0 for x in r.stdout.strip().split("\n")[0].split(",")]
    except (OSError, subprocess.SubprocessError, ValueError):
        return []


def measure(a, project: str, sim: str, loops: int) -> dict | None:
    """One run in its own process; its memory and the card's load, by stage."""
    import threading

    from robotnode.gpu import driver_env

    env = driver_env(dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path[:2] + [os.environ.get("PYTHONPATH", "")]), STUDIO_LINK_NS=f"bench{os.getpid()}",
                          OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1"))
    cmd = [sys.executable, "-u", __file__, project, "--worker", "--simulators", sim, "--loops", str(loops), "--fill", str(a.fill), "--steady", str(a.steady),
           "--realtime", str(a.realtime)] + (["--timestep", str(a.timestep)] if a.timestep else [])
    before = (smi("memory.used") or [0.0])[0]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    peak, load, stage, over = {"ram": 0, "gpu": 0.0}, {}, ["build"], threading.Event()

    def watch():
        while not over.wait(0.5):
            try:
                txt = Path(f"/proc/{p.pid}/status").read_text()
                peak["ram"] = max(peak["ram"], int(txt.split("VmHWM:")[1].split()[0]) // 1024)
            except (OSError, IndexError):
                pass
            x = smi("memory.used,utilization.gpu,power.draw")
            if len(x) == 3:
                peak["gpu"] = max(peak["gpu"], x[0] - before)
                load.setdefault(stage[0], []).append(x[1:])

    th = threading.Thread(target=watch, daemon=True)
    th.start()
    res, tail = None, []
    for ln in p.stdout:
        if ln.startswith("@@stage@@"):
            stage[0] = ln.split()[1]
        elif ln.startswith(MARK):
            res = json.loads(ln[len(MARK):])
        else:
            tail = (tail + [ln.rstrip()])[-15:]
            if ln.startswith("  t ") and a.verbose:
                print(ln.rstrip(), flush=True)
    p.wait()
    over.set()
    th.join(3)
    if res is None:
        print("\n".join(tail))
        print(f"{sim}, {loops} loop(s): the run failed (exit {p.returncode})")
        return None
    res["memory"] = {"ram_mb": peak["ram"], "gpu_mb": round(peak["gpu"]) if sim == "steel" else 0}
    x = load.get("realtime") or []
    if sim == "steel" and x:
        res["memory"].update(gpu_load_pct=round(sum(v[0] for v in x) / len(x)), gpu_power_w=round(sum(v[1] for v in x) / len(x), 1))
    return res


def table(runs: list[dict]) -> str:
    """The runs side by side (markdown)."""
    rows = [("Parcels on the line (contacts)", lambda r: f"{r['steady']['parcels']} ({r['steady']['contacts']})"),
            ("**Time a step** (mean, ms)", lambda r: f"**{r['steady']['step_ms_mean']:.2f}**"),
            ("Scan: median / 99 % / worst (ms)", lambda r: f"{r['steady']['scan_ms_p50']:.2f} / {r['steady']['scan_ms_p99']:.2f} / {r['steady']['scan_ms_max']:.1f}"),
            ("As fast as it goes (x real time)", lambda r: f"x{r['steady']['speed']:.2f}"),
            ("Budget used at real time", lambda r: f"{100 * r['steady']['budget']:.0f} %"),
            ("**Paced at real time: speed reached**", lambda r: f"**x{r['realtime']['speed']:.3f}**" + ("" if r["realtime"]["keeps_up"] else " (falls behind)")),
            ("Scans over their time", lambda r: f"{r['realtime']['over_budget_pct']:.2f} %"),
            ("Late: 99 % / worst (ms)", lambda r: f"{r['realtime']['late_ms_p99']:.1f} / {r['realtime']['late_ms_max']:.1f}"),
            ("Processor at real time (of one core)", lambda r: f"{r['realtime']['cpu_pct']:.0f} %"),
            ("Card: load, power", lambda r: f"{r['memory'].get('gpu_load_pct', 0)} %, {r['memory'].get('gpu_power_w', 0)} W" if r["simulator"] == "steel" else "none"),
            ("Memory: RAM, card (MB)", lambda r: f"{r['memory']['ram_mb']}, {r['memory']['gpu_mb']}"),
            ("Build and first steps (s)", lambda r: f"{r['build_s']:.1f}"),
            ("Parcels put on / laps / taken by the chute", lambda r: f"{r['counts']['spawned']} / {r['counts']['laps']} / {r['counts']['chute']}"),
            ("Parcels' speed, of the belt's (median, 5 %)", lambda r: f"{r['behaviour']['speed_of_belt_median']:.3f}, {r['behaviour']['speed_of_belt_p5']:.3f}"),
            ("Sunk into the belt (median, mm)", lambda r: f"{r['behaviour']['sink_mm_median']:.2f}"),
            ("Most tilt (deg), parcels on the floor", lambda r: f"{r['behaviour']['tilt_deg_max']:.1f}, {r['behaviour']['on_the_floor']}"),
            ("Parcels inside one another: deepest (mm), times over 5 mm", lambda r: f"{r['behaviour']['overlap_mm_max']:.0f}, {r['behaviour']['overlaps_over_5mm']}")]
    many = len({r["project"] for r in runs}) > 1
    name = lambda r: (f"{r['project']}: " if many else "") + {"mujoco": "MuJoCo", "steel": "Steel"}[r["simulator"]] + (f", {r['loops']} loops" if r["loops"] > 1 else "") + f" ({r['timestep_ms']:g} ms)"  # noqa: E731
    out = ["| | " + " | ".join(map(name, runs)) + " |", "|---|" + "---|" * len(runs)]
    return "\n".join(out + [f"| {k} | " + " | ".join(f(r) for r in runs) + " |" for k, f in rows])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("project", nargs="*", default=[str(REPO / "examples/bench_long_line")])
    ap.add_argument("--simulators", nargs="+", default=["mujoco", "steel"], choices=("mujoco", "steel"))
    ap.add_argument("--loops", nargs="+", type=int, default=[1], help="the world so many times side by side (one run each)")
    ap.add_argument("--timestep", type=float, help="s a physics step (default: the project's)")
    ap.add_argument("--fill", type=float, default=100.0, help="s of the line's time to fill it")
    ap.add_argument("--steady", type=float, default=30.0)
    ap.add_argument("--realtime", type=float, default=30.0)
    ap.add_argument("--out", help="the runs as JSON")
    ap.add_argument("--verbose", action="store_true", help="the fill's rows as they come")
    ap.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.worker:
        worker(a)
        return 0
    runs = []
    for n in a.loops:
        for s in a.simulators:
            for p in a.project:
                t = time.time()
                r = measure(a, p, s, n)
                print(f"[bench] {Path(p).name}, {s}, {n} loop(s): {'done' if r else 'failed'} in {time.time() - t:.0f} s", flush=True)
                runs += [r] if r else []
    if runs:
        print("\n" + table(runs))
        if a.out:
            Path(a.out).parent.mkdir(parents=True, exist_ok=True)
            Path(a.out).write_text(json.dumps({"date": time.strftime("%Y-%m-%d"), "project": " ".join(os.path.relpath(p, REPO).replace(os.sep, "/") for p in a.project), "runs": runs}, indent=1))
    return 0 if len(runs) == len(a.loops) * len(a.simulators) * len(a.project) else 1


if __name__ == "__main__":
    raise SystemExit(main())
