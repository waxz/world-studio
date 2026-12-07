"""A run's joint angles as plain files, for other tools: `dryrun export FOLDER [--format csv,json,npz,pt]`.

    export/NAME.csv    time, phase, then one column per joint (the URDF joint angle, rad)
    export/NAME.json   {"name", "dt", "joints", "time", "phase", "q", "target"}: rows of the URDF joint angles and of
                       the targets sent (the controller's frame), for a web page or the studio's player
                       (studio/dryrun/player.py streams it to a robot in the studio's 3D view)
    export/NAME.npz    the same arrays
    export/NAME.pt     PACE's names (torch): time, dof_pos (URDF angles), des_dof_pos (targets), joint_names, dt

The angles are the ones a viewer of the URDF needs: the simulator's own joint angle (`q_sim`), or on the robot the
measured angle moved into the URDF's frame (the encoder bias of the spec's actuator taken off). The whole run is
there: the way to the start pose, the command (phase 4, time from 0), the stop and the finish.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

FORMATS = ("csv", "json", "npz", "pt")


def export_folder(folder: str | Path, spec=None, formats=("csv", "json"), only: list[str] | None = None,
                  out: str | Path | None = None, log=print) -> list[Path]:
    from dryrun.analysis.render import angles
    from dryrun.session import Session
    from dryrun.spec import DryRunSpec, load

    folder = Path(folder).expanduser()
    res = json.loads((folder / "result.json").read_text())
    if spec is None:
        spec = DryRunSpec.model_validate(res["spec"])
    elif not isinstance(spec, DryRunSpec):
        spec = load(spec)
    bad = [f for f in formats if f not in FORMATS]
    if bad:
        raise ValueError(f"no format {', '.join(bad)} ({', '.join(FORMATS)})")
    s = Session(spec, log=lambda *a: None)
    s.prepare()
    dest = Path(out).expanduser() if out else folder / "export"
    dest.mkdir(parents=True, exist_ok=True)
    written = []
    for r in res["commands"]:
        name = r["name"]
        if only and name not in only:
            continue
        f = folder / f"{name}.log.npz"
        if not f.exists():
            continue
        d = dict(np.load(f))
        q = angles(d, s.frames.shift)
        t = np.asarray(d["time"], float)
        phase = np.asarray(d.get("phase", np.full(len(t), 4)), int)
        target = np.asarray(d["target"], float)
        joints = [str(j) for j in d["joints"]]
        if "csv" in formats:
            p = dest / f"{name}.csv"
            np.savetxt(p, np.column_stack([t, phase, q]), delimiter=",", comments="",
                       header="time,phase," + ",".join(joints), fmt=["%.5f", "%d"] + ["%.6f"] * len(joints))
            written.append(p)
        if "json" in formats:
            p = dest / f"{name}.json"
            p.write_text(json.dumps({"name": name, "dt": spec.dt, "joints": joints, "time": t.round(5).tolist(),
                                     "phase": phase.tolist(), "q": q.round(6).tolist(),
                                     "target": target.round(6).tolist(), "on": res.get("on", "simulator")},
                                    separators=(",", ":")))
            written.append(p)
        if "npz" in formats:
            p = dest / f"{name}.npz"
            np.savez_compressed(p, time=t, phase=phase, q=q, target=target, joints=np.array(joints), dt=spec.dt)
            written.append(p)
        if "pt" in formats:
            try:
                import torch
            except ImportError:
                log("[export] .pt needs torch (pip install 'dryrun[torch]'); skipped")
            else:
                p = dest / f"{name}.pt"
                torch.save({"time": torch.tensor(t), "dof_pos": torch.tensor(q), "des_dof_pos": torch.tensor(target),
                            "joint_names": joints, "dt": spec.dt}, p)
                written.append(p)
    log(f"[export] {len(written)} files in {dest}")
    return written


def load_trajectory(path: str | Path) -> dict:
    """An exported file (json, csv or npz) back as {"time", "q" (rows), "joints", "phase"}."""
    path = Path(path)
    if path.suffix == ".json":
        d = json.loads(path.read_text())
        return {"time": np.asarray(d["time"], float), "q": np.asarray(d["q"], float), "joints": d["joints"],
                "phase": np.asarray(d.get("phase", []), int)}
    if path.suffix == ".npz":
        d = np.load(path)
        return {"time": d["time"], "q": d["q"], "joints": [str(j) for j in d["joints"]], "phase": d["phase"]}
    if path.suffix == ".csv":
        head = path.read_text().splitlines()[0].split(",")
        a = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
        return {"time": a[:, 0], "phase": a[:, 1].astype(int), "q": a[:, 2:], "joints": head[2:]}
    raise ValueError(f"{path.name}: not an exported trajectory (.json, .csv, .npz)")
