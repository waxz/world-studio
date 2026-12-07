"""A dry-run drawn as a GIF, one per command: the robot as it moved, drawn offscreen by MuJoCo (whichever simulator
or robot ran it), with the command's name, the phase and the time written under it.

    studio dryrun SPEC --gif                  run, then draw every command of the run
    studio dryrun SPEC --render DIR           draw a finished run's folder (dry-run, hardware or a copy of one)

It reads NAME.log.npz (the whole run: the way to the pose, the command, the stop and the finish; NAME.npz in a folder
from before the logs). The angles drawn: the simulator's own (`q_sim`), or the robot's measured ones. The MuJoCo
worker draws them (studio/workers/dryrun_mujoco.py: render) with MUJOCO_GL=egl unless set, so no display is needed.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from studio.dryrun import sequence

BACKGROUND = (246, 246, 244)
INK, MUTED = (32, 33, 36), (95, 99, 104)
PHASE_COLOR = {"record": (26, 115, 232), "stop": (217, 101, 0), "aborted": (197, 34, 31), "release": (217, 101, 0)}


def angles(d: dict, shift) -> np.ndarray:
    """The simulated frame's angles of a run: q_sim from a simulator, else the measured q moved into it."""
    if "q_sim" in d:
        return np.asarray(d["q_sim"], float)
    return np.asarray(d["q"], float) + np.broadcast_to(np.asarray(shift, float), np.shape(d["q"])[1:])


def palette(frames: list):
    """One palette for every frame (no flicker), from a few frames side by side."""
    from PIL import Image

    pick = frames[:: max(1, len(frames) // 6)][:6]
    sheet = Image.new("RGB", (pick[0].width, pick[0].height * len(pick)))
    for i, f in enumerate(pick):
        sheet.paste(f, (0, i * f.height))
    return sheet.quantize(255, method=Image.Quantize.MEDIANCUT)


def write_gif(path: Path, images: np.ndarray, labels: list[tuple[str, str, str]], fps: float, title: str) -> Path:
    """images (n, h, w, 3); labels per frame: (left text, phase, right text)."""
    from PIL import Image, ImageDraw, ImageFont

    try:
        font = ImageFont.load_default(size=14)
        small = ImageFont.load_default(size=12)
    except TypeError:  # Pillow < 10.1
        font = small = ImageFont.load_default()
    h, w = images.shape[1:3]
    frames = []
    for img, (left, phase, right) in zip(images, labels):
        f = Image.new("RGB", (w, h + 44), BACKGROUND)
        f.paste(Image.fromarray(img), (0, 22))
        dr = ImageDraw.Draw(f)
        dr.text((8, 4), title, fill=INK, font=font)
        dr.text((8, h + 26), left, fill=MUTED, font=small)
        dr.text((w // 2, h + 26), phase, fill=PHASE_COLOR.get(phase, MUTED), font=font, anchor="ma")
        dr.text((w - 8, h + 26), right, fill=MUTED, font=small, anchor="ra")
        frames.append(f)
    pal = palette(frames)
    frames = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=round(1000 / fps), loop=0, optimize=False,
                   disposal=1)
    return path


def render_folder(spec_path: str, folder: str | Path, cfg=None, only: list[str] | None = None, fps: float = 25.0,
                  size: tuple[int, int] = (480, 360), phases: str = "all", azimuth: float = 135.0,
                  elevation: float = -20.0, zoom: float = 1.0, log=print) -> list[Path]:
    """NAME.gif in the folder for each command recorded there. phases: all (the whole run) or record (the command)."""
    import json

    from studio.config import load_config
    from studio.dryrun.run import DryRun
    from studio.dryrun.spec import load
    from studio.worker_client import WorkerClient

    folder = Path(folder).expanduser()
    spec = load(spec_path)
    dr = DryRun(spec, log=lambda *a: None)
    dr.prepare(False)
    if not dr.cmds:
        log("[gif] the spec has no commands")
        return []
    model = dr._message(dr.cmds[0])["model"]
    res = json.loads((folder / "result.json").read_text())
    names = [r["name"] for r in res["commands"] if not only or r["name"] in only]
    cfg = cfg or load_config(None)[0]
    python = cfg.simulator("mujoco").python_path()
    if python is None:
        log("[gif] drawing needs the MuJoCo worker: set python under [simulators.mujoco] in studio.toml")
        return []
    out = []
    with WorkerClient("mujoco", python, env={"MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl")}) as client:
        for name in names:
            f = folder / f"{name}.log.npz"
            if not f.exists():
                f = folder / f"{name}.npz"
            if not f.exists():
                continue
            d = dict(np.load(f))
            if list(d["joints"]) != list(dr.model.names):
                log(f"[gif] {name}: its joints are not the spec's")
                continue
            keep = np.ones(len(d["time"]), bool)
            if phases == "record" and "phase" in d:
                keep = d["phase"] == sequence.PHASES.index("record")
            idx = np.where(keep)[0]
            if not len(idx):
                continue
            stride = max(1, int(round(1.0 / (fps * spec.dt))))
            idx = idx[::stride]
            q = angles(d, dr.frames.shift)[idx]
            reply = client.request({"op": "dryrun_render", "model": model, "q": q, "width": size[0], "height": size[1],
                                    "azimuth": azimuth, "elevation": elevation, "zoom": zoom}, timeout=1800)
            ph = d["phase"][idx].astype(int) if "phase" in d else np.full(len(idx), 4)
            labels = [(f"t = {d['time'][k]:+6.2f} s", sequence.PHASES[p], f"{(k + 1) * spec.dt:5.2f} s into the run")
                      for k, p in zip(idx, ph)]
            real_fps = 1.0 / (stride * spec.dt)
            where = "the robot" if res.get("on") == "hardware" else res.get("spec", {}).get("simulator", "simulator")
            path = write_gif(folder / f"{name}.gif", reply["frames"], labels, real_fps, f"{spec.name}: {name} ({where})")
            log(f"[gif] {path} ({len(idx)} frames at {real_fps:.0f} per second, {path.stat().st_size / 1e6:.1f} MB)")
            out.append(path)
    return out
