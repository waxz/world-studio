"""A run drawn as a GIF, one per command: the robot as it moved, drawn offscreen by MuJoCo (whichever simulator or
robot ran it), with the command's name, the phase and the time written under it.

    dryrun gif FOLDER [--only NAME] [--phases record]      draw a run's folder (simulator, robot, or a copy of one)

It reads NAME.log.npz (the whole run: the way to the pose, the command, the stop and the finish; NAME.npz in a folder
from before the logs). The angles drawn: the simulator's own (`q_sim`), or the robot's measured ones. MuJoCo draws
them in this process (backends/mujoco.py: render), with MUJOCO_GL=egl unless set, so no display is needed; robot_studio
passes `draw` to draw them in its MuJoCo worker instead. Needs `dryrun[mujoco]` (MuJoCo and Pillow).
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from dryrun import sequence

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


# Viewpoints (azimuth, elevation in degrees; MuJoCo's free camera, the robot facing +x): the camera looks at the middle
# of the robot over the whole run, from far enough to keep it all in view.
VIEWS = {"three_quarter": (135.0, -20.0), "front": (180.0, -8.0), "side": (90.0, -8.0), "top": (180.0, -85.0)}
REPORT_VIEWS = ("three_quarter", "front", "side")


def _view(view) -> tuple[float, float]:
    if isinstance(view, str):
        if view not in VIEWS:
            raise ValueError(f"no view '{view}' ({', '.join(VIEWS)}, or azimuth,elevation)")
        return VIEWS[view]
    return float(view[0]), float(view[1])


class _Runs:
    """A run's folder, ready to draw: the spec's robot as the simulators build it, and each command's angles."""

    def __init__(self, folder, spec=None, draw=None, log=print):
        import json

        from dryrun.session import Session
        from dryrun.spec import DryRunSpec, load

        self.folder = Path(folder).expanduser()
        self.res = json.loads((self.folder / "result.json").read_text())
        if spec is None:
            spec = DryRunSpec.model_validate(self.res["spec"])
        elif not isinstance(spec, DryRunSpec):
            spec = load(spec)
        self.spec, self.log = spec, log
        s = Session(spec, log=lambda *a: None)
        s.prepare()
        self.session, self.model = s, s.model_message()
        if draw is None:
            os.environ.setdefault("MUJOCO_GL", "egl")
            from dryrun.backends.mujoco import render as draw
        self.draw = draw
        self.where = "the robot" if self.res.get("on") == "hardware" else (
            self.res.get("simulator") or self.res.get("spec", {}).get("simulator", "simulator"))

    def names(self, only=None) -> list[str]:
        return [r["name"] for r in self.res["commands"] if not only or r["name"] in only]

    def frames(self, name: str, fps: float, phases: str = "all"):
        """(the recording, the rows drawn, frames per second) or None."""
        f = self.folder / f"{name}.log.npz"
        if not f.exists():
            f = self.folder / f"{name}.npz"
        if not f.exists():
            return None
        d = dict(np.load(f))
        if list(d["joints"]) != list(self.session.names):
            self.log(f"[gif] {name}: its joints are not the spec's")
            return None
        keep = np.ones(len(d["time"]), bool)
        if phases == "record" and "phase" in d:
            keep = d["phase"] == sequence.PHASES.index("record")
        idx = np.where(keep)[0]
        if not len(idx):
            return None
        stride = max(1, int(round(1.0 / (fps * self.spec.dt))))
        return d, idx[::stride], 1.0 / (stride * self.spec.dt)

    def images(self, d, idx, view, size, zoom=1.0) -> np.ndarray:
        az, el = _view(view)
        q = angles(d, self.session.frames.shift)[idx]
        reply = self.draw({"op": "dryrun_render", "model": self.model, "q": q, "width": size[0], "height": size[1],
                           "azimuth": az, "elevation": el, "zoom": zoom})
        return np.asarray(reply["frames"])


def render_folder(folder: str | Path, spec=None, only: list[str] | None = None, fps: float = 25.0,
                  size: tuple[int, int] = (480, 360), phases: str = "all", view="three_quarter", zoom: float = 1.0,
                  draw=None, log=print) -> list[Path]:
    """NAME.gif in the folder for each command recorded there (NAME_VIEW.gif for a view other than three_quarter).
    spec: the spec (a path or a DryRunSpec; default the one in result.json); phases: all (the whole run) or record
    (the command); view: a name in VIEWS or (azimuth, elevation); draw(msg) -> {"frames"}: how to draw (default
    MuJoCo in this process)."""
    runs = _Runs(folder, spec, draw, log)
    tag = "" if view == "three_quarter" else f"_{view if isinstance(view, str) else 'view'}"
    out = []
    for name in runs.names(only):
        got = runs.frames(name, fps, phases)
        if got is None:
            continue
        d, idx, real_fps = got
        imgs = runs.images(d, idx, view, size, zoom)
        ph = d["phase"][idx].astype(int) if "phase" in d else np.full(len(idx), 4)
        labels = [(f"t = {d['time'][k]:+6.2f} s", sequence.PHASES[p], f"{(k + 1) * runs.spec.dt:5.2f} s into the run")
                  for k, p in zip(idx, ph)]
        path = write_gif(runs.folder / f"{name}{tag}.gif", imgs, labels, real_fps,
                         f"{runs.spec.name}: {name} ({runs.where})")
        log(f"[gif] {path} ({len(idx)} frames at {real_fps:.0f} per second, {path.stat().st_size / 1e6:.1f} MB)")
        out.append(path)
    return out


def media_folder(folder: str | Path, spec=None, only: list[str] | None = None, fps: float = 10.0,
                 size: tuple[int, int] = (320, 240), views=REPORT_VIEWS, zoom: float = 1.0, draw=None,
                 log=print) -> Path | None:
    """The report's pictures: per command and view one JPEG of all its frames in a grid (media/NAME_VIEW.jpg), and
    media/index.json with the time and phase of each frame. The report shows the frame of the time under the cursor."""
    import json

    from PIL import Image

    runs = _Runs(folder, spec, draw, log)
    media = runs.folder / "media"
    media.mkdir(exist_ok=True)
    index = {"fps": fps, "width": size[0], "height": size[1], "views": list(views), "commands": {}}
    for name in runs.names(only):
        got = runs.frames(name, fps)
        if got is None:
            continue
        d, idx, real_fps = got
        cols = max(1, min(len(idx), 8000 // size[0]))
        rows = -(-len(idx) // cols)
        entry = {"fps": real_fps, "cols": cols, "rows": rows, "t": d["time"][idx].round(4).tolist(),
                 "phase": (d["phase"][idx].astype(int).tolist() if "phase" in d else [4] * len(idx)), "sheets": {}}
        for view in views:
            imgs = runs.images(d, idx, view, size, zoom)
            sheet = Image.new("RGB", (cols * size[0], rows * size[1]), BACKGROUND)
            for k, img in enumerate(imgs):
                sheet.paste(Image.fromarray(img), ((k % cols) * size[0], (k // cols) * size[1]))
            path = media / f"{name}_{view}.jpg"
            sheet.save(path, quality=72, optimize=True)
            entry["sheets"][view] = f"media/{path.name}"
        index["commands"][name] = entry
        log(f"[media] {name}: {len(idx)} frames x {len(views)} views")
    (media / "index.json").write_text(json.dumps(index))
    return media / "index.json"
