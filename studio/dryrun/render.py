"""`studio dryrun SPEC --gif | --render DIR`: the package's GIFs (dryrun/analysis/render.py), drawn in the studio's
MuJoCo worker (its own venv), with MUJOCO_GL=egl unless set, so no display is needed."""

from __future__ import annotations

import os
from pathlib import Path

from dryrun.analysis.analyze import write_media
from dryrun.analysis.render import angles, palette, write_gif  # noqa: F401
from dryrun.analysis.render import render_folder as _render


def _worker(cfg, log):
    from studio.config import load_config
    from studio.worker_client import WorkerClient

    cfg = cfg or load_config(None)[0]
    python = cfg.simulator("mujoco").python_path()
    if python is None:
        log("[gif] drawing needs the MuJoCo worker: set python under [simulators.mujoco] in studio.toml")
        return None
    return WorkerClient("mujoco", python, env={"MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl")})


def render_folder(spec_path: str, folder: str | Path, cfg=None, only: list[str] | None = None, log=print,
                  **kw) -> list[Path]:
    """NAME.gif in the folder for each command recorded there (render_folder of the package: fps, size, phases,
    view, zoom)."""
    w = _worker(cfg, log)
    if w is None:
        return []
    with w as client:
        return _render(folder, spec_path, only, draw=lambda m: client.request(m, timeout=1800), log=log, **kw)


def media_folder(spec_path: str, folder: str | Path, cfg=None, log=print):
    """The report's pictures (media/), drawn in the MuJoCo worker."""
    w = _worker(cfg, log)
    if w is None:
        return None
    with w as client:
        return write_media(folder, spec_path, draw=lambda m: client.request(m, timeout=1800), log=log)
