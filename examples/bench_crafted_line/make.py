"""Writes the benchmark's two projects: one layout, its machines model-crafter's (this folder) or the library's (../bench_library_line).

    ~/.venv/bin/python examples/bench_crafted_line/make.py [MODULES]      # 10 m a module; 10 by default

A module: four 2 m belts, a push diverter with its eye and bin, a wheel diverter with its eye and bin. The library's machines get the
crafted ones' numbers (lengths, heights, wheels, beams), so only what they are made of differs. ../crafted_line has the crafted assets."""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CRAFTED = {k: f"../crafted_line/assets/{k}/{k}.urdf" for k in ("belt_2m", "push_diverter", "wheel_diverter", "photo_eye", "laser_gate")}
LIBRARY = {"belt_2m": ("belt_conveyor", "length: 2.0"), "push_diverter": ("pusher_diverter", "length: 1.0"),
           "wheel_diverter": ("wheel_sorter", "length: 1.0, rows: 6, columns: 4, open_side: right"), "photo_eye": ("ir_sensor", "beam_height: 0.82"),
           "laser_gate": ("laser_banner", "mount: top, beams: 24, span: 0.69, beam_bottom: 0.77, beam_top: 1.27")}


def project(crafted: bool, modules: int = 10) -> str:
    rows = []

    def put(kind, name, x):
        asset, more = (CRAFTED[kind], "") if crafted else (LIBRARY[kind][0], f", params: {{{LIBRARY[kind][1]}}}")
        rows.append(f"    - {{asset: {asset}, name: {name}, pos: [{x:.1f}, 0.0, 0.0]{more}}}")

    rows.append("    - {asset: parcel_source, name: source, pos: [0.1, 0.0, 0.0], params: {interval: 1.6, jitter: 0.1, yaw_jitter_deg: 3.0, pool: 100, seed: 5, "
                "min_length: 0.25, max_length: 0.4, min_width: 0.18, max_width: 0.35, min_height: 0.12, max_height: 0.25, min_mass: 0.5, max_mass: 5.0}}")
    for m in range(modules):
        x, n = 10.0 * m, f"{m + 1:02d}"
        for k in range(4):
            put("belt_2m", f"belt_{n}{'abcd'[k]}", x + 2 * k)
        put("photo_eye", f"push_eye_{n}", x + 8)
        put("push_diverter", f"pusher_{n}", x + 8)
        rows.append(f"    - {{asset: chute_bin, name: push_bin_{n}, pos: [{x + 8.5:.1f}, 0.36, 0.0], rpy: [0.0, 0.0, 1.570796]}}")
        put("photo_eye", f"wheel_eye_{n}", x + 9)
        put("wheel_diverter", f"wheels_{n}", x + 9)
        rows.append(f"    - {{asset: chute_bin, name: wheel_bin_{n}, pos: [{x + 9.6:.1f}, -0.36, 0.0], rpy: [0.0, 0.0, -1.570796], params: {{width: 1.0}}}}")
    put("laser_gate", "gate", 3.0)
    rows.append(f"    - {{asset: chute_bin, name: end_bin, pos: [{10.0 * modules:.1f}, 0.0, 0.0]}}")
    what, plc = ("model-crafter's machines", "plc.py") if crafted else ("the library's machines", "../bench_crafted_line/plc.py")
    return f"""# Written by examples/bench_crafted_line/make.py (its README): the same line in bench_crafted_line and bench_library_line.
project:
  name: "Long line of machines: {what}"
  description: "{10 * modules} m of belts, push and wheel diverters at 1 m/s, from {what}: to compare their pace"
robots: []
world:
  ground: true
  assets:
""" + "\n".join(rows) + f"""
line:
  name: line
  simulator: mujoco
  timestep: 0.002
  scan: 0.004
  controllers: [{plc}]
"""


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    for folder, crafted in ((HERE, True), (HERE.with_name("bench_library_line"), False)):
        folder.mkdir(exist_ok=True)
        (folder / "project.yaml").write_text(project(crafted, n), encoding="utf-8", newline="\n")
