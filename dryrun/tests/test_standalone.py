"""The package stands alone: it imports nothing from robot_studio, and its core loads with numpy, PyYAML and
pydantic only (what a robot's own computer needs)."""

import ast
import subprocess
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
HEAVY = ("studio", "mujoco", "pinocchio", "coal", "plotly", "torch", "PIL", "omni", "isaaclab", "fastmq")


def test_no_studio_import_in_the_source():
    bad = []
    for f in sorted((SRC / "dryrun").rglob("*.py")):
        for node in ast.walk(ast.parse(f.read_text(), str(f))):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else \
                [node.module or ""] if isinstance(node, ast.ImportFrom) and not node.level else []
            bad += [f"{f.relative_to(SRC)}:{node.lineno} {n}" for n in names if n.split(".")[0] == "studio"]
    assert not bad, bad


def test_the_core_loads_without_heavy_packages():
    code = (f"import sys; sys.path.insert(0, {str(SRC)!r})\n"
            "import dryrun.spec, dryrun.waves, dryrun.commands, dryrun.sequence, dryrun.safety, dryrun.actuator, "
            "dryrun.record, dryrun.backends, dryrun.robot, dryrun.session, dryrun.cli, dryrun.view\n"
            f"print(sorted(m for m in sys.modules if m.split('.')[0] in {HEAVY!r}))")
    out = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "[]", out.stdout
