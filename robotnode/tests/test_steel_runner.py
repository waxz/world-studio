"""The Steel runner (robotnode/runner/steel.py) on examples/sculta_arm: built from its URDF, it holds a pose under gravity with its
implicit drives, the same sag and drive torques as the MuJoCo runner on the same config; a reset puts the joints back."""
from pathlib import Path

import numpy as np
import pytest

EXAMPLE = Path(__file__).resolve().parents[2] / "examples" / "sculta_arm" / "sculta_arm.yaml"


def _hold(kind, seconds=1.0):
    from robotnode.config import load
    from robotnode.runner import make_robot

    cfg = load(EXAMPLE)
    cfg.runner.kind = kind
    r = make_robot(cfg, log=lambda *a: None)
    q0 = np.asarray(cfg.robot.initial, float)
    kp, kd = np.asarray(r.kp, float), np.asarray(r.kd, float)
    for _ in range(int(seconds / cfg.runner.dt)):
        r.apply(q0, np.zeros(4), np.zeros(4), kp, kd)
        r.step()
    out = r.state()
    return r, q0, out


def test_steel_holds_like_mujoco():
    pytest.importorskip("newton")
    wp = pytest.importorskip("warp")
    pytest.importorskip("mujoco")
    if not wp.is_cuda_available():
        pytest.skip("no CUDA card: Steel's full solver needs one")
    rs, q0, (_, qs, dqs, taus) = _hold("steel")
    _, _, (_, qm, _, taum) = _hold("mujoco")
    assert np.abs(dqs).max() < 1e-3                                   # at rest
    assert np.allclose(qs, qm, atol=np.radians(0.02))                 # the same sag (0.76 deg on the shoulder)
    assert np.allclose(taus, taum, atol=0.05)                         # the same gravity torques (-7.93 N m on the shoulder)
    assert abs(taus[1]) > 5.0                                         # (it carries the arm)
    rs.set_state(q0 + 0.1)
    assert np.allclose(rs.state()[1], q0 + 0.1, atol=1e-5)


def test_backend_choices():
    from robotnode.cli import BACKENDS
    from robotnode.config import load
    from robotnode.runner import make_robot

    assert "steel" in BACKENDS
    cfg = load(EXAMPLE)
    cfg.runner.kind = "bullet"
    with pytest.raises(ValueError, match="steel"):
        make_robot(cfg)
    assert load(EXAMPLE).runner.steel == {"substeps": 1}


def test_wsl_puts_windows_driver_first(tmp_path, monkeypatch):
    """In WSL a Linux libcuda.so on the system's path sees no card: Windows' driver first, once; elsewhere nothing changes."""
    from robotnode import gpu

    monkeypatch.setattr(gpu, "WSL", str(tmp_path))
    assert gpu.driver_env({"LD_LIBRARY_PATH": "/a"}) == {"LD_LIBRARY_PATH": "/a"} and gpu.driver_env({}) == {}
    (tmp_path / "libcuda.so.1").write_bytes(b"")
    env = gpu.driver_env({"LD_LIBRARY_PATH": "/a"})
    assert env["LD_LIBRARY_PATH"].split(":") == [str(tmp_path), "/a"] and gpu.driver_env(env) == env
