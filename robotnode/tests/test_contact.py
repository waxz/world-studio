"""robotnode.contact: the force of a soft body on the arm, computed outside the simulator's contact solver."""
import numpy as np
import pytest

from robotnode.contact import HAND, BodyContact


def hit(m_arm, v, dt, hand, inside=True, T=0.05):
    """An arm of m_arm kg coasting at v toward the body, moved as the simulators do (speed first, then place)."""
    c, x, s, F = BodyContact(m=hand), 0.0, -v, []
    for _ in range(int(T / dt)):
        f = c.step(x, s, dt, m_arm if inside else None)
        F.append(f)
        s += dt * f / m_arm
        x += dt * s
    return c, s, np.array(F)


@pytest.mark.parametrize("hand", [0.6, None])
@pytest.mark.parametrize("m_arm", [0.5, 2.0, 8.0])
def test_peak_and_rebound_at_a_coarse_step(m_arm, hand):
    c, s, F = hit(m_arm, 0.25, 0.002, hand)
    mu = 1 / (1 / m_arm + (0 if hand is None else 1 / hand))
    assert c.peak == pytest.approx(0.25 * np.sqrt(HAND["k"] * mu), rel=0.01)   # (0.5 kg: the whole contact is 3 steps)
    assert c.impulse == pytest.approx(2 * mu * 0.25, rel=0.03)      # elastic: the speed between the two turns round
    assert s == pytest.approx(-0.25 + 2 * mu * 0.25 / m_arm, abs=0.01)


def test_without_the_mass_it_converges_with_the_step():
    e = [abs(hit(2.0, 0.25, h, 0.6, inside=False)[0].peak / (0.25 * np.sqrt(75000 * 1.2 / 2.6)) - 1) for h in (0.002, 0.0005)]
    assert e[1] < 0.01 < e[0]


def test_touching_at_the_start_gives_no_force_and_loss_takes_energy():
    assert BodyContact().step(3.0, 0.0, 0.002, 2.0) == 0.0
    c, x, s = BodyContact(m=None, loss=2.0), 0.0, -0.25
    for _ in range(100):
        s += 0.0005 * c.step(x, s, 0.0005, 2.0) / 2.0
        x += 0.0005 * s
    assert 0 < s < 0.24


@pytest.mark.parametrize("bad", [dict(k=0), dict(m=-1), dict(loss=-1), dict(m=None, press=5), dict(k=float("nan"))])
def test_refuses(bad):
    with pytest.raises(ValueError):
        BodyContact(**bad)


def test_a_hand_pushes_the_arm_in_the_runner():
    """The disturb task with a contact: a hand pressing with 20 N on the held arm: the force settles at 20 N, and the task says what it was."""
    pytest.importorskip("mujoco")
    from test_plugins_tasks import EXAMPLES, _board, _sim, _table

    from robotnode.config import load
    from robotnode.tasks import TaskClient

    cfg = load(EXAMPLES / "robots" / "ur5e_teleop.yaml")
    cfg.controller.kind = "teleop"
    bus, runner, node = _sim(cfg)
    board, client = _board(bus, cfg, "runner"), TaskClient(cfg, bus)
    runner.run(duration=0.5, poll=node.poll)
    a = client.start("disturb", link="wrist_3_link", force=[0, 0, -1], duration=1.0, contact={"press": 20.0, "loss": 1.0})
    runner.run(duration=0.9, poll=node.poll)
    c = runner.disturb[a]["contact"]
    assert c.impulse == pytest.approx(20.0 * 0.9, rel=0.05)
    runner.run(duration=0.3, poll=node.poll)
    done = _table(board)[a]
    assert done["state"] == "done" and 20.0 <= done["result"]["peak_n"] <= 45.0 and done["result"]["depth_mm"] > 0.2
    bad = client.start("disturb", link="wrist_3_link", force=[0, 0, -1], contact={"spring": 1})
    runner.run(duration=0.1, poll=node.poll)
    assert _table(board)[bad]["state"] == "error"
