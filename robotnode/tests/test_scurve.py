"""The online S-curve: never over the speed, acceleration or jerk limit, lands on the goal, also when it moves."""

import numpy as np

from robotnode.control.scurve import move_peaks, move_time_jerk, stop_offset, track_jerk


def _run(goal_at, V, A, J, dt, steps=60000, settle_after=0):
    q = v = a = np.zeros(1)
    worst = np.zeros(3)
    for k in range(steps):
        goal = goal_at(k, q)
        q1, v1, a1 = track_jerk(q, v, a, goal, dt, V, A, J)
        worst = np.maximum(worst, [abs(v1[0]) / V, abs(a1[0]) / A, abs((a1 - a)[0]) / dt / J])
        q, v, a = q1, v1, a1
        if k >= settle_after and q[0] == goal[0] and v[0] == 0 and a[0] == 0:
            return k, worst
    raise AssertionError("never landed")


def test_rest_to_rest_within_limits_and_near_the_shortest_time():
    rng = np.random.default_rng(3)
    ratios = []
    for _ in range(60):
        V, A, J, dt = rng.uniform(0.3, 2), rng.uniform(0.5, 5), rng.uniform(5, 60), rng.choice([0.002, 0.004])
        d = rng.uniform(-2, 2) * rng.choice([1e-3, 1e-2, 1.0])
        k, worst = _run(lambda k, q: np.array([d]), V, A, J, dt)
        assert np.all(worst <= 1 + 1e-9), worst
        ratios.append((k + 1) * dt / move_time_jerk(d, V, A, J))
    assert np.median(ratios) < 1.03 and max(ratios) < 1.3


def test_moving_goal_within_limits():
    rng = np.random.default_rng(4)
    for _ in range(40):
        V, A, J, dt = rng.uniform(0.3, 2), rng.uniform(0.5, 5), rng.uniform(5, 60), 0.004
        jumps = {40: rng.uniform(-1, 1), 160: rng.uniform(-0.01, 0.01), 400: rng.uniform(-1, 1)}
        state = {"goal": np.array([rng.uniform(-2, 2)])}

        def goal_at(k, q):
            if k in jumps:
                state["goal"] = q + jumps[k]
            return state["goal"]

        _, worst = _run(goal_at, V, A, J, dt, settle_after=401)
        assert np.all(worst <= 1 + 1e-9), worst


def test_stop_offset_is_the_shortest_stop():
    """From a moving state, a goal at stop_offset (and a hair) is reached without passing it. Moving forward and not
    decelerating, one 5 % nearer is passed: there the closed form is the shortest jerk-limited stop. (Decelerating, it is
    the shortest stop at rest; braking harder and turning back can stop sooner, which the tracker leaves out.)"""
    J, A, V, dt = 20.0, 3.0, 2.0, 0.001
    assert stop_offset(0.0, 0.0, J, A) == 0.0 and stop_offset(-1.0, -1.0, J, A) == 0.0
    for v0, a0 in ((0.8, 1.0), (0.8, -1.0), (1.5, 2.5), (0.2, -2.0), (1.9, 0.0)):
        d = stop_offset(v0, a0, J, A)
        cases = [(d * (1 + 1e-6) + 1e-9, False)] + ([(0.95 * d, True)] if a0 >= 0 else [])
        for goal, passes in cases:
            q, v, a, far = np.zeros(1), np.array([v0]), np.array([a0]), 0.0
            for _ in range(20000):
                q, v, a = track_jerk(q, v, a, np.array([goal]), dt, V, A, J)
                far = max(far, q[0])
                if q[0] == goal and v[0] == 0 and a[0] == 0:
                    break
            assert (far > goal + 1e-9) == passes, (v0, a0, d, goal, far)


def test_peaks():
    v, a = move_peaks(1.0, 1.0, 3.0, 20.0)
    assert v == 1.0 and a == 3.0
    v, a = move_peaks(1e-4, 1.0, 3.0, 20.0)  # short: neither limit reached
    assert v < 1.0 and a < 3.0
