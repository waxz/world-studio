"""Jerk-limited motion, online: one axis at a time goes to a goal under a speed V, an acceleration A and a jerk J limit,
from whatever state it is in (the goal may move while it moves), and stops on it (an S-curve).

Each step it takes the largest jerk in [-J, J] from which the axis can still stop at or before the goal (`stop_offset`:
the shortest jerk-limited stop, a closed form) without going over V; the jerk is constant over the step, so position,
speed and acceleration are integrated exactly. Close to the goal at rest it lands on it.

    q, v, a = track_jerk(q, v, a, goal, dt, V, A, J)       arrays: each element an axis
    T = move_time_jerk(d, V, A, J)                         a rest-to-rest move of d: its time (for synchronising)
    v, a = move_peaks(d, V, A, J)                          and its peak speed and acceleration
"""

from __future__ import annotations

import numpy as np

# On the goal when what is left is what one step of jerk can take away: |a| <= J dt, |v| <= J dt^2 / 2,
# |e| <= J dt^3 / 6 (a constant-jerk step's own size). Settling that in one step is the only place the commanded
# motion is not an S-curve: a jump of at most J dt^3 / 6 (UR5e: 0.3 urad). Fixed thresholds smaller than a step's
# change leave a limit cycle around the goal; larger ones a bigger last jump.


def stop_offset(v: float, a: float, J: float, A: float) -> float:
    """How far forward an axis at speed v and acceleration a still goes when it brakes as hard as the limits let it
    (jerk -J to a peak deceleration, at most A, then +J back to rest): v = 0 and a = 0 at the end. 0 when it is not
    moving or accelerating forward."""
    if v <= 0.0 and a <= 0.0:
        return 0.0
    s = a * a + 2.0 * J * v
    if s < 0.0:  # moving backwards faster than the forward acceleration can turn: never forward
        return 0.0
    ap = -np.sqrt(s / 2.0)  # the peak deceleration without a plateau
    if ap > a:
        # decelerating harder than a stop at rest needs: easing the acceleration straight back to 0 still brings v below
        # 0; forward until v = 0 that way. (Braking harder still would stop sooner, but only by turning back: allowing
        # it makes the tracker pick such states and go back and forth, 17 % slower on random moves.)
        disc = a * a - 2.0 * J * v
        if disc < 0.0:
            disc = 0.0
        t = (-a - np.sqrt(disc)) / J
        return max(v * t + a * t * t / 2.0 + J * t ** 3 / 6.0, 0.0)
    t2 = 0.0
    if ap < -A:  # a plateau at -A
        ap = -A
        t2 = max((v + (a * a - 2.0 * A * A) / (2.0 * J)) / A, 0.0)
    t1 = (a - ap) / J
    x1 = v * t1 + a * t1 * t1 / 2.0 - J * t1 ** 3 / 6.0
    v1 = v + a * t1 - J * t1 * t1 / 2.0
    x2 = v1 * t2 + ap * t2 * t2 / 2.0
    v2 = v1 + ap * t2
    t3 = -ap / J
    x3 = v2 * t3 + ap * t3 * t3 / 2.0 + J * t3 ** 3 / 6.0
    return x1 + x2 + x3


def _step(x, v, a, j, dt, A):
    a1 = min(max(a + j * dt, -A), A)
    jj = (a1 - a) / dt  # the jerk it really has (the acceleration limit may cut it)
    return x + v * dt + a * dt * dt / 2.0 + jj * dt ** 3 / 6.0, v + a * dt + jj * dt * dt / 2.0, a1


def _track_one(x, v, a, goal, dt, V, A, J, iters: int = 30):
    e = goal - x
    if abs(a) <= J * dt and abs(v) <= J * dt * dt / 2.0 and abs(e) <= J * dt ** 3 / 6.0:
        return goal, 0.0, 0.0
    sg = 1.0 if e > 0 or (e == 0 and v < 0) else -1.0  # the goal ahead (+)
    x, v, a, G = sg * x, sg * v, sg * a, sg * goal
    tol = 1e-12

    def ok_ahead(j):  # stops at or before the goal, never over V forward
        x1, v1, a1 = _step(x, v, a, j, dt, A)
        vpeak = v1 + (a1 * a1 / (2.0 * J) if a1 > 0 else 0.0)
        return x1 + stop_offset(v1, a1, J, A) <= G + tol and vpeak <= V * (1.0 + 1e-12)

    def ok_back(j):  # never over V backwards
        _, v1, a1 = _step(x, v, a, j, dt, A)
        return v1 - (a1 * a1 / (2.0 * J) if a1 < 0 else 0.0) >= -V * (1.0 + 1e-12)

    if ok_ahead(J):
        j = J
    elif not ok_ahead(-J):
        j = -J  # already too late to stop on it: as hard as it can (it passes the goal and comes back)
    else:
        lo, hi = -J, J  # ok_ahead(lo), not ok_ahead(hi)
        for _ in range(iters):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if ok_ahead(mid) else (lo, mid)
        j = lo
    if not ok_back(j):  # the backward limit wins over going forward slower
        lo, hi = j, J  # not ok_back(lo); ok_back(J) holds (the most forward jerk)
        for _ in range(iters):
            mid = 0.5 * (lo + hi)
            lo, hi = (lo, mid) if ok_back(mid) else (mid, hi)
        j = hi
    x1, v1, a1 = _step(x, v, a, j, dt, A)
    return sg * x1, sg * v1, sg * a1


def track_jerk(q, v, a, goal, dt: float, V, A, J):
    """One step of every axis toward its goal under V, A and J (scalars or per axis). (q, v, a) after it."""
    q, v, a, goal = (np.array(x, float, ndmin=1) for x in (q, v, a, goal))
    n = len(q)
    V, A, J = (np.broadcast_to(np.asarray(x, float), (n,)) for x in (V, A, J))
    if dt <= 0:
        return q, v, a
    # an axis with no limits (zero, or 1e-12 and below) does not move
    out = np.array([_track_one(q[i], v[i], a[i], goal[i], dt, V[i], A[i], J[i])
                    if A[i] > 1e-12 and J[i] > 1e-12 and V[i] > 1e-12 else (q[i], 0.0, 0.0) for i in range(n)])
    return out[:, 0], out[:, 1], out[:, 2]


def move_time_jerk(d: float, V: float, A: float, J: float) -> float:
    """The time of the shortest rest-to-rest move of d under V, A and J."""
    d = abs(d)
    if d <= 0 or V <= 0 or A <= 0 or J <= 0:
        return 0.0

    def acc_time(v):  # from rest to v and back is 2 x this; the distance covered meanwhile: v x this
        return v / A + A / J if v * J >= A * A else 2.0 * np.sqrt(v / J)

    if d >= V * acc_time(V):
        return acc_time(V) + d / V
    v = (d * d * J / 4.0) ** (1.0 / 3.0)  # the peak speed without an acceleration plateau: d = v 2 sqrt(v / J)
    if v * J >= A * A:  # with one: d = v (v / A + A / J)
        v = (-A / J + np.sqrt((A / J) ** 2 + 4.0 * d / A)) * A / 2.0
    return 2.0 * acc_time(v)


def move_peaks(d: float, V: float, A: float, J: float) -> tuple[float, float]:
    """The peak speed and acceleration of the shortest rest-to-rest move of d under V, A and J."""
    d = abs(d)
    if d <= 0 or V <= 0 or A <= 0 or J <= 0:
        return 0.0, 0.0

    def acc_time(v):
        return v / A + A / J if v * J >= A * A else 2.0 * np.sqrt(v / J)

    v = V
    if d < V * acc_time(V):
        v = (d * d * J / 4.0) ** (1.0 / 3.0)
        if v * J >= A * A:
            v = (-A / J + np.sqrt((A / J) ** 2 + 4.0 * d / A)) * A / 2.0
    return v, (A if v * J >= A * A else float(np.sqrt(v * J)))
