"""Simple planners: a motion from rest to rest, sampled at any time as (q, dq, ddq).

  JointMove  quintic in joint space (every joint starts and stops together, zero speed and acceleration at both ends);
             its duration from the joints' top speed and acceleration
  LineMove   the tool along a straight line with a quintic time scaling, the joints from inverse kinematics at each
             sample (seeded by the previous); speeds and accelerations by differences
"""

from __future__ import annotations

import numpy as np

# quintic s(u) = 10u^3 - 15u^4 + 6u^5: top speed 1.875 / T, top acceleration 5.774 / T^2 (per unit distance)
V_PEAK, A_PEAK = 1.875, 5.7735


def quintic(u):
    u = np.clip(u, 0.0, 1.0)
    s = u ** 3 * (10 - 15 * u + 6 * u * u)
    ds = 30 * u * u * (1 - u) ** 2
    dds = 60 * u * (1 - u) * (1 - 2 * u)
    return s, ds, dds


def duration(distance, max_speed, max_acc) -> float:
    """The shortest quintic move over `distance` (per axis; the slowest axis decides) within the limits."""
    d = np.abs(np.atleast_1d(distance))
    v = np.broadcast_to(max_speed, d.shape)
    a = np.broadcast_to(max_acc, d.shape)
    return float(max(np.max(V_PEAK * d / v), np.max(np.sqrt(A_PEAK * d / a)), 1e-3))


class JointMove:
    def __init__(self, q0, q1, max_speed, max_acc):
        self.q0, self.q1 = np.asarray(q0, float), np.asarray(q1, float)
        self.T = duration(self.q1 - self.q0, max_speed, max_acc)

    def sample(self, t: float):
        s, ds, dds = quintic(t / self.T)
        d = self.q1 - self.q0
        return self.q0 + s * d, ds / self.T * d, dds / self.T ** 2 * d


class LineMove:
    def __init__(self, kin, q0, p1, R1, max_speed, max_acc, dt: float = 0.004):
        """From the joints q0 to the tool at p1 (rotation R1, None: q0's), along the straight line; max_speed in m/s
        and max_acc in m/s^2 of the tool. The joints are solved at every dt and interpolated between."""
        from robotnode.control.kinematics import rotation_error

        self.kin = kin
        p0, R0 = kin.tip_pose(q0)
        R1 = R0 if R1 is None else np.asarray(R1, float)
        L = float(np.linalg.norm(np.asarray(p1) - p0))
        self.T = duration(L, max_speed, max_acc) if L > 0 else 0.0
        turn = rotation_error(R1, R0)  # axis-angle from R0 to R1 (world)
        n = max(2, int(np.ceil(self.T / dt)) + 1)
        self.t = np.linspace(0.0, self.T, n)
        qs, q = [], np.asarray(q0, float)
        import pinocchio as pin

        for tk in self.t:
            s, _, _ = quintic(tk / self.T if self.T > 0 else 1.0)
            p = p0 + s * (np.asarray(p1) - p0)
            R = pin.exp3(s * turn) @ R0
            q, _, _ = kin.ik(p, R, q, restarts=0)  # along the line from the last point: no jump to another configuration
            qs.append(q)
        self.q = np.array(qs)
        self.dq = np.gradient(self.q, self.t, axis=0) if n > 2 else np.zeros_like(self.q)
        self.ddq = np.gradient(self.dq, self.t, axis=0) if n > 2 else np.zeros_like(self.q)
        self.dq[[0, -1]] = 0.0
        self.ddq[[0, -1]] = 0.0

    def sample(self, t: float):
        t = min(max(t, 0.0), self.T)
        k = int(np.searchsorted(self.t, t, side="right") - 1)
        k = min(max(k, 0), len(self.t) - 2)
        u = (t - self.t[k]) / (self.t[k + 1] - self.t[k])
        lerp = lambda a: a[k] + u * (a[k + 1] - a[k])  # noqa: E731
        return lerp(self.q), lerp(self.dq), lerp(self.ddq)
