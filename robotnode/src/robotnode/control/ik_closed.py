"""Closed-form inverse kinematics for the two 6-joint layouts most arms have, from the joints' own axes (product of
exponentials at the zero pose: each joint's axis direction and a point on it), solved with the Paden-Kahan subproblems:

  parallel3   joints 2, 3, 4 turn about parallel axes and the axes of 5 and 6 meet (the UR layout; the reBot B601)
  spherical   joints 2 and 3 parallel, the axes of 4, 5, 6 meet in one point (the PUMA layout; the PAROL6)

Every solution (up to 8) comes out; each is checked by the forward kinematics, so a geometry the layout does not
really have gives none rather than a wrong one. layout() says which layout a model has (None: neither: the numeric
solver alone).
"""

from __future__ import annotations

import numpy as np

EPS = 1e-9


def _rot(k, t) -> np.ndarray:
    """Rotation by t about the unit axis k (Rodrigues)."""
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


def _exp(k, p, t) -> np.ndarray:
    """The rigid motion of a turn t about the line through p along k (4 x 4)."""
    T = np.eye(4)
    R = _rot(k, t)
    T[:3, :3], T[:3, 3] = R, p - R @ p
    return T


def sp1(k, p, q) -> float:
    """The angle about k that turns vector p onto q (their parts across k; least squares when they cannot meet)."""
    pp, qq = p - (k @ p) * k, q - (k @ q) * k
    return float(np.arctan2(k @ np.cross(pp, qq), pp @ qq))


def sp3(k, p, q, d) -> list[float]:
    """The angles about k (through the origin) that put vector p at distance d from q: none when it cannot."""
    pp, qq = p - (k @ p) * k, q - (k @ q) * k
    dd = d * d - (k @ (p - q)) ** 2
    a, b = np.linalg.norm(pp), np.linalg.norm(qq)
    if a < EPS or b < EPS or dd < 0:
        return []
    c = (a * a + b * b - dd) / (2 * a * b)
    if abs(c) > 1 + 1e-9:
        return []
    t0 = np.arctan2(k @ np.cross(pp, qq), pp @ qq)
    phi = float(np.arccos(np.clip(c, -1, 1)))
    return [float(t0 + phi), float(t0 - phi)] if phi > 1e-12 else [float(t0)]


def sp4(h, k, p, d) -> list[float]:
    """The angles t with h . rot(k, t) p = d: none when it cannot."""
    par = (k @ p) * k
    A, B = h @ (p - par), h @ np.cross(k, p)
    r = np.hypot(A, B)
    if r < EPS:
        return []
    c = (d - h @ par) / r
    if abs(c) > 1 + 1e-9:
        return []
    t0 = np.arctan2(B, A)
    phi = float(np.arccos(np.clip(c, -1, 1)))
    return [float(t0 + phi), float(t0 - phi)] if phi > 1e-12 else [float(t0)]


def _line_gap(w1, p1, w2, p2) -> float:
    n = np.cross(w1, w2)
    if np.linalg.norm(n) < 1e-9:
        return float(np.linalg.norm(np.cross(p2 - p1, w1)))
    return float(abs((p2 - p1) @ n) / np.linalg.norm(n))


def _meet(w1, p1, w2, p2) -> np.ndarray:
    """The point where two crossing lines meet (the midpoint of their common normal)."""
    A = np.array([[w1 @ w1, -w1 @ w2], [w1 @ w2, -w2 @ w2]])
    b = np.array([(p2 - p1) @ w1, (p2 - p1) @ w2])
    s, t = np.linalg.solve(A, b)
    return (p1 + s * w1 + p2 + t * w2) / 2


class ClosedIK:
    """The closed-form solutions for one model's arm (from robotnode.control.kinematics.Kinematics)."""

    def __init__(self, kin, tol: float = 1e-6):
        self.kin = kin
        self.layout = None
        if len(kin.idx) != 6:
            return
        m, d, pin = kin.model, kin.data, kin.pin
        q0 = np.zeros(6)
        pin.forwardKinematics(m, d, kin._q(q0))
        pin.updateFramePlacements(m, d)
        w, p = [], []
        for i in kin.order:
            jm = m.joints[i]
            name = jm.shortname()
            if "Prismatic" in name or name.endswith(("PX", "PY", "PZ")):
                return
            if name.endswith("RX"):
                a = np.array([1.0, 0, 0])
            elif name.endswith("RY"):
                a = np.array([0, 1.0, 0])
            elif name.endswith("RZ"):
                a = np.array([0, 0, 1.0])
            elif hasattr(jm.extract(), "axis"):
                a = np.asarray(jm.extract().axis, float)
            else:
                return
            M = d.oMi[i]
            w.append(M.rotation @ a / np.linalg.norm(a))
            p.append(M.translation.copy())
        self.w, self.p = w, p
        self.T0 = np.eye(4)
        self.T0[:3, :3], self.T0[:3, 3] = d.oMf[kin.tip].rotation, d.oMf[kin.tip].translation
        par = lambda a, b: abs(abs(w[a] @ w[b]) - 1) < 1e-6  # noqa: E731
        meets = lambda a, b: not par(a, b) and _line_gap(w[a], p[a], w[b], p[b]) < tol  # noqa: E731
        if par(0, 1):
            return
        if par(1, 2) and par(2, 3) and meets(4, 5):
            self.layout = "parallel3"
            self.c = _meet(w[4], p[4], w[5], p[5])
        elif par(1, 2) and meets(3, 4) and meets(4, 5):
            c = _meet(w[3], p[3], w[4], p[4])
            if _line_gap(w[5], p[5], w[5], c) < tol:  # the third axis through the same point
                self.layout = "spherical"
                self.c = c

    # ---- the solutions ----
    def solve(self, pos, R) -> list[np.ndarray]:
        """Every joint vector (angles in (-pi, pi]) that puts the tip at pos with rotation R, checked."""
        if self.layout is None:
            return []
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, pos
        G = T @ np.linalg.inv(self.T0)  # e1 e2 ... e6
        raw = self._parallel3(G) if self.layout == "parallel3" else self._spherical(G)
        out = []
        for q in raw:
            q = (np.asarray(q) + np.pi) % (2 * np.pi) - np.pi
            pf, Rf = self.kin.tip_pose(q)
            if np.linalg.norm(pf - pos) < 1e-6 and np.linalg.norm(Rf - R) < 1e-6:
                if not any(np.allclose(q, o, atol=1e-7) for o in out):
                    out.append(q)
        return out

    def _parallel3(self, G) -> list:
        w, p, c = self.w, self.p, self.c
        n = w[1]
        s = [float(np.sign(w[i] @ n)) for i in (1, 2, 3)]
        wc = G[:3, :3] @ c + G[:3, 3]  # where the 5-6 point must go: e1..e4 move it there (5 and 6 do not)
        out = []
        for t1 in sp4(n, w[0], wc - p[0], n @ (c - p[0])):  # n . R1^T (wc - p1) = n . (c - p1): R1^T turns by -q1
            q1 = -t1
            E1i = np.linalg.inv(_exp(w[0], p[0], q1))
            M = E1i @ G  # e2 ... e6
            Mr = M[:3, :3]
            # the rotations about n (2, 3, 4) keep n: n . R5 w6 = n . Mr w6 gives q5
            for q5 in sp4(n, w[4], w[5], n @ (Mr @ w[5])):
                R5 = _rot(w[4], q5)
                v = R5.T @ n
                if np.linalg.norm(v - (v @ w[5]) * w[5]) < 1e-9:
                    continue  # the wrist straight along n: 4 and 6 turn alike (a singular pose; the numeric solver)
                q6 = sp1(w[5], Mr.T @ n, R5.T @ n)
                E56i = np.linalg.inv(_exp(w[4], p[4], q5) @ _exp(w[5], p[5], q6))
                H = M @ E56i  # e2 e3 e4
                ref = w[0] - (w[0] @ n) * n
                ref = ref / np.linalg.norm(ref) if np.linalg.norm(ref) > 1e-9 else np.cross(n, [1.0, 0, 0])
                ts = sp1(n, ref, H[:3, :3] @ ref)  # s2 q2 + s3 q3 + s4 q4
                y = H[:3, :3] @ p[3] + H[:3, 3]  # a point on axis 4: e4 keeps it, so e2 e3 put it there
                for q3 in sp3(w[2], p[3] - p[2], p[1] - p[2], np.linalg.norm(y - p[1])):
                    x = _rot(w[2], q3) @ (p[3] - p[2]) + p[2]
                    q2 = sp1(w[1], x - p[1], y - p[1])
                    q4 = s[2] * (ts - s[0] * q2 - s[1] * q3)
                    out.append([q1, q2, q3, q4, q5, q6])
        return out

    def _spherical(self, G) -> list:
        w, p, c = self.w, self.p, self.c
        n = w[1]
        wc = G[:3, :3] @ c + G[:3, 3]  # the wrist centre: e1 e2 e3 put it there
        out = []
        for t1 in sp4(n, w[0], wc - p[0], n @ (c - p[0])):  # n . R1^T (wc - p1) = n . (c - p1): R1^T turns by -q1
            q1 = -t1
            E1i = np.linalg.inv(_exp(w[0], p[0], q1))
            y = E1i[:3, :3] @ wc + E1i[:3, 3]
            for q3 in sp3(w[2], c - p[2], p[1] - p[2], np.linalg.norm(y - p[1])):
                x = _rot(w[2], q3) @ (c - p[2]) + p[2]
                q2 = sp1(w[1], x - p[1], y - p[1])
                E = _exp(w[0], p[0], q1) @ _exp(w[1], p[1], q2) @ _exp(w[2], p[2], q3)
                Mr = E[:3, :3].T @ G[:3, :3]  # R4 R5 R6
                for q5 in sp4(w[3], w[4], w[5], w[3] @ (Mr @ w[5])):
                    R5 = _rot(w[4], q5)
                    a = R5 @ w[5]
                    if np.linalg.norm(a - (a @ w[3]) * w[3]) < 1e-9:
                        continue  # 4 and 6 in line: a singular wrist (the numeric solver)
                    q4 = sp1(w[3], a, Mr @ w[5])
                    u = np.cross(w[5], [1.0, 0, 0])
                    u = u if np.linalg.norm(u) > 1e-6 else np.cross(w[5], [0, 1.0, 0])
                    q6 = sp1(w[5], u, (_rot(w[3], q4) @ R5).T @ Mr @ u)
                    out.append([q1, q2, q3, q4, q5, q6])
        return out

    def within(self, q, q0) -> np.ndarray | None:
        """q with each angle moved by whole turns into the joint's range, the nearest to q0; None: out of range."""
        lo, hi = self.kin.lower, self.kin.upper
        q = np.array(q, float)
        for i in range(len(q)):
            cands = [q[i] + 2 * np.pi * k for k in range(-2, 3)]
            cands = [x for x in cands if lo[i] - 1e-9 <= x <= hi[i] + 1e-9]
            if not cands:
                return None
            q[i] = min(cands, key=lambda x: abs(x - q0[i]))
        return q
