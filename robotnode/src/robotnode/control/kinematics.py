"""The robot's kinematics and dynamics for a controller (Pinocchio): the tip's pose, its Jacobian, inverse kinematics,
inverse dynamics. Arrays are in the config's joint order; joints of the URDF not in it are locked at 0.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np


def rpy_matrix(rpy) -> np.ndarray:
    """URDF's roll-pitch-yaw (fixed axes x, y, z) as a rotation matrix."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rotation_error(R_target: np.ndarray, R: np.ndarray) -> np.ndarray:
    """The rotation (axis times angle, world frame) that turns R into R_target."""
    import pinocchio as pin

    return R @ pin.log3(R.T @ R_target)


class Kinematics:
    def __init__(self, urdf: str | Path, joints: list[str], tip: str):
        import pinocchio as pin

        self.pin = pin
        full = pin.buildModelFromUrdf(str(urdf))
        lock = [i for i in range(1, full.njoints) if full.names[i] not in joints]
        missing = [j for j in joints if j not in list(full.names)]
        if missing:
            raise ValueError(f"{urdf}: no joint {', '.join(missing)}")
        self.model = pin.buildReducedModel(full, lock, pin.neutral(full)) if lock else full
        self.data = self.model.createData()
        if self.model.nq != len(joints) or self.model.nv != len(joints):
            raise ValueError(f"{urdf}: {joints}: only revolute and prismatic joints (nq {self.model.nq})")
        order = [self.model.getJointId(j) for j in joints]
        self.idx = np.array([self.model.joints[i].idx_q for i in order])  # config order -> Pinocchio's q
        if not self.model.existFrame(tip):
            raise ValueError(f"{urdf}: no frame '{tip}'")
        self.tip = self.model.getFrameId(tip)
        self.lower = self.model.lowerPositionLimit[self.idx].copy()
        self.upper = self.model.upperPositionLimit[self.idx].copy()
        self.effort = self.model.effortLimit[self.idx].copy()
        self.velocity = self.model.velocityLimit[self.idx].copy()

    def _q(self, q) -> np.ndarray:
        x = np.zeros(self.model.nq)
        x[self.idx] = q
        return x

    def tip_pose(self, q) -> tuple[np.ndarray, np.ndarray]:
        """(position, rotation) of the tip in the base frame."""
        pin = self.pin
        pin.framesForwardKinematics(self.model, self.data, self._q(q))
        M = self.data.oMf[self.tip]
        return M.translation.copy(), M.rotation.copy()

    def jacobian(self, q) -> np.ndarray:
        """6 x n: the tip's linear and angular velocity (base frame axes, at the tip) per joint speed."""
        pin = self.pin
        J = pin.computeFrameJacobian(self.model, self.data, self._q(q), self.tip, pin.LOCAL_WORLD_ALIGNED)
        return np.asarray(J).reshape(6, -1)[:, self.idx]  # (a one-joint arm: Pinocchio gives a flat 6)

    def frame_pose(self, q, frame: str) -> tuple[np.ndarray, np.ndarray]:
        """(position, rotation) of any frame of the model (a link, by its name) in the base frame."""
        pin = self.pin
        if not self.model.existFrame(frame):
            raise ValueError(f"no frame '{frame}'")
        pin.framesForwardKinematics(self.model, self.data, self._q(q))
        M = self.data.oMf[self.model.getFrameId(frame)]
        return M.translation.copy(), M.rotation.copy()

    def frame_jacobian(self, q, frame: str) -> np.ndarray:
        """6 x n like jacobian(), for any frame of the model."""
        pin = self.pin
        if not self.model.existFrame(frame):
            raise ValueError(f"no frame '{frame}'")
        J = pin.computeFrameJacobian(self.model, self.data, self._q(q), self.model.getFrameId(frame), pin.LOCAL_WORLD_ALIGNED)
        return np.asarray(J).reshape(6, -1)[:, self.idx]

    def ik(self, pos, R=None, q0=None, tol: float = 1e-5, iters: int = 200, damping: float = 1e-3):
        """Joint angles that put the tip at `pos` (and rotation R; None: position only), from q0: damped least
        squares, within the joint limits. (q, position error m, rotation error rad), or raises ValueError when it
        does not converge."""
        q = np.array(q0 if q0 is not None else np.zeros(len(self.idx)), float)
        pos = np.asarray(pos, float)
        for _ in range(iters):
            p, Rc = self.tip_pose(q)
            e = np.concatenate([pos - p, rotation_error(R, Rc) if R is not None else np.zeros(3)])
            if np.linalg.norm(e[:3]) < tol and np.linalg.norm(e[3:]) < tol:
                break
            J = self.jacobian(q)
            if R is None:
                J, e = J[:3], e[:3]
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(len(e)), e)
            q = np.clip(q + dq, self.lower, self.upper)
        p, Rc = self.tip_pose(q)
        ep = float(np.linalg.norm(pos - p))
        er = float(np.linalg.norm(rotation_error(R, Rc))) if R is not None else 0.0
        if ep > 1e-3 or er > 1e-2:
            raise ValueError(f"no inverse kinematics to {np.round(pos, 3).tolist()}: {ep * 1e3:.1f} mm, "
                             f"{er:.3f} rad off (out of reach, or a joint limit)")
        return q, ep, er

    def inertia_diag(self, q) -> np.ndarray:
        """The joint-space inertia's diagonal M_ii (kg m^2 at the joint, the links' own, no armature) at q (CRBA)."""
        return np.asarray(np.diag(self.pin.crba(self.model, self.data, self._q(q))))[self.idx].copy()

    def mass_matrix(self, q) -> np.ndarray:
        """The joint-space inertia M(q) (kg m^2, the links' own, no armature), n x n in the config's joint order (CRBA, symmetrised)."""
        M = np.asarray(self.pin.crba(self.model, self.data, self._q(q)))[np.ix_(self.idx, self.idx)]
        return (M + M.T) / 2

    def lightest_inertia(self, q0=None, samples: int = 60, seed: int = 0) -> np.ndarray:
        """The smallest M_ii of each joint over q0 and random poses within the limits: the pose where the joint is lightest (an
        explicit PD must be stable there)."""
        rng = np.random.default_rng(seed)
        lo, hi = np.maximum(self.lower, -3.2), np.minimum(self.upper, 3.2)
        best = np.full(len(self.idx), np.inf) if q0 is None else self.inertia_diag(q0)
        for _ in range(samples):
            best = np.minimum(best, self.inertia_diag(rng.uniform(lo, hi)))
        return best

    def inverse_dynamics(self, q, dq, ddq) -> np.ndarray:
        """The joint torques the motion needs (RNEA: gravity, Coriolis, inertia)."""
        pin = self.pin
        v, a = np.zeros(self.model.nv), np.zeros(self.model.nv)
        v[self.idx], a[self.idx] = dq, ddq
        return np.asarray(pin.rnea(self.model, self.data, self._q(q), v, a))[self.idx]
