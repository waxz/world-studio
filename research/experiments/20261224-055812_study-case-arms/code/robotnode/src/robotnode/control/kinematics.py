"""The robot's kinematics and dynamics for a controller (Pinocchio): the tip's pose, its Jacobian, inverse kinematics,
inverse dynamics. Arrays are in the config's joint order; joints of the URDF not in it are locked at 0, but a follower (<mimic>) of a
joint in it moves with its leader (a linkage's crank and rod), and the joints' springs count in inverse_dynamics (robotnode/mechanism.py).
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


def _with_followers(pin, urdf, joints, led):
    """Pinocchio's model with the followers as mimic joints; every other joint that is not driven made fixed (at 0)."""
    import xml.etree.ElementTree as ET

    root = ET.parse(urdf).getroot()
    for j in root.findall("joint"):
        if j.find("child") is not None and j.get("name") not in joints and j.get("name") not in led:
            j.set("type", "fixed")
            for e in j.findall("mimic"):
                j.remove(e)
    try:
        return pin.buildModelFromXML(ET.tostring(root, encoding="unicode"), True)
    except ValueError as e:
        if "mimic" in str(e):
            raise ValueError(f"{urdf}: {e}. Pinocchio reads a branch's joints in alphabetical order and needs a leader before its "
                             f"follower: begin the followers' joint names ({', '.join(led)}) with their leaders' names") from None
        raise


SLOW = (0.1, 0.5)   # m/s, rad/s: a slow jog of the tool, what singularity() asks for


class Kinematics:
    def __init__(self, urdf: str | Path, joints: list[str], tip: str):
        import pinocchio as pin

        self.pin = pin
        from robotnode.mechanism import read

        self.mech = read(urdf)
        self.spring_k, self.spring_q0 = self.mech.spring_arrays(joints)
        self._bal_data = None   # the balancers' own Pinocchio data: self.data stays what the last call left
        led = self.mech.led(joints)
        full = _with_followers(pin, urdf, joints, led) if led else pin.buildModelFromUrdf(str(urdf))
        lock = [] if led else [i for i in range(1, full.njoints) if full.names[i] not in joints]
        missing = [j for j in joints if j not in list(full.names)]
        if missing:
            raise ValueError(f"{urdf}: no joint {', '.join(missing)}")
        self.model = pin.buildReducedModel(full, lock, pin.neutral(full)) if lock else full
        self.data = self.model.createData()
        if self.model.nq != len(joints) or self.model.nv != len(joints):
            raise ValueError(f"{urdf}: {joints}: only revolute and prismatic joints (nq {self.model.nq})")
        order = [self.model.getJointId(j) for j in joints]
        self.order = order
        self.idx = np.array([self.model.joints[i].idx_q for i in order])  # config order -> Pinocchio's q
        if not self.model.existFrame(tip):
            raise ValueError(f"{urdf}: no frame '{tip}'")
        self.tip = self.model.getFrameId(tip)
        self.lower = self.model.lowerPositionLimit[self.idx].copy()
        self.upper = self.model.upperPositionLimit[self.idx].copy()
        self.effort = self.model.effortLimit[self.idx].copy()
        self.velocity = self.model.velocityLimit[self.idx].copy()
        # the farthest the tip can be from the first joint's origin (the links' lengths end to end): a target beyond it
        # is out of reach without a search (ik). None where it cannot be said (a prismatic joint, a moving first joint)
        m, chain, j = self.model, [], self.model.frames[self.tip].parentJoint
        while j > 0:
            chain.append(j)
            j = m.parents[j]
        revolute = all(m.joints[i].shortname().startswith(("JointModelR", "JointModelRev")) for i in chain)
        if chain and revolute and m.parents[chain[-1]] == 0:
            self.reach_origin = m.jointPlacements[chain[-1]].translation.copy()
            self.reach = float(sum(np.linalg.norm(m.jointPlacements[i].translation) for i in chain[:-1])
                               + np.linalg.norm(m.frames[self.tip].placement.translation))
        else:
            self.reach_origin, self.reach = None, None
        self.ik_method = "auto"  # ik(): auto | closed | numeric (the controller's controller.ik)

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

    def singularity(self, q) -> dict | None:
        """How near q is to a singular pose, where the tool cannot move along or turn about some direction however the joints move. `speed`: how fast
        a joint must turn (rad/s) to move the tool at SLOW (0.1 m/s, 0.5 rad/s) in its worst direction; it grows without limit at the singular
        pose. `axis` (base frame) with `turn`: that direction, a rotation or a line; `joints`: those whose motions cancel at the tool. None: one joint."""
        n = len(self.idx)
        if n < 2:
            return None
        U, s, Vt = np.linalg.svd(self.jacobian(q) / np.repeat(SLOW, 3)[:, None])
        k = min(6, n) - 1
        u, v = U[:, k], np.abs(Vt[k])
        turn = bool(np.linalg.norm(u[3:]) > np.linalg.norm(u[:3]))
        a = u[3:] if turn else u[:3]
        a = a / np.linalg.norm(a)
        a = a * np.sign(a[np.argmax(np.abs(a))])
        return {"speed": float(v.max() / max(s[k], 1e-9)), "turn": turn, "axis": a, "joints": [int(i) for i in np.where(v > 0.35 * v.max())[0]]}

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

    def _solve(self, pos, R, q, tol: float, iters: int, damping: float):
        """One damped least-squares run from q (Levenberg-Marquardt: the damping eases where a step does not help),
        each step at most 0.2 rad a joint, kept within the joint limits; the rotation weighed as 0.2 m per rad so a
        metre and a radian count alike at the arm's scale. (q, position error m, rotation error rad)."""
        W = 0.2
        lam = damping

        def err(q):
            p, Rc = self.tip_pose(q)
            return np.concatenate([pos - p, W * rotation_error(R, Rc) if R is not None else np.zeros(3)])

        e = err(q)
        for _ in range(iters):
            if np.linalg.norm(e[:3]) < tol and np.linalg.norm(e[3:]) < W * tol:
                break
            J = self.jacobian(q).copy()
            J[3:] *= W
            if R is None:
                J, ee = J[:3], e[:3]
            else:
                ee = e
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(len(ee)), ee)
            big = np.max(np.abs(dq))
            if big > 0.2:
                dq *= 0.2 / big
            q1 = np.clip(q + dq, self.lower, self.upper)
            e1 = err(q1)
            if np.linalg.norm(e1) < np.linalg.norm(e):
                q, e, lam = q1, e1, max(lam * 0.5, 1e-6)
            else:
                lam = min(lam * 4.0, 1e2)
                if lam >= 1e2:
                    break
        return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]) / W)

    @property
    def closed(self):
        """The closed-form solver for this arm (control/ik_closed.py; its layout None: the arm has neither layout)."""
        if not hasattr(self, "_closed"):
            from robotnode.control.ik_closed import ClosedIK

            self._closed = ClosedIK(self)
        return self._closed

    def ik(self, pos, R=None, q0=None, tol: float = 1e-5, iters: int = 200, damping: float = 1e-3, restarts: int = 20,
           method: str | None = None):
        """Joint angles that put the tip at `pos` (and rotation R; None: position only), the solution nearest q0.
        method (None: self.ik_method, "auto"): closed: every closed-form solution (control/ik_closed.py: the arm's
        layout, a full pose) within the joint ranges, the nearest to q0; numeric: the damped least squares below;
        auto: closed where it applies, numeric where not (a position alone, an arm of another layout, a singular
        wrist the closed form leaves out). (q, position error m, rotation error rad), or raises ValueError."""
        method = method or self.ik_method
        q0 = np.array(q0 if q0 is not None else np.zeros(len(self.idx)), float)
        if method != "numeric" and R is not None and self.closed.layout is not None:
            sols = [x for x in (self.closed.within(s, q0) for s in self.closed.solve(np.asarray(pos, float), R)) if x is not None]
            if sols:
                q = min(sols, key=lambda x: float(np.sum((x - q0) ** 2)))
                p, Rc = self.tip_pose(q)
                return q, float(np.linalg.norm(np.asarray(pos, float) - p)), float(np.linalg.norm(rotation_error(R, Rc)))
            if method == "closed":
                raise ValueError(f"no inverse kinematics to {np.round(np.asarray(pos, float), 3).tolist()}: no closed-form "
                                 f"solution within the joint ranges (out of reach, or a joint limit)")
        elif method == "closed":
            raise ValueError("closed-form inverse kinematics: " + ("a full pose needed (an orientation)" if R is None else
                             "the arm has neither closed-form layout (control/ik_closed.py)"))
        return self.ik_numeric(pos, R, q0, tol, iters, damping, restarts)

    def ik_numeric(self, pos, R=None, q0=None, tol: float = 1e-5, iters: int = 200, damping: float = 1e-3, restarts: int = 20):
        """Joint angles that put the tip at `pos` (and rotation R; None: position only), from q0: damped least
        squares, within the joint limits. A run that sticks (a joint limit, a singular pose) starts again from other
        seeds (the middle of the ranges, then random ones, the same each call), at most `restarts` times; of the
        solutions found the one nearest q0 is kept, so a reachable target is found and the arm does not change its
        configuration when it need not. (q, position error m, rotation error rad), or raises ValueError when none
        converges."""
        q0 = np.array(q0 if q0 is not None else np.zeros(len(self.idx)), float)
        pos = np.asarray(pos, float)
        ok = lambda ep, er: ep <= 1e-4 and er <= 1e-3  # noqa: E731  (0.1 mm, 0.06 deg: a pose, not near one; as the closed form)
        best = self._solve(pos, R, q0, tol, iters, damping)
        if ok(*best[1:]) and (best[1] > tol or best[2] > tol):
            best = self._solve(pos, R, best[0], tol, iters, 1e-6)  # close: polished to tol
        beyond = self.reach is not None and np.linalg.norm(pos - self.reach_origin) > self.reach * 1.001
        if ok(*best[1:]) or restarts <= 0 or beyond:
            q, ep, er = best
        else:
            lo = np.where(np.isfinite(self.lower), self.lower, -np.pi)
            hi = np.where(np.isfinite(self.upper), self.upper, np.pi)
            rng = np.random.default_rng(0)
            seeds = [(lo + hi) / 2] + [rng.uniform(lo, hi) for _ in range(restarts - 1)]
            found = []
            for s in seeds:
                r = self._solve(pos, R, s, tol, min(iters, 60), damping)  # a restart: short (a stuck run stops early)
                if ok(*r[1:]):
                    found.append(self._solve(pos, R, r[0], tol, iters, 1e-6))  # then polished to tol
                    if len(found) >= 3:
                        break
                elif r[1] + 0.2 * r[2] < best[1] + 0.2 * best[2]:
                    best = r
            q, ep, er = min(found, key=lambda r: float(np.sum((r[0] - q0) ** 2))) if found else best
        if not ok(ep, er):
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
        """The joint torques the motion needs from the motors (RNEA: gravity, Coriolis, inertia; less what the joints' springs give)."""
        pin = self.pin
        v, a = np.zeros(self.model.nv), np.zeros(self.model.nv)
        v[self.idx], a[self.idx] = dq, ddq
        tau = np.asarray(pin.rnea(self.model, self.data, self._q(q), v, a)).reshape(-1)[self.idx]
        return tau - self.spring_torque(q) if self.mech.balancers or self.spring_k.any() else tau

    def spring_torque(self, q) -> np.ndarray:
        """What the URDF's springs give at the joints, N m: joint springs -k (q - q0), balancers -pull x ds/dq."""
        tau = -self.spring_k * (np.asarray(q, float) - self.spring_q0)
        for *_, pull, ds in self.balancers(q):
            tau = tau - pull * ds[self.idx]
        return tau

    def spring_loads(self, q) -> list[dict]:
        """What each balancer gives at q: its ends a, b (m, base frame), length, pull (N), its torque on every joint (N m) and the joint it helps most."""
        out = []
        for spec, (a, b, s, pull, ds) in zip(self.mech.balancers, self.balancers(q)):
            tau = -pull * np.asarray(ds)[self.idx]
            k = int(np.argmax(np.abs(tau)))
            out.append({"name": spec["name"], "a": np.asarray(a), "b": np.asarray(b), "length": float(s), "pull": float(pull), "taus": tau,
                        "joint": k, "tau": float(tau[k])})
        return out

    def spring_lever(self, q, name: str, joint: int) -> float:
        """The balancer's torque on this joint (N m) per newton of its pull, at q."""
        i = next(k for k, b in enumerate(self.mech.balancers) if b["name"] == name)
        return -float(np.asarray(self.balancers(q)[i][4])[self.idx][joint])

    def pull_max(self, samples: int = 300) -> list[float]:
        """The most each balancer pulls over the joints' ranges (N; a random sweep)."""
        if not self.mech.balancers:
            return []
        lo, hi = np.maximum(self.lower, -np.pi), np.minimum(self.upper, np.pi)
        Q = np.random.default_rng(0).uniform(lo, hi, (samples, len(lo)))
        return np.max([[x[3] for x in self.balancers(q)] for q in Q], axis=0).tolist()

    def balancers(self, q) -> list:
        """mechanism.balancer_state of each balancer at q."""
        if not self.mech.balancers:
            return []
        from robotnode.mechanism import balancer_state

        if self._bal_data is None:
            self._bal_data = self.model.createData()
        return balancer_state(self.pin, self.model, self._bal_data, self.mech.balancers, self._q(q))
