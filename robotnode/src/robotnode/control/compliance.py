"""How the teleop controller turns its motion into drive commands: the end-effector's control mode (the `compliance` task, beside the
teleop / hold task; none running: position).

Every mode ends as the joint command the MIT-mode drive takes, per joint (q*, dq*, kp, kd, tau_ff): tau = kp (q* - q) + kd (dq* - dq) + tau_ff.

  position             the planner's q*, dq*, the config's gains, feed-forward torque by inverse dynamics (the default)
  joint                the same reference, your gains and torque: kp_scale / kd_scale (of the config's) or kp / kd lists,
                       tau_ff (N m per joint, added), gravity (the model's gravity torque as feed-forward; off: only tau_ff)
  cartesian_impedance  the end-effector a spring and damper to the pose the planner commands (the teleop target):
                           F = K (x_ref - x) + D (v_ref - v) + wrench          x, v: measured; the reference: the planner's
                           tau_ff = g(q) + J(q)^T F       kp = 0, kd = joint_damping, dq* = 0
                       stiffness K and damping D per axis (x y z rx ry rz: N/m, N m/rad; N s/m, N m s/rad)
  force                the same with the stiffness removed on `axes` (default z): the wrench there is the command (N, N m),
                       the damping turns it into a speed (F / D): along the axis the end-effector moves until it meets something

All the compliant modes ramp in over `ramp` seconds (the gains of the position mode fade out as the torque fades in), cap the force
(`max_force` N, `max_torque` N m: the vector's size) and push away from the joints' limits (a spring over `limit_margin` rad).
The defaults suit a desk arm (reBot): the rotational gains are small because the wrist is light (3 N m/rad and 0.3 N m s/rad; 20 and 3 made the
wrist chatter in MuJoCo with the drive's latency). Damping too high for the inertia behind it, with a delay, is unstable: raise gains with care.
Needs the measured state (Teleop.observe). The wrench and frame of `force`: base or tool.
"""

from __future__ import annotations

import numpy as np

MODES = ("position", "joint", "cartesian_impedance", "force")
AXES = ("x", "y", "z", "rx", "ry", "rz")
DEFAULTS = {
    "kp_scale": 1.0, "kd_scale": 1.0, "kp": None, "kd": None, "tau_ff": None, "gravity": True,
    "stiffness": [300.0, 300.0, 300.0, 3.0, 3.0, 3.0], "damping": [40.0, 40.0, 40.0, 0.3, 0.3, 0.3],
    "wrench": [0.0] * 6, "axes": ["z"], "frame": "base", "joint_damping": 1.0,
    "ramp": 0.5, "max_force": 30.0, "max_torque": 3.0, "limit_margin": 0.1, "limit_stiffness": 30.0,
}


def _vec(v, n, name, lo=None):
    a = np.asarray(v, float)
    if a.shape != (n,) or not np.all(np.isfinite(a)) or (lo is not None and np.any(a < lo)):
        raise ValueError(f"{name}: {n} finite numbers" + (f" of at least {lo}" if lo is not None else ""))
    return a


class Compliance:
    def __init__(self, n_joints: int, laws: dict | None = None):
        """laws: your control laws {name: instance} (controller.compliance, plugins.py): modes beside the built-in ones."""
        self.n = n_joints
        self.laws = dict(laws or {})
        self.mode = "position"
        self.p = dict(DEFAULTS)
        self.t0: float | None = None
        self.info: dict = {}

    @property
    def active(self) -> bool:
        return self.mode != "position"

    def set(self, params: dict, t: float) -> None:
        """A new setting (checked whole before it replaces the old one); a changed mode starts its ramp."""
        mode = params.get("mode", self.mode)
        if mode not in MODES and mode not in self.laws:
            raise ValueError(f"mode {mode!r}: {', '.join([*MODES, *self.laws])}")
        if mode in self.laws:  # your law checks its own settings (the numbers named in its `params`)
            law = self.laws[mode]
            given = {k: v for k, v in params.items() if k in getattr(law, "params", {})}
            if hasattr(law, "set"):
                law.set(given)
            if mode != self.mode:
                self.t0 = t
                if hasattr(law, "reset"):
                    law.reset()
            self.mode, self.info = mode, {}
            return
        p = {**self.p, **{k: v for k, v in params.items() if k in DEFAULTS}}
        n = self.n
        for k in ("kp", "kd", "tau_ff"):
            if p[k] is not None:
                p[k] = _vec(p[k], n, k, 0.0 if k != "tau_ff" else None)
        for k in ("kp_scale", "kd_scale", "joint_damping", "ramp", "max_force", "max_torque", "limit_margin", "limit_stiffness"):
            p[k] = float(p[k])
            if not np.isfinite(p[k]) or p[k] < 0:
                raise ValueError(f"{k}: a number of at least 0")
        p["stiffness"] = _vec(p["stiffness"], 6, "stiffness", 0.0)
        p["damping"] = _vec(p["damping"], 6, "damping", 0.0)
        p["wrench"] = _vec(p["wrench"], 6, "wrench")
        bad = [a for a in p["axes"] if a not in AXES]
        if bad or p["frame"] not in ("base", "tool"):
            raise ValueError(f"axes are {', '.join(AXES)} (got {bad}); frame is base or tool")
        p["axes"], p["gravity"] = list(p["axes"]), bool(p["gravity"])
        if mode in ("cartesian_impedance", "force") and np.any(p["damping"] <= 0):
            raise ValueError("damping must be above 0 on every axis (the arm is otherwise free to run)")
        if mode != self.mode:
            self.t0 = t
        self.mode, self.p = mode, p
        self.info = {}

    guard = None   # set by the teleop controller: guard(q) -> (kd_max, kp_max) per joint, what an explicit drive's step bears (None: no bound)

    def reset(self) -> None:
        self.mode, self.p, self.t0, self.info = "position", dict(DEFAULTS), None, {}
        for law in self.laws.values():
            if hasattr(law, "reset"):
                law.reset()

    def apply(self, cmd: dict, t: float, q, dq, kin, kp0, kd0, tau=None, dt: float = 0.0) -> dict:
        """The command of the position mode (q, dq, tau_ff, kp, kd) turned into this mode's, from the measured q, dq (and tau)."""
        if not self.active:
            return cmd
        p = self.p
        q, dq = np.asarray(q, float), np.asarray(dq, float)
        lam = 1.0 if p["ramp"] <= 0 or self.t0 is None else float(np.clip((t - self.t0) / p["ramp"], 0.0, 1.0))
        if self.mode in self.laws:
            law = self.laws[self.mode]
            out = law.step(t, dt, {"q": q, "dq": dq, "tau": None if tau is None else np.asarray(tau, float)}, dict(cmd), lam)
            for k in ("q", "dq", "kp", "kd", "tau_ff"):
                v = np.asarray(out[k], float)
                if v.shape != (self.n,) or (k in ("q", "dq") and not np.all(np.isfinite(v))):
                    raise ValueError(f"{self.mode}.step: {k} needs {self.n} numbers (q, dq finite)")
            self.info = {"mode": self.mode, **(getattr(law, "info", None) or {})}
            return self._bound(out, q)
        kp0 = np.broadcast_to(np.asarray(kp0, float), (self.n,)).copy()
        kd0 = np.broadcast_to(np.asarray(kd0, float), (self.n,)).copy()
        ff0 = cmd["tau_ff"] if cmd.get("tau_ff") is not None else np.zeros(self.n)
        if self.mode == "joint" and ((p["kp"] is None and not np.all(np.isfinite(kp0))) or (p["kd"] is None and not np.all(np.isfinite(kd0)))):
            raise ValueError("joint mode needs the config's controller.kp and kd (or your own kp and kd for every joint)")
        kp0, kd0 = np.nan_to_num(kp0), np.nan_to_num(kd0)  # (a NaN gain means the runner's: no gain to fade out)
        grav = kin.inverse_dynamics(q, np.zeros(self.n), np.zeros(self.n))
        out = dict(cmd)
        if self.mode == "joint":
            kp = p["kp"] if p["kp"] is not None else kp0 * p["kp_scale"]
            kd = p["kd"] if p["kd"] is not None else kd0 * p["kd_scale"]
            tau = (np.asarray(ff0, float) if p["gravity"] else np.zeros(self.n)) + (p["tau_ff"] if p["tau_ff"] is not None else 0.0)
            out.update(kp=(1 - lam) * kp0 + lam * kp, kd=(1 - lam) * kd0 + lam * kd, tau_ff=(1 - lam) * np.asarray(ff0, float) + lam * tau)
            out = self._bound(out, q)
            self.info = {"mode": "joint", "kp": np.round(out["kp"], 1).tolist(), **self._limited_info()}
            return out
        # Cartesian: the spring and damper on the end-effector (the reference: the planner's command)
        from robotnode.control.kinematics import rotation_error

        x, R = kin.tip_pose(q)
        xr, Rr = kin.tip_pose(cmd["q"])
        J = kin.jacobian(q)
        Jr = kin.jacobian(cmd["q"])
        vr = Jr @ np.asarray(cmd["dq"], float)
        e = np.concatenate([xr - x, rotation_error(Rr, R)])
        K = p["stiffness"].copy()
        if self.mode == "force":
            K[[AXES.index(a) for a in p["axes"]]] = 0.0
        w = p["wrench"].copy()
        if p["frame"] == "tool":  # the wrench given in the tool's axes
            w = np.concatenate([R @ w[:3], R @ w[3:]])
        scale, jd = 1.0, np.full(self.n, p["joint_damping"])
        self._lim = []
        if self.guard is not None:   # an explicit drive: the damping (at the joints, and the tool's through J) must stay below what the step bears
            kdmax, _ = self.guard(q)
            jd = np.minimum(jd, 0.5 * kdmax)   # half of the headroom for the joint damping, half for the tool's damping
            kc = (p["damping"][:, None] * J ** 2).sum(0)   # the joint-space damping the tool's damping comes to, per joint
            scale = float(min(1.0, np.min(0.5 * kdmax / np.maximum(kc, 1e-12))))
            if np.any(jd < p["joint_damping"] - 1e-9) or scale < 0.999:
                self._lim = [f"joint damping to {float(jd.min()):.3g}..{float(jd.max()):.3g}", f"tool damping x{scale:.2f}"]
        F = K * e + scale * p["damping"] * (vr - J @ dq) + (w if self.mode == "force" else 0.0)
        F[:3] = _cap(F[:3], p["max_force"])
        F[3:] = _cap(F[3:], p["max_torque"])
        tau = (grav if p["gravity"] else 0.0) + J.T @ F
        tau = tau + _limits(q, kin.lower, kin.upper, p["limit_margin"], p["limit_stiffness"])
        kd = jd
        out.update(q=cmd["q"], dq=np.zeros(self.n), kp=(1 - lam) * kp0, kd=(1 - lam) * kd0 + lam * kd,
                   tau_ff=(1 - lam) * np.asarray(ff0, float) + lam * tau)
        self.info = {"mode": self.mode, "force": np.round(F, 2).tolist(), "error": np.round(e, 4).tolist(),
                     "ramp": round(lam, 2), **self._limited_info()}
        return out

    _lim: list = []

    def _bound(self, out: dict, q) -> dict:
        """kd and kp of a command held to what the explicit drive's step bears (guard); the joints it cut are kept in info."""
        self._lim = []
        if self.guard is None:
            return out
        kdmax, kpmax = self.guard(np.asarray(q, float))
        kd, kp = np.nan_to_num(np.asarray(out["kd"], float)), np.nan_to_num(np.asarray(out["kp"], float))
        cut = np.where((kd > kdmax * 1.001) | (kp > kpmax * 1.001))[0]
        if len(cut):
            out = dict(out, kd=np.minimum(kd, kdmax), kp=np.minimum(kp, kpmax))
            self._lim = [f"joint {int(i) + 1}" for i in cut]
        return out

    def _limited_info(self) -> dict:
        return {"limited": list(self._lim)} if self._lim else {}


def _cap(v: np.ndarray, limit: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v if n <= limit or n == 0 else v * (limit / n)


def _limits(q, lo, hi, margin, k) -> np.ndarray:
    """A spring away from the joints' limits, over `margin` rad (a compliant mode has no position term to hold them)."""
    lo, hi = np.where(np.isfinite(lo), lo, -np.inf), np.where(np.isfinite(hi), hi, np.inf)
    return k * (np.maximum(lo + margin - q, 0.0) - np.maximum(q - (hi - margin), 0.0))
