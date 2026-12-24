"""Where the arm really is, from the simulator's joint angles: the errors of the real hardware that move the tool without changing the
forces, so they need no place in the simulator's step (robotnode.actuator's ActuatorSpec: backlash, microstep_error).

  backlash         rad at the joint: the gearing's play. The link rests half the play off the motor, on the side the drive's torque
                   pushes it to (holding a load up, tau > 0: the link sits on the low side), and keeps that side while the torque is
                   small (under BACKLASH_DEADBAND of the drive's peak). The side is the arm's history (the way it was last driven,
                   friction keeps it there after), so observe() follows the torque at the control rate as the arm moves
                   (Runner.watchers), outside the physics. The drives' encoders sit before the gearing (or a stepper has none), so
                   the controller does not see it: it shows where the arm is measured (the benchmark's true angles).
  microstep_error  kind stepper: the rotor off its microstep by microstep_error x a full step x sin(4 x the electrical angle)
                   (the motor's torque curve is not a pure sine: its 4th harmonic; nil at the full steps).

The play's crossing (the clunk, an oscillation under impedance) is not modelled: a study of that needs the play in the physics
(MuJoCo's two-joint backlash, modeling.html's tips).
"""
from __future__ import annotations

import numpy as np

BACKLASH_DEADBAND = 0.02  # of the drive's peak torque: under it the link keeps the side of the play it was on


class GeometryErrors:
    """apply(state) -> state: (t, q, dq, tau) with q where the links really are. From actuator_arrays' output."""

    def __init__(self, a: dict):
        n = len(np.atleast_1d(a["effort_limit"]))
        self.backlash = np.asarray(a.get("backlash", np.zeros(n)), float)
        self.effort = np.abs(np.asarray(a["effort_limit"], float))
        full = np.asarray(a.get("full_step", np.zeros(n)), float)
        self.err = float(a.get("microstep_error", 0.0)) * full
        self.elec = 4.0 * float(a.get("poles", 50.0)) * np.asarray(a.get("ratio", np.ones(n)), float)
        self.side = np.zeros(n)

    @property
    def active(self) -> bool:
        return bool(self.backlash.any() or self.err.any())

    def reset(self) -> None:
        self.side[:] = 0.0

    def observe(self, t, q, dq, tau) -> None:
        """The drive's torque now (the true state, at the control rate): the side of the play each link is pushed to."""
        tau = np.asarray(tau, float)
        band = BACKLASH_DEADBAND * self.effort
        self.side = np.where(tau > band, -1.0, np.where(tau < -band, 1.0, self.side))

    def offset(self, q, tau=None) -> np.ndarray:
        """The links' angle minus the simulator's, rad per joint (the play's side as last observed; tau given: observed first)."""
        q = np.asarray(q, float)
        if tau is not None:
            self.observe(None, q, None, tau)
        out = np.zeros_like(q)
        if self.err.any():
            out += self.err * np.sin(self.elec * q)
        if self.backlash.any():
            out += 0.5 * self.backlash * self.side
        return out

    def apply(self, state):
        t, q, dq, tau = state
        return t, np.asarray(q, float) + self.offset(q), dq, tau


def describe(a: dict) -> str:
    """The geometry errors in words ("" when there are none)."""
    parts = []
    b = np.asarray(a.get("backlash", 0.0), float)
    if b.any():
        arcmin = np.degrees(b) * 60
        parts.append(f"backlash {arcmin.max():.2g} arcmin" if np.ptp(arcmin) < 1e-9 else
                     f"backlash {', '.join(f'{x:.2g}' for x in arcmin)} arcmin")
    if a.get("microstep_error"):
        parts.append(f"microstep error {a['microstep_error']:g} of a step")
    return ", ".join(parts)
