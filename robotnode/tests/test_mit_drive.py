"""The MIT-mode drive (robotnode.actuator.MITDrive): equal to pd_dc_motor when ideal, and each of its non-idealities on its own."""
import numpy as np
import pytest

from robotnode.actuator import ActuatorSpec, DCMotorPD, actuator_arrays, make_motor, quantise

J = ["a", "b"]


def arrays(**kw):
    spec = ActuatorSpec(kind="mit", kp=50.0, kd=2.0, effort_limit=10.0, **kw)
    return actuator_arrays(spec, J, np.full(2, 10.0), np.full(2, 20.0), None)


def run(motor, n=6, q_target=0.3):
    q, dq = np.zeros(2), np.zeros(2)
    return [motor(np.full(2, q_target), q, dq, dq_target=np.zeros(2), tau_ff=np.array([0.5, 0.0]),
                  kp=np.full(2, 50.0), kd=np.full(2, 2.0))[2] for _ in range(n)]


def test_ideal_mit_equals_pd_dc_motor_without_quantisation():
    a = arrays(mit_bits={"p": 0, "v": 0, "kp": 0, "kd": 0, "t": 0})
    ref = make_motor({**a, "kind": "pd_dc_motor"}, np.zeros(2), 0.001)
    assert isinstance(ref, DCMotorPD)
    for x, y in zip(run(make_motor(a, np.zeros(2), 0.001)), run(ref)):
        assert np.allclose(x, y)


def test_quantisation_steps_and_range():
    x = quantise(np.array([0.1234, 99.0, -99.0]), -12.5, 12.5, 16)
    assert x[1] == 12.5 and x[2] == -12.5
    assert abs(x[0] - 0.1234) <= 25.0 / 65535 / 2 + 1e-12
    q8 = quantise(np.linspace(0, 5, 200), 0.0, 5.0, 4)
    assert len(np.unique(q8)) <= 16


def test_command_is_clipped_to_the_drive_range():
    a = arrays(mit_ranges={"kp": 20.0})  # the drive cannot take a kp above 20
    t = run(make_motor(a, np.zeros(2), 0.001), 1)[0]
    assert t[0] == pytest.approx(20.0 * 0.3 + 0.5, abs=0.05)


def test_command_latency_and_torque_delay_add():
    a = arrays(cmd_delay_steps=2, mit_bits={k: 0 for k in ("p", "v", "kp", "kd", "t")})
    m = make_motor(a, np.zeros(2), 0.001)
    q, dq = np.zeros(2), np.zeros(2)
    out = []
    for k in range(5):
        tgt = 0.3 if k >= 1 else 0.0  # the target jumps at step 1: it takes effect at step 3
        out.append(m(np.full(2, tgt), q, dq, kp=np.full(2, 20.0), kd=np.zeros(2), tau_ff=np.zeros(2))[2][0])
    assert out[:3] == [0.0, 0.0, 0.0] and out[3] == pytest.approx(6.0)


def test_loop_rate_holds_the_torque():
    a = arrays(loop_steps=4, mit_bits={k: 0 for k in ("p", "v", "kp", "kd", "t")})
    m = make_motor(a, np.zeros(2), 0.001)
    q, dq = np.zeros(2), np.zeros(2)
    t = []
    for k in range(8):
        q = np.full(2, 0.01 * k)  # the joint moves; the drive only looks every 4th step
        t.append(m(np.full(2, 0.3), q, dq, kp=np.full(2, 20.0), kd=np.zeros(2), tau_ff=np.zeros(2))[2][0])
    assert t[0] == t[1] == t[2] == t[3] and t[4] == t[7] and t[4] < t[0]


def test_current_loop_lags_a_step():
    a = arrays(current_tau=0.01, mit_bits={k: 0 for k in ("p", "v", "kp", "kd", "t")})
    m = make_motor(a, np.zeros(2), 0.001)
    q, dq = np.zeros(2), np.zeros(2)
    kw = dict(kp=np.full(2, 20.0), kd=np.zeros(2), tau_ff=np.zeros(2))
    first = m(np.zeros(2), q, dq, **kw)[2][0]
    nxt = [m(np.full(2, 0.3), q, dq, **kw)[2][0] for _ in range(60)]
    assert first == 0.0 and 0 < nxt[0] < 0.2 * 6.0 and nxt[-1] > 0.95 * 6.0  # 6 N m: the new steady torque; tau_i = 10 ms


def test_mit_kind_rejects_unknown_channel_and_implicit_rejects_mit_settings():
    with pytest.raises(ValueError):
        arrays(mit_ranges={"x": 1.0})
    with pytest.raises(ValueError):
        actuator_arrays(ActuatorSpec(kind="implicit", loop_steps=2), J, np.ones(2), np.ones(2), None)
