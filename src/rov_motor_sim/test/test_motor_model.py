import numpy as np
import pytest

from rov_motor_sim.motor_model import MotorBank, MotorParams


def run(motors, target, seconds, dt=0.01):
    history = []
    for _ in range(int(round(seconds / dt))):
        out = motors.step(np.asarray(target, dtype=float), dt)
        history.append((out.copy(), motors.current.copy(), motors.duty.copy()))
    return out, history


def test_pid_reaches_target_both_directions():
    motors = MotorBank(2, MotorParams())
    out, _ = run(motors, [2000.0, -1500.0], 2.0)
    assert np.allclose(out, [2000.0, -1500.0], atol=2.0)


def test_small_overshoot():
    motors = MotorBank(1, MotorParams())
    _, hist = run(motors, [839.0], 1.0)
    peak = max(h[0][0] for h in hist)
    assert peak < 839.0 * 1.05   # under 5%


def test_current_limit_holds():
    p = MotorParams(max_current_a=15.0)
    motors = MotorBank(1, p)
    _, hist = run(motors, [3500.0], 1.0)
    assert max(abs(h[1][0]) for h in hist) <= 15.0 + 1e-9
    # big step is current limited, so it can't get there in one tick
    assert hist[0][0][0] < 1000


def test_duty_stays_in_range_and_is_quantised():
    p = MotorParams(pwm_resolution=200)
    motors = MotorBank(1, p)
    _, hist = run(motors, [3500.0], 0.5)
    for _, _, duty in hist:
        assert -1.0 <= duty[0] <= 1.0
        assert duty[0] * 200 == pytest.approx(round(duty[0] * 200))


def test_reverse_gives_negative_duty():
    motors = MotorBank(1, MotorParams())
    run(motors, [-1500.0], 1.0)
    assert motors.duty[0] < 0


def test_anti_windup_no_big_overshoot_after_limit():
    # very low current limit keeps the loop saturated for a long time,
    # without anti-windup the integrator would blow up and overshoot a lot
    motors = MotorBank(1, MotorParams(max_current_a=5.0))
    _, hist = run(motors, [1500.0], 4.0)
    peak = max(h[0][0] for h in hist)
    assert peak < 1500.0 * 1.05


def test_feedforward_speeds_things_up():
    with_ff = MotorBank(1, MotorParams(ki=0.0))
    without = MotorBank(1, MotorParams(ki=0.0, feedforward=False))
    a, _ = run(with_ff, [1500.0], 1.0)
    b, _ = run(without, [1500.0], 1.0)
    # P only: without feedforward there's a big steady state error
    assert abs(1500 - a[0]) < abs(1500 - b[0])


def test_spins_down_to_zero():
    motors = MotorBank(1, MotorParams())
    run(motors, [3000.0], 1.0)
    out, _ = run(motors, [0.0], 2.0)
    assert out[0] == 0.0
    assert motors.duty[0] == 0.0


def test_deadband_zeroes_small_targets():
    motors = MotorBank(2, MotorParams(min_rpm=300.0))
    out, _ = run(motors, [200.0, -250.0], 1.0)
    assert np.all(out == 0.0)


def test_target_capped_at_max_rpm():
    motors = MotorBank(1, MotorParams(max_rpm=3000.0))
    out, _ = run(motors, [9000.0], 3.0)
    assert out[0] == pytest.approx(3000.0, abs=5.0)


def test_noise_is_on_measurement_only():
    motors = MotorBank(1, MotorParams(noise_std_rpm=50.0), seed=1)
    measured, _ = run(motors, [2000.0], 2.0)
    assert measured[0] != motors.rpm[0]
    assert motors.rpm[0] == pytest.approx(2000.0, abs=60.0)


def test_stopped_motor_reads_zero_even_with_noise():
    motors = MotorBank(3, MotorParams(noise_std_rpm=50.0), seed=2)
    assert np.all(motors.step(np.zeros(3), 0.01) == 0.0)


def test_zero_dt_does_nothing():
    motors = MotorBank(1, MotorParams())
    motors.step(np.array([1000.0]), 0.0)
    assert motors.rpm[0] == 0.0
