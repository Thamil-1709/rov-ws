import numpy as np
import pytest

from rov_motor_sim.motor_sim_node import DEFAULT_DIRECTIONS, DEFAULT_POSITIONS
from rov_motor_sim.thruster_allocation import (
    ThrusterAllocator, build_allocation_matrix, rpm_to_thrust, thrust_to_rpm)

H = slice(0, 4)   # horizontal thrusters
V = slice(4, 6)   # vertical thrusters


@pytest.fixture
def alloc():
    return ThrusterAllocator(
        DEFAULT_POSITIONS, DEFAULT_DIRECTIONS,
        linear_damping=[4.0, 6.0, 5.0, 0.1, 0.1, 0.1],
        quadratic_damping=[18.0, 21.0, 37.0, 1.5, 1.5, 1.5],
        max_rpm=3500.0, k_forward=3.265e-6, k_reverse=2.612e-6)


def test_zero_command_gives_zero_rpm(alloc):
    r = alloc.allocate([0, 0, 0, 0, 0, 0])
    assert np.all(r.rpm == 0.0)
    assert not r.saturated


def test_surge_uses_only_horizontal_thrusters_equally(alloc):
    r = alloc.allocate([0.5, 0, 0, 0, 0, 0])
    assert np.all(r.rpm[H] > 0)
    assert np.allclose(r.rpm[H], r.rpm[0])
    assert np.allclose(r.rpm[V], 0.0)


def test_heave_uses_only_vertical_thrusters(alloc):
    r = alloc.allocate([0, 0, 0.3, 0, 0, 0])
    assert np.allclose(r.rpm[H], 0.0)
    assert np.all(r.rpm[V] > 0)


def test_yaw_produces_pure_torque(alloc):
    r = alloc.allocate([0, 0, 0, 0, 0, 0.5])
    # should be pure yaw, nothing else
    achieved = alloc.B @ r.thrust
    assert np.allclose(achieved[:5], 0.0, atol=1e-9)
    assert achieved[5] > 0


def test_allocation_reproduces_demanded_wrench(alloc):
    v = [0.3, -0.2, 0.1, 0.0, 0.0, 0.2]
    r = alloc.allocate(v)
    assert not r.saturated
    assert np.allclose(alloc.B @ r.thrust, r.wrench, atol=1e-9)


def test_reverse_needs_more_rpm_than_forward(alloc):
    fwd = alloc.allocate([0.4, 0, 0, 0, 0, 0]).rpm[0]
    rev = alloc.allocate([-0.4, 0, 0, 0, 0, 0]).rpm[0]
    assert rev < 0
    assert abs(rev) > fwd  # reverse is weaker so needs more rpm


def test_saturation_scales_uniformly_and_respects_limits(alloc):
    r = alloc.allocate([3.0, 0.5, 0, 0, 0, 0])
    assert r.saturated
    assert np.max(np.abs(r.rpm)) <= alloc.max_rpm + 1e-6
    # same direction, just smaller
    assert np.allclose(r.thrust, r.thrust_raw * r.scale)


def test_thrust_rpm_roundtrip():
    rpm = np.array([-3000.0, -500.0, 0.0, 800.0, 3500.0])
    t = rpm_to_thrust(rpm, 3.265e-6, 2.612e-6)
    assert np.allclose(thrust_to_rpm(t, 3.265e-6, 2.612e-6), rpm)


def test_max_thrust_matches_spec(alloc):
    assert alloc.max_thrust_forward == pytest.approx(40.0, rel=1e-3)


def test_bad_geometry_rejected():
    with pytest.raises(ValueError):
        build_allocation_matrix([0, 0, 0], [0, 0, 0])
    with pytest.raises(ValueError):
        build_allocation_matrix([0, 0, 0, 1, 1, 1], [1, 0, 0])
