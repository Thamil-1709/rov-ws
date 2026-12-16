# Thruster allocation: turns a velocity command into an RPM for each thruster.
# No ROS in here so it can be tested with plain pytest.
#
# Steps:
#   1. velocity -> force needed to hold that speed against drag
#   2. force -> per thruster force using the allocation matrix
#   3. scale everything down if a thruster can't keep up
#   4. force -> rpm with the prop law T = k * rpm * |rpm|

from dataclasses import dataclass

import numpy as np

# order used for every 6-element list in this package
DOF_NAMES = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')


@dataclass
class AllocationResult:
    wrench: np.ndarray      # force/torque we asked for (6,)
    thrust_raw: np.ndarray  # thrust per thruster before limiting
    thrust: np.ndarray      # thrust per thruster after limiting
    rpm: np.ndarray         # target rpm per thruster
    scale: float            # 1.0 if nothing was limited

    @property
    def saturated(self):
        return self.scale < 1.0


def build_allocation_matrix(positions, directions):
    """Build the 6xN matrix B so that wrench = B @ thrusts."""
    pos = np.asarray(positions, dtype=float).reshape(-1, 3)
    dirs = np.asarray(directions, dtype=float).reshape(-1, 3)
    if pos.shape != dirs.shape:
        raise ValueError('positions and directions must have the same number of thrusters')

    lengths = np.linalg.norm(dirs, axis=1, keepdims=True)
    if np.any(lengths < 1e-9):
        raise ValueError('thruster direction vectors must be non-zero')
    dirs = dirs / lengths

    # a thruster away from the centre also makes a torque: r x f
    torques = np.cross(pos, dirs)
    return np.vstack([dirs.T, torques.T])


def thrust_to_rpm(thrust, k_forward, k_reverse):
    thrust = np.asarray(thrust, dtype=float)
    k = np.where(thrust >= 0, k_forward, k_reverse)
    return np.sign(thrust) * np.sqrt(np.abs(thrust) / k)


def rpm_to_thrust(rpm, k_forward, k_reverse):
    rpm = np.asarray(rpm, dtype=float)
    k = np.where(rpm >= 0, k_forward, k_reverse)
    return k * rpm * np.abs(rpm)


class ThrusterAllocator:

    def __init__(self, positions, directions, linear_damping, quadratic_damping,
                 max_rpm, k_forward, k_reverse):
        if max_rpm <= 0 or k_forward <= 0 or k_reverse <= 0:
            raise ValueError('max_rpm, k_forward and k_reverse must be positive')

        self.B = build_allocation_matrix(positions, directions)
        # pinv instead of inv: B isn't invertible here (no thruster can pitch the vehicle)
        self.B_pinv = np.linalg.pinv(self.B)
        self.n = self.B.shape[1]

        self.d_lin = self._check_six(linear_damping, 'linear_damping')
        self.d_quad = self._check_six(quadratic_damping, 'quadratic_damping')

        self.max_rpm = float(max_rpm)
        self.k_forward = float(k_forward)
        self.k_reverse = float(k_reverse)
        self.max_thrust_forward = self.k_forward * self.max_rpm ** 2   # ~40 N with defaults
        self.max_thrust_reverse = self.k_reverse * self.max_rpm ** 2   # ~32 N

    @staticmethod
    def _check_six(values, name):
        arr = np.asarray(values, dtype=float)
        if arr.shape != (6,):
            raise ValueError(f'{name} needs 6 values: {", ".join(DOF_NAMES)}')
        return arr

    def velocity_to_wrench(self, velocity):
        # steady state: thrusters just need to cancel drag
        v = np.asarray(velocity, dtype=float)
        return self.d_lin * v + self.d_quad * v * np.abs(v)

    def allocate(self, velocity):
        """velocity = [vx, vy, vz, wx, wy, wz]"""
        wrench = self.velocity_to_wrench(velocity)
        thrust_raw = self.B_pinv @ wrench
        thrust_raw[np.abs(thrust_raw) < 1e-12] = 0.0   # clean up float noise

        # if any thruster is over its limit, scale ALL of them by the same factor
        # so the robot still goes in the right direction, just slower
        limits = np.where(thrust_raw >= 0, self.max_thrust_forward, self.max_thrust_reverse)
        scale = 1.0
        for f, lim in zip(thrust_raw, limits):
            if abs(f) > lim:
                scale = min(scale, lim / abs(f))

        thrust = thrust_raw * scale
        rpm = thrust_to_rpm(thrust, self.k_forward, self.k_reverse)
        rpm = np.clip(rpm, -self.max_rpm, self.max_rpm)
        return AllocationResult(wrench, thrust_raw, thrust, rpm, scale)
