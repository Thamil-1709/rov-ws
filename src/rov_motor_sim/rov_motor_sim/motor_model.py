# Thruster motor + ESC firmware model. No ROS in here.
#
# What the "firmware" does every control tick (1 kHz by default):
#   1. read the speed sensor (noisy)
#   2. PID on rpm error -> PWM duty cycle (-1..1, negative = reverse)
#      - feedforward: duty needed to beat back-EMF at the target speed
#      - duty is clamped so the motor current stays under max_current_a
#      - integrator only runs when duty isn't clamped (anti-windup)
#      - duty is rounded to the PWM timer resolution
#   3. motor physics for that tick:
#      voltage = duty * battery_v
#      current = (voltage - back_emf) / R
#      torque  = Kt * current - prop drag (k * rpm * |rpm|)
#      inertia turns torque into acceleration
#
# Targets under min_rpm become 0 (ESC deadband) and the target is capped at max_rpm.

from dataclasses import dataclass

import numpy as np

RPM_TO_RAD_S = 2 * np.pi / 60


@dataclass
class MotorParams:
    # PID speed loop
    kp: float = 0.0003           # duty per rpm of error
    ki: float = 0.003            # duty per (rpm * s)
    kd: float = 0.0              # on measurement, off by default (noisy sensor)
    feedforward: bool = True
    control_rate_hz: float = 1000.0
    pwm_resolution: int = 1000   # timer counts for 100% duty

    # electrical (roughly a 4S battery + small ROV thruster)
    battery_v: float = 16.0
    kv_rpm_per_v: float = 300.0
    resistance_ohm: float = 0.08
    max_current_a: float = 25.0

    # mechanical
    inertia_kgm2: float = 1e-3        # rotor + prop + entrained water
    prop_torque_coeff: float = 4.2e-8  # Nm per rpm^2, ~16 A at 3500 rpm

    # limits / sensor
    max_rpm: float = 3500.0
    min_rpm: float = 300.0
    noise_std_rpm: float = 0.0


class MotorBank:
    """All thrusters, each with its own PID, stepped together with numpy."""

    def __init__(self, n, params, seed=None):
        if params.control_rate_hz <= 0 or params.inertia_kgm2 <= 0 or params.resistance_ohm <= 0:
            raise ValueError('control_rate_hz, inertia_kgm2 and resistance_ohm must be positive')
        if params.kv_rpm_per_v <= 0 or params.battery_v <= 0 or params.pwm_resolution < 1:
            raise ValueError('bad motor params')
        self.n = n
        self.p = params
        # torque constant from Kv (SI units): Kt = 60 / (2*pi*Kv)
        self.kt = 60.0 / (2 * np.pi * params.kv_rpm_per_v)
        self._rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        self.rpm = np.zeros(self.n)        # real shaft speed
        self.angle_rad = np.zeros(self.n)  # for JointState.position
        self.duty = np.zeros(self.n)       # last PWM duty, -1..1
        self.current = np.zeros(self.n)    # last motor current [A]
        self.integral = np.zeros(self.n)
        self.prev_meas = np.zeros(self.n)

    def apply_deadband(self, target_rpm):
        target = np.clip(np.asarray(target_rpm, dtype=float), -self.p.max_rpm, self.p.max_rpm)
        target[np.abs(target) < self.p.min_rpm] = 0.0
        return target

    def step(self, target_rpm, dt):
        """Run the firmware + physics for dt seconds, return the measured rpm."""
        if dt <= 0:
            return self.measured()

        target = self.apply_deadband(target_rpm)
        # split dt into control ticks, e.g. 10 ms -> 10 ticks at 1 kHz
        ticks = max(1, int(round(dt * self.p.control_rate_hz)))
        h = dt / ticks
        for _ in range(ticks):
            meas = self.measured()
            self.duty = self._pid(target, meas, h)
            self._physics(target, h)
        return self.measured()

    def _pid(self, target, meas, h):
        p = self.p
        error = target - meas

        ff = target / (p.kv_rpm_per_v * p.battery_v) if p.feedforward else 0.0
        d_meas = (meas - self.prev_meas) / h
        self.prev_meas = meas

        duty = ff + p.kp * error + p.ki * self.integral - p.kd * d_meas

        # current limit: work out the duty range that keeps |I| <= max_current
        back_emf = meas / p.kv_rpm_per_v
        hi = np.minimum(1.0, (back_emf + p.max_current_a * p.resistance_ohm) / p.battery_v)
        lo = np.maximum(-1.0, (back_emf - p.max_current_a * p.resistance_ohm) / p.battery_v)
        clamped = np.clip(duty, lo, hi)

        # anti-windup: don't integrate while we're stuck at a limit
        free = clamped == duty
        self.integral[free] += error[free] * h

        # motor stopped and told to stay stopped -> clear leftovers
        idle = (target == 0) & (self.rpm == 0)
        self.integral[idle] = 0.0
        clamped[idle] = 0.0

        # PWM timer can only do whole counts
        return np.round(clamped * p.pwm_resolution) / p.pwm_resolution

    def _physics(self, target, h):
        p = self.p
        back_emf = self.rpm / p.kv_rpm_per_v
        self.current = (self.duty * p.battery_v - back_emf) / p.resistance_ohm
        # hardware limit too, in case the sensor noise fooled the PID
        self.current = np.clip(self.current, -p.max_current_a, p.max_current_a)

        torque = self.kt * self.current - p.prop_torque_coeff * self.rpm * np.abs(self.rpm)
        accel_rpm_s = torque / p.inertia_kgm2 / RPM_TO_RAD_S

        new_rpm = self.rpm + accel_rpm_s * h
        # the PID creeps towards 0 forever otherwise, a real shaft just stops
        new_rpm[(target == 0) & (np.abs(new_rpm) < 1.0)] = 0.0

        rad_per_s = (self.rpm + new_rpm) / 2 * RPM_TO_RAD_S
        self.angle_rad = (self.angle_rad + rad_per_s * h + np.pi) % (2 * np.pi) - np.pi
        self.rpm = new_rpm

    def measured(self):
        reading = self.rpm.copy()
        if self.p.noise_std_rpm > 0:
            # stopped motor reads exactly 0
            moving = reading != 0
            reading[moving] += self._rng.normal(0, self.p.noise_std_rpm, moving.sum())
        return reading
