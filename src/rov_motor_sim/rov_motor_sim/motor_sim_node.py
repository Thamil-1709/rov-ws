# motor_sim node
#
# sub:  cmd_vel (Twist)
# pub:  motor/target_rpm, motor/rpm, motor/thrust  (Float32MultiArray)
#       motor/duty (Float32MultiArray, PWM duty in %, negative = reverse)
#       motor/current (Float32MultiArray, amps)
#       motor/joint_states (JointState: vel in rad/s, effort = thrust in N)
#       motor/saturated (Bool)
#
# cmd_vel just updates the target. A timer runs the motor model and publishes.
# Inside the motor model each thruster has its own PID running at
# control_rate_hz (faster than we publish), like the loop on a real ESC.
# If cmd_vel stops for cmd_timeout_s the target goes to 0.

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension

from rov_motor_sim.motor_model import MotorBank, MotorParams
from rov_motor_sim.thruster_allocation import ThrusterAllocator, rpm_to_thrust

RPM_TO_RAD_S = 2 * math.pi / 60

# 6 thruster layout, x forward / y left / z up.
# 4 horizontal ones at 45 deg in the corners + 2 vertical ones on the sides.
DEFAULT_NAMES = ['thruster_fr', 'thruster_fl', 'thruster_rr', 'thruster_rl',
                 'thruster_vl', 'thruster_vr']
DEFAULT_POSITIONS = [0.156, -0.111, 0.0,
                     0.156, 0.111, 0.0,
                     -0.156, -0.111, 0.0,
                     -0.156, 0.111, 0.0,
                     0.0, 0.218, 0.0,
                     0.0, -0.218, 0.0]
DEFAULT_DIRECTIONS = [0.7071, 0.7071, 0.0,
                      0.7071, -0.7071, 0.0,
                      0.7071, -0.7071, 0.0,
                      0.7071, 0.7071, 0.0,
                      0.0, 0.0, 1.0,
                      0.0, 0.0, 1.0]


def to_array_msg(values):
    msg = Float32MultiArray()
    msg.layout.dim = [MultiArrayDimension(label='thruster', size=len(values), stride=len(values))]
    msg.data = [float(v) for v in values]
    return msg


class MotorSimNode(Node):

    def __init__(self, **kwargs):
        super().__init__('motor_sim', **kwargs)

        # defaults, config/thrusters.yaml overrides these
        self.declare_parameter('update_rate_hz', 100.0)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('thruster_names', DEFAULT_NAMES)
        self.declare_parameter('thruster_positions', DEFAULT_POSITIONS)
        self.declare_parameter('thruster_directions', DEFAULT_DIRECTIONS)
        self.declare_parameter('linear_damping', [4.0, 6.0, 5.0, 0.1, 0.1, 0.1])
        self.declare_parameter('quadratic_damping', [18.0, 21.0, 37.0, 1.5, 1.5, 1.5])
        self.declare_parameter('max_rpm', 3500.0)
        self.declare_parameter('thrust_coeff_forward', 3.265e-6)  # ~40 N at 3500 rpm
        self.declare_parameter('thrust_coeff_reverse', 2.612e-6)  # props are weaker backwards
        self.declare_parameter('motor_min_rpm', 300.0)
        # ESC firmware
        self.declare_parameter('pid_kp', 0.0003)
        self.declare_parameter('pid_ki', 0.003)
        self.declare_parameter('pid_kd', 0.0)
        self.declare_parameter('pid_feedforward', True)
        self.declare_parameter('control_rate_hz', 1000.0)
        self.declare_parameter('pwm_resolution', 1000)
        # motor electrical / mechanical
        self.declare_parameter('battery_voltage', 16.0)
        self.declare_parameter('motor_kv', 300.0)
        self.declare_parameter('motor_resistance', 0.08)
        self.declare_parameter('motor_max_current', 25.0)
        self.declare_parameter('rotor_inertia', 1e-3)
        self.declare_parameter('prop_torque_coeff', 4.2e-8)
        self.declare_parameter('rpm_noise_std', 5.0)
        self.declare_parameter('random_seed', -1)

        def param(name):
            return self.get_parameter(name).value

        self.names = list(param('thruster_names'))
        self.allocator = ThrusterAllocator(
            positions=param('thruster_positions'),
            directions=param('thruster_directions'),
            linear_damping=param('linear_damping'),
            quadratic_damping=param('quadratic_damping'),
            max_rpm=param('max_rpm'),
            k_forward=param('thrust_coeff_forward'),
            k_reverse=param('thrust_coeff_reverse'),
        )
        if len(self.names) != self.allocator.n:
            raise ValueError(f'got {len(self.names)} names for {self.allocator.n} thrusters')

        motor_params = MotorParams(
            kp=param('pid_kp'),
            ki=param('pid_ki'),
            kd=param('pid_kd'),
            feedforward=param('pid_feedforward'),
            control_rate_hz=param('control_rate_hz'),
            pwm_resolution=param('pwm_resolution'),
            battery_v=param('battery_voltage'),
            kv_rpm_per_v=param('motor_kv'),
            resistance_ohm=param('motor_resistance'),
            max_current_a=param('motor_max_current'),
            inertia_kgm2=param('rotor_inertia'),
            prop_torque_coeff=param('prop_torque_coeff'),
            max_rpm=param('max_rpm'),
            min_rpm=param('motor_min_rpm'),
            noise_std_rpm=param('rpm_noise_std'),
        )
        seed = param('random_seed')
        self.motors = MotorBank(self.allocator.n, motor_params, seed=seed if seed >= 0 else None)

        self.cmd_timeout = param('cmd_timeout_s')
        self.target_rpm = np.zeros(self.allocator.n)
        self.saturated = False
        self.last_cmd_time = None
        self.timed_out = True  # nothing received yet

        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.target_pub = self.create_publisher(Float32MultiArray, 'motor/target_rpm', 10)
        self.rpm_pub = self.create_publisher(Float32MultiArray, 'motor/rpm', 10)
        self.thrust_pub = self.create_publisher(Float32MultiArray, 'motor/thrust', 10)
        self.duty_pub = self.create_publisher(Float32MultiArray, 'motor/duty', 10)
        self.current_pub = self.create_publisher(Float32MultiArray, 'motor/current', 10)
        self.joint_pub = self.create_publisher(JointState, 'motor/joint_states', 10)
        self.sat_pub = self.create_publisher(Bool, 'motor/saturated', 10)

        self.last_update = self.get_clock().now()
        self.create_timer(1.0 / param('update_rate_hz'), self.update)

        self.get_logger().info(
            f'motor_sim started with {self.allocator.n} thrusters '
            f'({self.allocator.max_thrust_forward:.1f} N fwd / '
            f'{self.allocator.max_thrust_reverse:.1f} N rev max)')

    def cmd_vel_callback(self, msg):
        vel = [msg.linear.x, msg.linear.y, msg.linear.z,
               msg.angular.x, msg.angular.y, msg.angular.z]
        if not all(math.isfinite(v) for v in vel):
            self.get_logger().warn('got NaN/inf in cmd_vel, ignoring it')
            return

        result = self.allocator.allocate(vel)
        self.target_rpm = result.rpm
        self.saturated = result.saturated
        if result.saturated:
            self.get_logger().warn(
                f'cmd_vel too big for the thrusters, scaled to {result.scale:.0%}',
                throttle_duration_sec=2.0)

        self.last_cmd_time = self.get_clock().now()
        if self.timed_out:
            self.get_logger().info('cmd_vel received, motors active')
            self.timed_out = False

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_update).nanoseconds / 1e9
        self.last_update = now
        # don't let a long pause make the motors jump
        dt = min(max(dt, 0.0), 0.1)

        # watchdog
        if not self.timed_out and self.last_cmd_time is not None:
            since_last = (now - self.last_cmd_time).nanoseconds / 1e9
            if since_last > self.cmd_timeout:
                self.get_logger().warn('no cmd_vel for a while, stopping motors')
                self.target_rpm = np.zeros(self.allocator.n)
                self.saturated = False
                self.timed_out = True

        rpm = self.motors.step(self.target_rpm, dt)
        thrust = rpm_to_thrust(rpm, self.allocator.k_forward, self.allocator.k_reverse)

        self.target_pub.publish(to_array_msg(self.motors.apply_deadband(self.target_rpm)))
        self.rpm_pub.publish(to_array_msg(rpm))
        self.thrust_pub.publish(to_array_msg(thrust))
        self.duty_pub.publish(to_array_msg(self.motors.duty * 100))
        self.current_pub.publish(to_array_msg(self.motors.current))
        self.sat_pub.publish(Bool(data=bool(self.saturated)))

        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = self.names
        js.position = [float(a) for a in self.motors.angle_rad]
        js.velocity = [float(r * RPM_TO_RAD_S) for r in rpm]
        js.effort = [float(t) for t in thrust]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = MotorSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
