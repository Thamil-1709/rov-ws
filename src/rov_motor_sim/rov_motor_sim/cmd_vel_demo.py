# Sends a fixed list of cmd_vel moves so I don't have to drive it by hand.
# After the last one it stops publishing, so you can see the motor_sim timeout.

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# name, vx, vy, vz, wz
MOVES = [
    ('surge forward 0.5 m/s', 0.5, 0.0, 0.0, 0.0),
    ('sway left 0.3 m/s', 0.0, 0.3, 0.0, 0.0),
    ('heave up 0.3 m/s', 0.0, 0.0, 0.3, 0.0),
    ('yaw left 0.5 rad/s', 0.0, 0.0, 0.0, 0.5),
    ('surge reverse 0.5 m/s', -0.5, 0.0, 0.0, 0.0),
    ('full forward 3 m/s (should saturate)', 3.0, 0.0, 0.0, 0.0),
    ('stop', 0.0, 0.0, 0.0, 0.0),
]


class CmdVelDemo(Node):

    def __init__(self):
        super().__init__('cmd_vel_demo')
        self.segment_s = self.declare_parameter('segment_s', 3.0).value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.i = -1
        self.start = self.get_clock().now()
        self.create_timer(0.05, self.tick)  # 20 Hz like a joystick

    def tick(self):
        now = self.get_clock().now()
        elapsed = (now - self.start).nanoseconds / 1e9

        if self.i < 0 or elapsed >= self.segment_s:
            self.i += 1
            self.start = now
            if self.i >= len(MOVES):
                self.get_logger().info('done, no more cmd_vel (motor_sim should time out)')
                raise SystemExit
            self.get_logger().info(f'now: {MOVES[self.i][0]}')

        _, vx, vy, vz, wz = MOVES[self.i]
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz
        msg.angular.z = wz
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelDemo()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
