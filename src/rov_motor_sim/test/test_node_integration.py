# runs the real node in-process and checks the topics

import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray

from rov_motor_sim.motor_sim_node import MotorSimNode


@pytest.fixture
def ros():
    rclpy.init()
    sim = MotorSimNode(parameter_overrides=[
        Parameter('rpm_noise_std', value=0.0),
        Parameter('cmd_timeout_s', value=0.3),
    ])
    probe = rclpy.create_node('probe')
    state = {'rpm': None, 'target': None, 'joint': None, 'sat': None,
             'duty': None, 'current': None}
    probe.create_subscription(Float32MultiArray, 'motor/rpm',
                              lambda m: state.__setitem__('rpm', list(m.data)), 10)
    probe.create_subscription(Float32MultiArray, 'motor/target_rpm',
                              lambda m: state.__setitem__('target', list(m.data)), 10)
    probe.create_subscription(Float32MultiArray, 'motor/duty',
                              lambda m: state.__setitem__('duty', list(m.data)), 10)
    probe.create_subscription(Float32MultiArray, 'motor/current',
                              lambda m: state.__setitem__('current', list(m.data)), 10)
    probe.create_subscription(JointState, 'motor/joint_states',
                              lambda m: state.__setitem__('joint', m), 10)
    probe.create_subscription(Bool, 'motor/saturated',
                              lambda m: state.__setitem__('sat', m.data), 10)
    pub = probe.create_publisher(Twist, 'cmd_vel', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(sim)
    ex.add_node(probe)
    yield ex, pub, state
    ex.shutdown()
    sim.destroy_node()
    probe.destroy_node()
    rclpy.shutdown()


def spin_for(ex, seconds, pub=None, msg=None):
    end = time.monotonic() + seconds
    next_pub = 0.0
    while time.monotonic() < end:
        if pub is not None and time.monotonic() >= next_pub:
            pub.publish(msg)
            next_pub = time.monotonic() + 0.05
        ex.spin_once(timeout_sec=0.01)


def test_surge_command_streams_rpm_then_times_out(ros):
    ex, pub, state = ros
    cmd = Twist()
    cmd.linear.x = 0.5
    spin_for(ex, 1.5, pub, cmd)

    target, rpm = state['target'], state['rpm']
    assert target is not None and rpm is not None
    assert all(t > 300 for t in target[:4]) and target[4:] == [0.0, 0.0]
    for r, t in zip(rpm, target):
        assert r == pytest.approx(t, abs=5.0)  # settled
    assert state['sat'] is False

    # ESC side: forward duty on the 4 horizontals, current under the limit
    assert all(0 < d <= 100 for d in state['duty'][:4])
    assert state['duty'][4:] == [0.0, 0.0]
    assert all(abs(c) <= 25.0 for c in state['current'])

    js = state['joint']
    assert len(js.name) == 6 and len(js.velocity) == 6 and len(js.effort) == 6
    assert js.velocity[0] == pytest.approx(rpm[0] * 2 * 3.141592653589793 / 60, rel=1e-3)

    # stop sending, watchdog should kick in
    spin_for(ex, 1.5)
    assert state['target'] == [0.0] * 6
    assert max(abs(r) for r in state['rpm']) < 1.0


def test_oversized_command_reports_saturation(ros):
    ex, pub, state = ros
    cmd = Twist()
    cmd.linear.x = 3.0
    spin_for(ex, 0.5, pub, cmd)
    assert state['sat'] is True
    assert max(abs(t) for t in state['target']) <= 3500.0 + 1e-3
