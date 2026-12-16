# ros2 launch rov_motor_sim motor_sim.launch.py [demo:=true] [demo_segment_s:=2.0]

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rov_motor_sim'), 'config', 'thrusters.yaml')

    sim = Node(
        package='rov_motor_sim',
        executable='motor_sim_node',
        name='motor_sim',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
    )

    demo = Node(
        package='rov_motor_sim',
        executable='cmd_vel_demo',
        name='cmd_vel_demo',
        parameters=[{'segment_s': ParameterValue(LaunchConfiguration('demo_segment_s'),
                                                 value_type=float)}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('demo')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('demo', default_value='false'),
        DeclareLaunchArgument('demo_segment_s', default_value='3.0'),
        sim,
        demo,
    ])
