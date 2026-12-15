"""Joystick driving: joy + teleop_twist_joy into /cmd_vel_raw, so obstacle_stop still guards it.

Run it on the machine the pad is plugged into (the Pi, or a laptop on the robot's network).
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('agv_bringup'), 'config', 'joystick.yaml'])
    return LaunchDescription([
        Node(package='joy', executable='joy_node', name='joy_node', parameters=[config]),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
             parameters=[config], remappings=[('cmd_vel', '/cmd_vel_raw')]),
    ])
