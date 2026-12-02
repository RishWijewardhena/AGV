"""Start the URM09 ultrasonic driver.

    ros2 launch urm09_driver urm09.launch.py
    ros2 launch urm09_driver urm09.launch.py params_file:=/path/to/my.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('urm09_driver'), 'config', 'urm09.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=settings,
                              description='driver settings (bus, addresses, slot period)'),
        Node(package='urm09_driver', executable='urm09', name='urm09', output='screen',
             emulate_tty=True, parameters=[LaunchConfiguration('params_file')]),
    ])
