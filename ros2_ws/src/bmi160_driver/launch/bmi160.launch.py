"""Start the BMI160 IMU driver.

    ros2 launch bmi160_driver bmi160.launch.py
    ros2 launch bmi160_driver bmi160.launch.py params_file:=/path/to/my.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('bmi160_driver'), 'config', 'bmi160.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=settings,
                              description='driver settings (bus, address, period, upside_down)'),
        Node(package='bmi160_driver', executable='bmi160', name='bmi160', output='screen',
             emulate_tty=True, parameters=[LaunchConfiguration('params_file')]),
    ])
