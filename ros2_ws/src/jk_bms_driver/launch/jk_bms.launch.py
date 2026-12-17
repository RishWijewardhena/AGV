"""Start the JK BMS driver.

    ros2 launch jk_bms_driver jk_bms.launch.py
    ros2 launch jk_bms_driver jk_bms.launch.py params_file:=/path/to/my.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('jk_bms_driver'), 'config', 'jk_bms.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=settings,
                              description='driver settings (BMS Bluetooth address)'),
        Node(package='jk_bms_driver', executable='jk_bms', name='jk_bms', output='screen',
             emulate_tty=True, parameters=[LaunchConfiguration('params_file')]),
    ])
