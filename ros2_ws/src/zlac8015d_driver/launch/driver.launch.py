"""Start the ZLAC8015D driver with this AGV's wheel geometry.

    ros2 launch zlac8015d_driver driver.launch.py
    ros2 launch zlac8015d_driver driver.launch.py params_file:=/path/to/my.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from agv_description.geometry import load, node_params


def generate_launch_description():
    settings = PathJoinSubstitution([FindPackageShare('zlac8015d_driver'), 'config', 'zlac8015d.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=settings,
                              description='driver settings (port, directions, limits)'),
        Node(package='zlac8015d_driver', executable='zlac8015d', name='zlac8015d', output='screen',
             emulate_tty=True,
             parameters=[LaunchConfiguration('params_file'), node_params(load())['zlac8015d']]),
    ])
