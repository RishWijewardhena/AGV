"""Real-robot startup; motor hardware is explicitly opt-in."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from agv_description.geometry import load, node_params


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('agv_bringup'), 'config', 'robot.yaml'])
    xacro_file = PathJoinSubstitution([FindPackageShare('agv_description'), 'urdf', 'agv.urdf.xacro'])
    description = ParameterValue(Command(['xacro "', xacro_file, '"']), value_type=str)
    geometry = node_params(load())
    # self_test:=false skips the start-up test and lets the follower drive without one.
    use_self_test = ParameterValue(LaunchConfiguration('self_test'), value_type=bool)
    motors = PathJoinSubstitution(
        [FindPackageShare('zlac8015d_driver'), 'launch', 'driver.launch.py'])
    ultrasonics = PathJoinSubstitution(
        [FindPackageShare('urm09_driver'), 'launch', 'urm09.launch.py'])
    imu = PathJoinSubstitution([FindPackageShare('bmi160_driver'), 'launch', 'bmi160.launch.py'])
    battery = PathJoinSubstitution(
        [FindPackageShare('jk_bms_driver'), 'launch', 'jk_bms.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('enable_motors', default_value='false',
                              description='Start the ZLAC8015D driver; requires a commissioned '
                                          'zlac8015d_driver/config/zlac8015d.yaml'),
        DeclareLaunchArgument('self_test', default_value='true',
                              description='false: no start-up self-test (so no battery check), '
                                          'and the follower does not wait for one'),
        DeclareLaunchArgument('enable_follower', default_value='false',
                              description='Enable only after hardware commissioning'),
        # [''] = no targets; an empty [] has no type and leaves the parameter unset.
        DeclareLaunchArgument('targets', default_value="['']",
                              description='Station targets from the configured real-site route map'),
        DeclareLaunchArgument('site', default_value='',
                              description='Per-robot dashboard settings '
                                          '(config/site.example.yaml); empty = no MQTT bridge'),
        LogInfo(msg='Motors and follower are disabled by default. wheel_odometry does not '
                    'use the IMU yet.'),
        LogInfo(msg='self_test:=false: no start-up self-test, so no battery check; the '
                    'follower drives without one. Bench and tuning work only.',
                condition=UnlessCondition(LaunchConfiguration('self_test'))),
        # Each include in its own scope: all declare params_file, and an unscoped include
        # would hand its value to the next one.
        GroupAction([IncludeLaunchDescription(motors)], scoped=True,
                    condition=IfCondition(LaunchConfiguration('enable_motors'))),
        GroupAction([IncludeLaunchDescription(ultrasonics)], scoped=True),
        GroupAction([IncludeLaunchDescription(imu)], scoped=True),
        GroupAction([IncludeLaunchDescription(battery)], scoped=True),
        Node(package='naviq_mts160', executable='mts160', name='mts160', output='screen',
             parameters=[config]),
        Node(package='rplidar_ros', executable='rplidar_composition', name='rplidar',
             output='screen', parameters=[config]),
        Node(package='agv_control', executable='wheel_odometry', name='wheel_odometry',
             output='screen', parameters=[geometry['wheel_odometry']]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description}]),
        Node(package='agv_control', executable='obstacle_stop', output='screen',
             parameters=[config, geometry['obstacle_stop']]),
        Node(package='agv_bringup', executable='self_test', name='self_test', output='screen',
             parameters=[config, geometry['self_test'], {'run_at_start': use_self_test}]),
        Node(package='agv_bringup', executable='mqtt_bridge', name='mqtt_bridge', output='screen',
             parameters=[LaunchConfiguration('site')],
             condition=IfCondition(PythonExpression(
                 ["'", LaunchConfiguration('site'), "' != ''"]))),
        Node(package='agv_control', executable='line_follower', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_follower')),
             parameters=[config, {'wait_for_self_test': use_self_test}],
             remappings=[('cmd_vel', '/cmd_vel_raw')],
             ros_arguments=['-p', ['targets:=', LaunchConfiguration('targets')]]),
    ])
