# agv_bringup

Real-robot launch and configuration. This package does not depend on Gazebo or RViz; RViz runs on a
laptop in the same ROS domain.

`launch/robot.launch.py` starts:

| Node | When | |
|---|---|---|
| `robot_state_publisher` | always | `agv_description` URDF, so RViz shows the robot and its frames |
| `wheel_odometry` | always | `joint_states` → `wheel/odom` and `odom → base_link` (wheels only until an IMU driver exists) |
| `obstacle_stop` | always | `/cmd_vel_raw` → `/cmd_vel` |
| `zlac8015d` motor driver | `enable_motors:=true` | included from `zlac8015d_driver/launch/driver.launch.py` |
| `line_follower` | `enable_follower:=true` | publishes `/cmd_vel_raw` |

`config/robot.yaml` holds the follower and obstacle-stop settings. Motor settings are in
`zlac8015d_driver/config/zlac8015d.yaml`, and geometry in `agv_description/config/geometry.yaml`.

## Build and start

Run from the workspace, never from `src`:

```bash
cd "/media/rishmika/Shared Data/Idea8/AGV/ros2_ws"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to agv_bringup
source install/setup.bash
ros2 launch agv_bringup robot.launch.py                       # no motor port opened
ros2 launch agv_bringup robot.launch.py enable_motors:=true   # after commissioning
```

## Before enabling real motors

Commission the driver first, following `../zlac8015d_driver/README.md`:
- set the wheel directions;
- check the counts per revolution;
- make a stable `/dev/zlac` name;
- test with the wheels lifted.

The node must be the only owner of the motor port, so close the bench scripts. Don't run Gazebo in the
real robot's ROS domain.

With `enable_motors:=true` the driver enables both motors at zero speed and waits for `/cmd_vel`.
Teleoperate on `/cmd_vel_raw`, so obstacle stopping is not bypassed:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_raw
```

Real ultrasonic, IMU and MTS160 drivers are not launched here yet. Without range readings,
`obstacle_stop` keeps commanding zero, so on the bench drive the driver directly, as its README
describes. The follower also needs the work listed in `../agv_control/README.md` before real
station missions.

## Tests

The driver tests are in `../zlac8015d_driver/test`. Hardware behaviour, braking distances and
odometry accuracy still need commissioning on the robot.
