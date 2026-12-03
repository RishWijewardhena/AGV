# agv_bringup

Real-robot launch and configuration. This package does not depend on Gazebo or RViz; RViz runs on a
laptop in the same ROS domain.

`launch/robot.launch.py` starts:

| Node | When | |
|---|---|---|
| `robot_state_publisher` | always | `agv_description` URDF, so RViz shows the robot and its frames |
| `wheel_odometry` | always | `joint_states` → `wheel/odom` and `odom → base_link` (wheels only until an IMU driver exists) |
| `urm09` ultrasonic driver | always | included from `urm09_driver/launch/urm09.launch.py`; `/ultrasonic/<corner>` |
| `mts160` (`naviq_mts160`) | always | MTS160 on SocketCAN `can0`, node 10 → `/mts160/track`, `/mts160/navicode` |
| `rplidar` (`rplidar_ros`) | always | RPLidar A1M8 on `/dev/ttyUSB0` → `/scan` in `lidar_link` |
| `obstacle_stop` | always | `/cmd_vel_raw` → `/cmd_vel` |
| `zlac8015d` motor driver | `enable_motors:=true` | included from `zlac8015d_driver/launch/driver.launch.py` |
| `line_follower` | `enable_follower:=true` | publishes `/cmd_vel_raw` |

`config/robot.yaml` holds the follower, obstacle-stop, MTS160 and lidar settings. Motor settings are in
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

`obstacle_stop` passes `/cmd_vel_raw` on only while all four ultrasonics and the lidar are fresh
(0.3 s and 0.5 s). It stops at `stop_distance` (0.30 m) and releases once every reading has been
at least `clear_distance` (0.40 m) for `clear_time` (0.5 s); a reading between the two keeps it
where it is. These are in the `obstacle_stop` section of `config/robot.yaml`; rebuild
`agv_bringup` after changing them. It logs `HOLD` and `CLEAR` when the state changes. A missing
sensor keeps it at `HOLD`, so check `ros2 topic hz /scan` (about 7 Hz) and each
`/ultrasonic/<corner>` (about 10 Hz) first.

**Lidar direction.** `obstacle_stop` checks only the lidar points ahead of the bumper. In RViz
(fixed frame `base_link`, add `/scan` and the robot model), hold a hand in front of the robot: the
points must appear in front of the model. On this robot `rplidar_ros` publishes the scan rotated
by 180° (its 0° is the A1's rear), so `config/robot.yaml` sets `flip_x_axis: true`. The A1 itself
is mounted with its belt to the back; `scripts/check_lidar.py` reads it without ROS and needs no
flip.

**MTS160 angle.** On this robot the sensor reports a positive angle when the tape heads to the
robot's left, the opposite of what `line_follower` (and the simulation) expect, so
`config/robot.yaml` sets `invert_angle: true` on the driver. Positions already match (tape on
the robot's left reads negative). Check with the wheels lifted: tape turned with its front end
to the robot's left must read a negative `angle_deg` on `/mts160/track`, and tape to the
sensor's left must give a positive `angular.z` on `/cmd_vel_raw`. `can0` must be up at
500 kbit/s first.

The IMU driver is not launched here yet. The follower also needs the work listed in
`../agv_control/README.md` before real station missions.

## Hardware checks (no ROS)

`scripts/` has bench checks for the sensors and the I/O board. They talk to the Pi's I2C bus 1 with
`smbus2`, to the lidar's USB serial port with `pyserial` and to the relay GPIOs with `gpiozero`
(all installed by `rosdep`), so stop any node that uses the same hardware first. From `ros2_ws`:

| Script | Sensor | What to check |
|---|---|---|
| `python3 src/agv_bringup/scripts/check_ultrasonic.py [corner ...]` | 4× URM09, 0x11–0x14 | Cover each sensor: only its reading drops. Flat target at 20, 50, 100 cm within 1–2 cm. A missing sensor shows `no reply`. |
| `python3 src/agv_bringup/scripts/check_imu.py` | BMI160, 0x69 | Still for 2 s: gyro offsets within ±3 °/s, gravity about 1.00 g. Then a 90° left turn by hand reads about +90°. |
| `python3 src/agv_bringup/scripts/check_battery.py` | ADS1115, 0x48 | The battery voltage matches a multimeter (A0 × 11, the 100 kΩ / 10 kΩ divider). |
| `python3 src/agv_bringup/scripts/check_lidar.py [port]` | RPLidar A1M8, `/dev/ttyUSB0` | Health Good, about 5.5 Hz. A hand on the robot's left drops only `left`; if another sector drops, the lidar is mounted rotated. |
| `python3 src/agv_bringup/scripts/check_relays.py` | Relays K1–K3, GPIO23/22/24 | Needs a desktop (VNC). Hold *Direction A* or *B*: the actuators move only while held and stop after 15 s. Note which direction extends. The lamps match the board's relay LEDs; the buzzer sounds. |

The corners are front_left 0x11, front_right 0x12, rear_left 0x13 and rear_right 0x14. The
ultrasonics are triggered one at a time, so they never hear each other. `i2cdetect -y 1` should
show 11 12 13 14 48 69. BMI160 registers and scales come from `docs/bmi160_datasheet.pdf`.

## Tests

The driver tests are in `../zlac8015d_driver/test`. Hardware behaviour, braking distances and
odometry accuracy still need commissioning on the robot.
