# agv_bringup

Real-robot launch and configuration. This package does not depend on Gazebo or RViz; RViz runs on a
laptop in the same ROS domain.

`launch/robot.launch.py` starts:

| Node | When | |
|---|---|---|
| `robot_state_publisher` | always | `agv_description` URDF, so RViz shows the robot and its frames |
| `wheel_odometry` | always | `joint_states` → `wheel/odom` and `odom → base_link` (wheels only until an IMU driver exists) |
| `urm09` ultrasonic driver | always | included from `urm09_driver/launch/urm09.launch.py`; `/ultrasonic/<corner>` |
| `bmi160` IMU driver | always | included from `bmi160_driver/launch/bmi160.launch.py`; `/imu` (not used by `wheel_odometry` yet) |
| `jk_bms` battery driver | always | included from `jk_bms_driver/launch/jk_bms.launch.py`; JK BMS over Bluetooth → `/battery` (address in `jk_bms_driver/config/jk_bms.yaml`) |
| `mts160` (`naviq_mts160`) | always | MTS160 on SocketCAN `can0`, node 10 → `/mts160/track`, `/mts160/navicode` |
| `rplidar` (`rplidar_ros`) | always | RPLidar A1M8 on `/dev/ttyUSB0` → `/scan` in `lidar_link` |
| `obstacle_stop` | always | `/cmd_vel_raw` → `/cmd_vel` |
| `self_test` | always | start-up check of every sensor and the drive (below) → `/self_test/report` |
| `mqtt_bridge` | `site:=<file>` | the dashboard's MQTT broker (below) |
| `zlac8015d` motor driver | `enable_motors:=true` | included from `zlac8015d_driver/launch/driver.launch.py` |
| `line_follower` | `enable_follower:=true` | publishes `/cmd_vel_raw` |

`config/robot.yaml` holds the follower, obstacle-stop, MTS160 and lidar settings. Motor settings are in
`zlac8015d_driver/config/zlac8015d.yaml`, the BMS address in `jk_bms_driver/config/jk_bms.yaml`, and geometry in `agv_description/config/geometry.yaml`.

## Build and start

Run from the workspace, never from `src`:

```bash
cd "/media/rishmika/Shared Data/Idea8/AGV/ros2_ws"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to agv_bringup
source install/setup.bash
ros2 launch agv_bringup robot.launch.py                       # no motor port opened
ros2 launch agv_bringup robot.launch.py enable_motors:=true   # after commissioning
ros2 launch agv_bringup robot.launch.py self_test:=false      # no start-up test: bench work only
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

Or with a gamepad, on the machine it is plugged into (the Pi, or a laptop on the same network
and `ROS_DOMAIN_ID`; if the laptop's firewall is on, allow the Pi's address):

```bash
sudo apt install ros-jazzy-joy ros-jazzy-teleop-twist-joy
ros2 launch agv_bringup joystick.launch.py
```

Hold the enable button and steer with the left stick; releasing the button stops the robot.
`config/joystick.yaml` is set up for the Fantech pad (enable = button 8, 0.2 m/s and 0.5 rad/s
at full stick); for another pad, read its numbers with `ros2 topic echo /joy`. Don't drive
with the follower running: both would publish on `/cmd_vel_raw`.

`obstacle_stop` passes `/cmd_vel_raw` on only when the sensors on the side the robot is driving
toward are clear: forward checks `front_left`, `front_right` and the lidar ahead of the bumper;
reverse checks `rear_left` and `rear_right`; a spin on the spot checks all five. It holds a
motion at `stop_distance` (0.30 m) and releases it once those readings have been at least
`clear_distance` (0.40 m) for `clear_time` (0.5 s); a reading between the two keeps it where it
is. Each direction has its own state, so the robot can reverse away from an obstacle in front
at once. These are in the `obstacle_stop` section of `config/robot.yaml`; rebuild `agv_bringup`
after changing them. It logs `HOLD forward|reverse: <sensor> <distance>` and `CLEAR forward|reverse`
whenever a direction changes state, even with no command coming in, and `<direction> command
held` or `passed` when a command arrives. No command lines while you drive means the commands are
not reaching `/cmd_vel_raw` (check the teleop remap).
Missing or stale data from any sensor (0.3 s for the ultrasonics, 0.5 s for the lidar) holds
every motion and logs `no fresh data from ...`, so check `ros2 topic hz /scan` (about 7 Hz) and
each `/ultrasonic/<corner>` (about 10 Hz) first.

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

The follower also needs the work listed in `../agv_control/README.md` before real station
missions.

## Start-up self-test

`self_test` runs 5 s after start-up (unless `self_test:=false`) and again for every goal of the
`/self_test/run` action. Park the robot on the tape and keep it still. Pass rules are in `agv_bringup/checks.py`.

| Check | Passes when |
|---|---|
| `battery` | `/battery` from `jk_bms` fresh (3 s), at least `min_battery_voltage` (21.0 V, 3.0 V per cell), no BMS alarm. Waits up to `battery_wait` (90 s) for the first reading, since Bluetooth connects slowly (one 30 s attempt and a retry); it goes on as soon as one arrives. |
| `mts160` | `/mts160/track` arrives at 50 Hz or more, with tape under the sensor (`require_tape`) |
| `ultrasonic` | all four corners fresh (0.3 s), none NaN (no I2C reply) or -inf (blocked) |
| `lidar` | `/scan` fresh (1 s) and at least 30 % of its beams return a range |
| `imu` | `/imu` at 25 Hz or more (published at 50 Hz), gravity 1 g ± 10 % pointing up, gyro offsets within ±3 °/s |
| `motor_driver` | `zlac8015d`'s `/diagnostics` OK: enabled, no fault (needs `enable_motors:=true`) |
| `turn` | with `move_wheels`: 5° left and back through `/cmd_vel_raw`. Both wheels turn the right way, and the gyro agrees with the wheels within 20 %. Skipped when the battery check failed (so a low battery never moves the robot), the motor driver isn't ready, a sensor `obstacle_stop` needs has failed, or an ultrasonic reading is closer than `clearance` (0.40 m). |

Each run is latched on `/self_test/report` (`agv_interfaces/msg/SelfTestReport`). A failed run
sounds the buzzer for `buzzer_time` (2 s) through relay K3 (`buzzer_pin`, GPIO25, the
pin `check_relays.py` uses; `-1` disables it).

```bash
ros2 topic echo --once /self_test/report --qos-durability transient_local
ros2 action send_goal --feedback /self_test/run agv_interfaces/action/SelfTest "{move_wheels: false}"
```

The follower waits for this report (`wait_for_self_test`, set by `robot.launch.py`): it
publishes nothing until a run passes, so the turn has `/cmd_vel_raw` to itself, and a
failed run stops it. Re-run the test only while the follower is stopped; a run started
while it drives would fight it for `/cmd_vel_raw`.

`robot.launch.py self_test:=false` skips the start-up run and lets the follower drive without
a report, so nothing checks the battery: for bench and tuning work only. The
`/self_test/run` action still works.

## Dashboard link (MQTT)

`mqtt_bridge` is the only program on the robot that talks to the broker. It starts when
`robot.launch.py` gets a site file, which holds this robot's company, location, AGV id and broker:

```bash
mkdir -p ~/agv && cp src/agv_bringup/config/site.example.yaml ~/agv/site.yaml   # then edit it
printf 'MQTT_USERNAME=agv1\nMQTT_PASSWORD=...\n' > ~/agv/mqtt.env && chmod 600 ~/agv/mqtt.env
ros2 launch agv_bringup robot.launch.py enable_motors:=true site:=$HOME/agv/site.yaml
```

Both files stay on the robot, out of git. Topics, all retained with QoS 1, under
`<company>/<location>/agv_<id>/`:

| Topic | Payload |
|---|---|
| `online` | `true` while connected; `false` on shutdown, or from the broker (last will) about 15 s after the link drops |
| `initial_test/<part>` | `{"result": "pass" or "fail", "detail": "...", "time": "<UTC ISO 8601>"}` |
| `battery` | every `battery_period` (10 s) while `/battery` has new readings: `{"voltage": 28.21, "current": -0.39, "percentage": 90, "remaining_ah": 13.43, "temperature": 25.3, "status": "discharging", "health": "good", "time": "..."}`. Current is negative when discharging; status is `charging`, `discharging`, `idle` or `full`; health is `good` or `alarm`; an unknown value is `null`. |

The parts are `battery`, `mts_160`, `ultrasonic_sensors`, `lidar`, `imu`, `motor_driver` and `encoders`
(the turn). A part missing from the newest report (`encoders` when the turn was off) is cleared.
After a reconnect the bridge sends `online` and the newest report again.

### A test broker on a laptop

```bash
sudo apt install mosquitto mosquitto-clients
sudo mosquitto_passwd -c /etc/mosquitto/passwd agv1        # asks for the password
sudo chown mosquitto: /etc/mosquitto/passwd
printf 'listener 1883 0.0.0.0\nallow_anonymous false\npassword_file /etc/mosquitto/passwd\n' \
  | sudo tee /etc/mosquitto/conf.d/agv.conf
sudo systemctl restart mosquitto
mosquitto_sub -h localhost -u agv1 -P <password> -t '#' -v  # watch everything
```

For testing there is also a small window, `scripts/mqtt_dashboard.py` (Tkinter, no ROS): a
panel per AGV with its online state, battery and self-test results, and the raw messages below.

```bash
python3 src/agv_bringup/scripts/mqtt_dashboard.py --host localhost --user agv1   # asks for the password
```

Set `host` in the robot's site file to the laptop's address (`hostname -I`); both must be on
the same network, and a firewall must let port 1883 in (`sudo ufw allow 1883` if ufw is on).
A server broker should use TLS: `tls: true`, `port: 8883` and its CA in `ca_file`.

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
| `v4l2-ctl --list-formats-ext -d /dev/video0` (apt `v4l-utils`) | USB camera XYKJ-8M, `/dev/video0` | MJPG 1280×720 and 1920×1080 at 30 fps and 3264×2448 at 15 fps are listed. `/dev/video1` is the camera's metadata node, not a second camera. Keep it on a USB 2.0 (black) port. |
| `python3 src/agv_bringup/scripts/check_relays.py` | Relays K1–K3, GPIO24/23/25 | Needs a desktop (VNC). Hold *Direction A* or *B*: the actuators move only while held and stop after 15 s. Note which direction extends. The lamps match the board's relay LEDs; the buzzer sounds. |

The corners are front_left 0x11, front_right 0x12, rear_left 0x13 and rear_right 0x14. The
ultrasonics are triggered one at a time, so they never hear each other. `i2cdetect -y 1` should
show 11 12 13 14 48 69. BMI160 registers and scales come from `docs/bmi160_datasheet.pdf`.

## Tests

The driver tests are in `../zlac8015d_driver/test`. Hardware behaviour, braking distances and
odometry accuracy still need commissioning on the robot.
