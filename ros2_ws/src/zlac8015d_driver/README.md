# zlac8015d_driver

ROS 2 Jazzy driver for the ZLAC8015D V4 dual hub-motor driver, over Modbus RTU on a USB-RS485
adapter. Register map: `docs/ZLAC8015D V4 English version/… RS485 Communication Version 1.06`.

| File | Contents |
|---|---|
| `zlac8015d_driver/modbus.py` | registers, the status block decoder, the Modbus client (no ROS) |
| `zlac8015d_driver/kinematics.py` | cmd_vel to wheel r/min, counts and r/min to radians (no ROS) |
| `zlac8015d_driver/driver.py` | the `zlac8015d` node |
| `config/zlac8015d.yaml` | port, wheel directions, limits, ramps |
| `scripts/step_test.py` | bench step test of the speed response (no ROS, wheels lifted) |
| `launch/driver.launch.py` | starts the node with the settings and `agv_description` geometry |

## Node `zlac8015d`

| | Name | Type | |
|---|---|---|---|
| subscribes | `cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `angular.z`; other fields are ignored |
| publishes | `joint_states` | `sensor_msgs/JointState` | `left_wheel_joint`, `right_wheel_joint`: angle (rad, + = forward) and speed (rad/s) |
| publishes | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | faults, currents, temperatures, cycle rate, failed requests |
| service | `~/enable` | `std_srvs/SetBool` | `true` enables at zero speed, `false` frees the wheels |
| service | `~/clear_faults` | `std_srvs/Trigger` | clears the driver alarm; does not enable |

Each cycle (`rate`, 50 Hz) is two requests:
1. Read registers 0x20A4 to 0x20B0: temperatures, fault words, positions, speeds, currents.
2. Write both target speeds (0x2088 and 0x2089). This is skipped while the motors are disabled.

`wheel_odometry` turns `joint_states` into `wheel/odom` and `odom → base_link`, the same as in Gazebo.

Safety:
- A `cmd_vel` older than `command_timeout` (0.3 s) drives zero.
- The driver stops by itself if this node goes quiet for `comm_timeout_ms` (register 0x2000).
- A driver fault disables both motors until `~/clear_faults` and then `~/enable true` are called.
- Three failed cycles in a row disable the motors (if the driver still answers), close the port and
  stop the node from driving. There is no reconnection: fix the cause and restart.
- Ctrl-C disables the motors before exiting.

This is not a safety-rated stop. Keep the hardware emergency stop.

## Parameters

Geometry (no defaults; the launch file takes them from `agv_description/config/geometry.yaml`):
`wheel_radius`, `wheel_separation`, `counts_per_rev`.

| Parameter | Default | |
|---|---|---|
| `port` | `/dev/zlac` | serial port (see the udev rule below) |
| `baudrate`, `node_id` | 115200, 1 | driver defaults |
| `left_direction`, `right_direction` | 0 | **must be set**: motor speed sign that turns each wheel forward |
| `max_rpm` | 10 | wheel speed limit; both wheels are scaled together so the curve is kept |
| `command_timeout` | 0.3 s | |
| `rate` | 50 Hz | |
| `accel_ms`, `decel_ms` | 500 (100 in the config) | driver ramps: ms for each speed change, whatever its size |
| `comm_timeout_ms` | 500 | driver watchdog, 200 to 1000 |
| `left_joint`, `right_joint` | `left_wheel_joint`, `right_wheel_joint` | URDF joint names |

All parameters are read-only; restart the node to change them. At start-up the node:
1. disables the motors and sets zero speed;
2. sets velocity mode, the ramps and the watchdog, and checks them by reading them back;
3. checks that 4 × the encoder lines (0x2030, 0x2060) equals `counts_per_rev`;
4. enables the motors if there's no fault.

Target speeds are whole r/min (the register's unit), so 1 r/min is 6.9 mm/s on the 131 mm wheels.

## Install and build

```bash
sudo apt install python3-pymodbus python3-serial     # pymodbus 3.6.9 on Ubuntu 24.04
cd "ros2_ws" && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to zlac8015d_driver
```

The bench library in `test/ZLAC8015D_python` uses pymodbus 2.5 in its own venv. ROS uses the system
Python, so the venv is not involved.

## Stable port name

USB serial adapters can change numbers between boots. On each computer (laptop and Pi), with the
motor adapter plugged in, run:

```bash
sudo src/zlac8015d_driver/scripts/install_udev_rule.sh              # adapter on /dev/ttyACM0
sudo src/zlac8015d_driver/scripts/install_udev_rule.sh /dev/ttyACM1 # or name its port
```

It checks that the port is the motor adapter (WCH CH343, `1a86:55d3`), reads its serial number and
writes `/etc/udev/rules.d/99-zlac8015d.rules`, which matches this adapter only:

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="<serial>", SYMLINK+="zlac"
```

Then it checks that `/dev/zlac` points to the adapter. After replacing the adapter, run it again.
Bench scripts and this node must never have the port open at the same time.

## Bench commissioning (wheels lifted, emergency stop at hand)

1. **Directions.** Run your bench `test_speed_control.py` with a small speed, for example `cmds = [10, 10]`.
   First check that the driver's left channel really drives the robot's **left** wheel (seen from
   behind): forward and backward still work with the channels swapped, but every turn is mirrored.
   Then, for each wheel, note whether +10 r/min turns it forward (towards the MTS160 end). If it
   does, set that wheel's direction to +1; if not, set it to −1. A mirrored mount gives one wheel
   −1; on this robot it is the left one.
2. **Counts per revolution.** Start the driver:
   ```bash
   ros2 launch zlac8015d_driver driver.launch.py
   ros2 service call /zlac8015d/enable std_srvs/srv/SetBool "{data: false}"   # free the wheels
   ros2 topic echo /joint_states --field position
   ```
   Turn each wheel exactly one turn forward by hand. Its position should grow by +6.28 (2π). If it
   moves by 1.57 or 25.1 instead, `wheel_counts_per_rev` in `geometry.yaml` is wrong by 4×. A
   negative change means the direction is wrong.
3. **Driving.**
   ```bash
   ros2 service call /zlac8015d/enable std_srvs/srv/SetBool "{data: true}"
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
   Forward should turn both wheels forward; a left turn should speed up the physical right wheel. On the
   floor, `ros2 topic pub -r 10 -t 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.3}}"` must
   turn the robot anticlockwise seen from above (about 35°). Releasing
   the keys should stop the wheels within 0.3 s.
4. **Status.** `ros2 topic echo /diagnostics` shows the measured cycle rate and any faults.
5. **Speed response.** With the node stopped:
   ```bash
   python3 src/zlac8015d_driver/scripts/step_test.py --ramp 100
   ```
   It prints the driver's speed-loop registers, steps both wheels 0 → 20 → 25 → 20 → 0 r/min and
   shows how long each wheel takes to reach 10, 50 and 90 % of each step. `--set ADDR=VALUE`
   changes a register for that run only (never stored; 0x2010 is refused). On 2026-12-16 a 500 ms
   ramp took 400–440 ms to 90 % and 100 ms took 140–180 ms. The driver's own speed loop was
   left as found (smoothing 50, Kp 300, Ki 1200, Kf 1000, changed from the manual's defaults
   at some point); the wheels ripple about ±1.3 r/min at a steady speed, which reads as a large
   "overshoot" on small steps.

## Tests

```bash
python3 -m pytest -q src/zlac8015d_driver/test
```

The tests use a fake Modbus client and a fake bus: no port and no motors.
