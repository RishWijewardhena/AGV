# bmi160_driver

ROS 2 driver for the Bosch BMI160 IMU (gyro and accelerometer, no magnetometer) on the Pi's I2C
bus 1 at 0x69. It publishes the same topic as the Gazebo IMU, so `wheel_odometry` can take its
heading from it with `imu_topic: /imu`.

| | Name | Type | |
|---|---|---|---|
| publishes | `/imu` | `sensor_msgs/Imu` | frame `imu_link`, 50 Hz, rad/s and m/s² |

There is no orientation estimate (`orientation_covariance[0] = -1`), and the gyro offset is not
removed: `wheel_odometry` learns it whenever the wheels stand still.

## How it reads

At start-up the node checks the chip ID (0xD1), soft-resets the chip, puts the accelerometer
and the gyro in normal mode and sets the ranges: gyro ±250 °/s (the robot turns at up to
86 °/s), accelerometer ±2 g. Both run at 50 Hz with the normal filter (ACC_CONF and GYR_CONF =
0x27, cutoff about 20 Hz), and every 0.02 s the node reads both in one 12-byte block from
register 0x0C, so each sample is read once. 50 Hz matches the motor driver's `joint_states`;
each read takes about 1.35 ms of the 100 kHz I2C bus the ultrasonics share, so 100 Hz would use
twice the bus time for no gain in odometry.

Once a second it checks the power mode. A power cut resets the chip to suspend mode, where its
data registers stop changing without any I2C error, so the node starts it again. If the chip
doesn't answer, nothing is published and the node tries again every second.

## Settings (`config/bmi160.yaml`)

| Parameter | Default | |
|---|---|---|
| `bus` | 1 | `/dev/i2c-<bus>` |
| `address` | 0x69 | SDO pulled high on this board (0x68 with SDO low) |
| `upside_down` | false | the chip faces the floor: y and z change sign |

The node logs which way gravity reads at start-up and warns if z points down, because then left
turns would read as right turns.

## Commissioning on the robot

1. `python3 ../agv_bringup/scripts/check_imu.py` (no ROS): offsets within ±3 °/s, gravity
   about 1.00 g, and whether the chip faces up. Set `upside_down` to match.
2. `ros2 launch bmi160_driver bmi160.launch.py`, then `ros2 topic hz /imu` (about 50 Hz) and
   `ros2 topic echo /imu --field angular_velocity.z`: a left turn by hand reads positive.
3. Then set `imu_topic: /imu` for `wheel_odometry`, and calibrate the gyro scale.

## Tests

```bash
cd ros2_ws && python3 -m pytest src/bmi160_driver/test
```

They run against a fake I2C bus, without hardware.
