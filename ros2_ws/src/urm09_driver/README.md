# urm09_driver

ROS 2 driver for the four DFRobot URM09 ultrasonic sensors (SEN0304) on the Pi's I2C bus 1. It
publishes the same topics as the Gazebo approximation (`agv_sim/ultrasonic_sim`), so
`obstacle_stop` runs unchanged on the robot.

| | Name | Type | |
|---|---|---|---|
| publishes | `/ultrasonic/<corner>` | `sensor_msgs/Range` | frame `ultrasonic_<corner>_link`, metres |

The corners are `front_left`, `front_right`, `rear_left` and `rear_right`.

## How it measures

The sensors run in passive mode (register 0x07 = `0x20`: passive, 500 cm range, about 40 ms per
measurement) and are triggered in two pairs that face away from each other:

1. front_left + rear_right
2. front_right + rear_left

Every `slot_period` (0.05 s) the node reads the pair it triggered in the previous slot,
publishes both and triggers the other pair. Each sensor publishes every 0.1 s (10 Hz), well
inside the 0.3 s that `obstacle_stop` accepts, and no sensor hears another's echo.

| `range` | Meaning | `obstacle_stop` |
|---|---|---|
| 0.02 to 5.0 | distance in metres | stops at `stop_distance` or less (0.30 m on the robot) |
| `-inf` | closer than 2 cm (register reads 0 or 1) | stops |
| `+inf` | register above 500 cm: no echo | clear |
| `NaN` | no reply on I2C | stops |

A sensor that stops answering is configured again when it comes back, because a power cut
resets it to its default mode.

The URM09 datasheet doesn't say what the distance register holds when nothing is in range. On
the robot, a sensor facing 4 m or more of open space sometimes reads above 500 cm, with no I2C
error, so that is published as `+inf` (REP-117: nothing detected). `check_ultrasonic.py` shows
such readings with their raw value.

## Settings (`config/urm09.yaml`)

| Parameter | Default | |
|---|---|---|
| `bus` | 1 | `/dev/i2c-1` |
| `front_left`, `front_right`, `rear_left`, `rear_right` | 0x11 to 0x14 | I2C addresses (decimal in YAML) |
| `slot_period` | 0.05 | s per pair, 0.04 to 0.1 |

## Run

```bash
cd ~/Desktop/AGV/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select urm09_driver && source install/setup.bash
ros2 launch urm09_driver urm09.launch.py
ros2 topic hz /ultrasonic/front_left                # about 10 Hz
ros2 topic echo /ultrasonic/front_left --field range
```

Stop `check_ultrasonic.py` first: both trigger the same sensors.

## Tests

```bash
colcon test --packages-select urm09_driver --event-handlers console_direct+
```

`test/test_driver.py` runs the node against a fake I2C bus: the pair order, the message fields,
NaN for a silent sensor and reconfiguring it, and the refused settings.
