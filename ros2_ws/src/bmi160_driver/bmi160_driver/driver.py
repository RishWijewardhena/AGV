"""ROS 2 driver node for the Bosch BMI160 IMU (gyro + accelerometer) on I2C.

Node ``bmi160``, the only node that talks to the BMI160. Every 0.02 s it reads the gyro and
the accelerometer in one block and publishes ``sensor_msgs/Imu`` on ``/imu`` in frame
``imu_link``: angular velocity in rad/s and linear acceleration in m/s^2, both in the ROS
convention (x forward, y left, z up). There is no orientation estimate, so
``orientation_covariance[0]`` is -1 (REP-145). The gyro offset is not removed here:
``wheel_odometry`` learns it while the wheels stand still.

Registers and scales: docs/bmi160_datasheet.pdf (BST-BMI160-DS000). Both sensors run at 50 Hz
with the normal filter (ACC_CONF and GYR_CONF = 0x27; 3 dB cutoff 20.25 Hz accel, 20.8 Hz gyro),
and the node reads each sample once: 50 Hz matches the motor driver's joint_states and uses half
the I2C bus time of 100 Hz on the bus shared with the ultrasonics. The gyro is at +-250 deg/s
(131.2 LSB per deg/s; the robot turns at up to 1.5 rad/s = 86 deg/s) and the accelerometer at
+-2 g (16384 LSB per g).
"""

import math
import struct

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

PARAMETERS = {
    'bus': 1,                 # /dev/i2c-<bus>
    'address': 0x69,          # SDO pulled high on this board (0x68 with SDO low)
    'upside_down': False,     # chip faces the floor: turned 180 deg about x (y and z flip)
}
CHIP_ID, ERR_REG, PMU_STATUS = 0x00, 0x02, 0x03
DATA = 0x0C                   # gyro x, y, z then accel x, y, z: 16-bit, LSB first
ACC_CONF, ACC_RANGE, GYR_CONF, GYR_RANGE, CMD = 0x40, 0x41, 0x42, 0x43, 0x7E
CONF_50HZ = 0x27              # bandwidth 0b010 (normal filter), output data rate 0b0111 (50 Hz)
PERIOD = 0.02                 # s between readings: the output data rate
BMI160_ID = 0xD1
ACC_2G, GYR_250 = 0x03, 0x03
ACC_LSB_PER_G, GYR_LSB_PER_DPS = 16384.0, 131.2
ACC_NORMAL, GYR_NORMAL, SOFT_RESET = 0x11, 0x15, 0xB6
NORMAL_MODES = 0x14           # PMU_STATUS: accel normal (bits 5-4 = 01), gyro normal (3-2 = 01)
GRAVITY = 9.80665             # m/s^2 per g
CHECK_EVERY = 1.0             # s between power-mode checks (a power cut resets it to suspend)
#                               and between start attempts while it does not answer
# Datasheet noise density over the 20 Hz filters: gyro 0.007 deg/s/sqrt(Hz), accel 180 ug/sqrt(Hz)
GYRO_VARIANCE = (math.radians(0.007) * math.sqrt(20.8)) ** 2
ACCEL_VARIANCE = (180e-6 * math.sqrt(20.25) * GRAVITY) ** 2


def to_si(raw, upside_down):
    """Twelve data bytes -> (gyro rad/s, accel m/s^2), each (x, y, z) in the ROS convention."""
    values = struct.unpack('<6h', bytes(raw))
    gyro = [math.radians(v / GYR_LSB_PER_DPS) for v in values[:3]]
    accel = [v / ACC_LSB_PER_G * GRAVITY for v in values[3:]]
    if upside_down:
        gyro[1], gyro[2], accel[1], accel[2] = -gyro[1], -gyro[2], -accel[1], -accel[2]
    return gyro, accel


class Bmi160Driver(Node):

    def __init__(self, bus=None, sleep=None, **kwargs):
        super().__init__('bmi160', **kwargs)
        fixed = ParameterDescriptor(read_only=True)      # changes need a restart
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value, fixed)

        def p(name):
            return self.get_parameter(name).value
        self.address, self.upside_down = p('address'), p('upside_down')

        if bus is None:
            import time

            from smbus2 import SMBus     # here, so the tests run on a PC without smbus2
            bus, sleep = SMBus(p('bus')), time.sleep
        self.bus, self.sleep = bus, sleep
        self.running = False
        self.period = PERIOD
        self.check_every = round(CHECK_EVERY / self.period)     # ticks
        self.count = 0
        self.publisher = self.create_publisher(Imu, '/imu', qos_profile_sensor_data)
        self.try_start()
        # Wall time, even if use_sim_time is set by mistake.
        self.create_timer(self.period, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def start(self):
        """Reset the chip and bring both sensors to normal mode. Raises OSError on no reply."""
        chip = self.bus.read_byte_data(self.address, CHIP_ID)
        if chip != BMI160_ID:
            raise OSError(f'chip ID 0x{chip:02X}, expected 0x{BMI160_ID:02X}: not a BMI160')
        self.bus.write_byte_data(self.address, CMD, SOFT_RESET)
        self.sleep(0.1)
        self.bus.write_byte_data(self.address, CMD, ACC_NORMAL)
        self.sleep(0.01)              # accel start-up 3.8 ms
        self.bus.write_byte_data(self.address, CMD, GYR_NORMAL)
        self.sleep(0.1)               # gyro start-up 55 ms
        self.bus.write_byte_data(self.address, ACC_RANGE, ACC_2G)
        self.bus.write_byte_data(self.address, GYR_RANGE, GYR_250)
        self.bus.write_byte_data(self.address, ACC_CONF, CONF_50HZ)
        self.bus.write_byte_data(self.address, GYR_CONF, CONF_50HZ)
        if not self.normal():
            raise OSError('the gyro or the accelerometer did not reach normal mode')
        self.running = True

    def normal(self):
        status = self.bus.read_byte_data(self.address, PMU_STATUS)
        error = self.bus.read_byte_data(self.address, ERR_REG)
        return status & 0x3C == NORMAL_MODES and not error

    def try_start(self):
        try:
            self.start()
            _, accel = self.read()
        except OSError as error:
            self.running = False
            self.get_logger().error(f'BMI160 at 0x{self.address:02X} not started: {error}',
                                    throttle_duration_sec=5.0)
            return
        facing = 'down' if accel[2] < 0 else 'up'
        self.get_logger().info(f'BMI160 at 0x{self.address:02X} started; gravity reads as the '
                               f'chip facing {facing} after upside_down={self.upside_down}')
        if accel[2] < 0:
            self.get_logger().warn('z reads gravity downwards: set upside_down to the other '
                                   'value, or turns will have the wrong sign')

    def read(self):
        return to_si(self.bus.read_i2c_block_data(self.address, DATA, 12), self.upside_down)

    def tick(self):
        self.count += 1
        check = self.count % self.check_every == 0
        if not self.running:
            if check:
                self.try_start()      # again, once a second, until it answers
            return
        try:
            if check:
                if not self.normal():
                    raise OSError('it left normal mode (power cut?)')
            gyro, accel = self.read()
        except OSError as error:
            self.running = False
            self.get_logger().warn(f'BMI160 lost: {error}; starting it again')
            return
        self.publish(gyro, accel)

    def publish(self, gyro, accel):
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        message.orientation_covariance[0] = -1.0       # no orientation estimate
        (message.angular_velocity.x, message.angular_velocity.y,
         message.angular_velocity.z) = gyro
        (message.linear_acceleration.x, message.linear_acceleration.y,
         message.linear_acceleration.z) = accel
        for i in (0, 4, 8):
            message.angular_velocity_covariance[i] = GYRO_VARIANCE
            message.linear_acceleration_covariance[i] = ACCEL_VARIANCE
        self.publisher.publish(message)

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Bmi160Driver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
