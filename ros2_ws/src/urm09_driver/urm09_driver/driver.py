"""ROS 2 driver node for the four DFRobot URM09 ultrasonic sensors on I2C.

Node ``urm09``, the only node that talks to the URM09s. The sensors run in passive mode and are
triggered in two pairs whose cones don't overlap (front_left + rear_right, then front_right +
rear_left), so no sensor hears another's echo. Every ``slot_period`` the node reads the pair it
triggered in the previous slot, publishes both, and triggers the other pair; each sensor
publishes every two slots.

Output: ``sensor_msgs/Range`` on ``/ultrasonic/<corner>`` in frame ``ultrasonic_<corner>_link``,
the same as the Gazebo approximation, so ``obstacle_stop`` runs unchanged. ``range`` is metres
from 0.02 to 5.0, ``-inf`` below 2 cm, ``+inf`` above 500 cm (no echo; seen on the robot facing
open space) and ``NaN`` when the sensor does not answer. ``obstacle_stop`` holds on ``-inf`` and
``NaN`` and treats ``+inf`` as clear. Registers: DFRobot SEN0304 wiki (0x03/0x04 distance in cm,
0x07 configuration, 0x08 command).
"""

import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

PARAMETERS = {
    'bus': 1,                 # /dev/i2c-<bus>
    'front_left': 0x11,       # I2C addresses written to each sensor's register 0x00
    'front_right': 0x12,
    'rear_left': 0x13,
    'rear_right': 0x14,
    'slot_period': 0.05,      # s per pair
}
PAIRS = (('front_left', 'rear_right'), ('front_right', 'rear_left'))
CONFIG, COMMAND, DISTANCE = 0x07, 0x08, 0x03
PASSIVE_500CM = 0x20          # bit 7 = 0: passive; bits 5-4 = 10: 500 cm range (about 40 ms)
MEASURE = 0x01
MIN_CM, MAX_CM = 2, 500
FIELD_OF_VIEW = 1.05          # rad, the 60 deg beam


def to_range(cm):
    """Convert a distance register value (cm) to a Range value (m)."""
    if cm < MIN_CM:
        return -math.inf      # closer than the sensor can measure
    if cm > MAX_CM:
        return math.inf       # no echo within 5 m (REP-117: nothing detected)
    return cm / 100.0


class Urm09Driver(Node):

    def __init__(self, bus=None, **kwargs):
        super().__init__('urm09', **kwargs)
        fixed = ParameterDescriptor(read_only=True)      # changes need a restart
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value, fixed)

        def p(name):
            return self.get_parameter(name).value
        self.addresses = {corner: p(corner) for pair in PAIRS for corner in pair}
        if any(not 0x08 <= a <= 0x77 for a in self.addresses.values()):
            raise ValueError('sensor addresses must be 0x08 to 0x77 (8 to 119)')
        if len(set(self.addresses.values())) != len(self.addresses):
            raise ValueError('each sensor needs its own address')
        if not 0.04 <= p('slot_period') <= 0.1:
            raise ValueError('slot_period must be 0.04 to 0.1 s: a measurement takes about 40 ms, '
                             'and obstacle_stop needs each reading within 0.3 s')

        if bus is None:
            from smbus2 import SMBus     # here, so the tests run on a PC without smbus2
            bus = SMBus(p('bus'))
        self.bus = bus
        self.configured = set()
        for corner, address in self.addresses.items():
            try:
                self.configure(corner)
                self.get_logger().info(f'{corner} (0x{address:02X}) found')
            except OSError:
                self.get_logger().error(f'{corner} (0x{address:02X}) does not answer: '
                                        'obstacle_stop holds until it does')

        self.publishers_by_corner = {
            corner: self.create_publisher(Range, f'/ultrasonic/{corner}', qos_profile_sensor_data)
            for corner in self.addresses}
        self.slot = len(PAIRS) - 1  # the first cycle triggers PAIRS[0]
        self.pending = {}           # corner -> trigger time, waiting to be read
        # Wall time, even if use_sim_time is set by mistake.
        self.create_timer(p('slot_period'), self.cycle,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def configure(self, corner):
        self.bus.write_byte_data(self.addresses[corner], CONFIG, PASSIVE_500CM)
        self.configured.add(corner)

    def cycle(self):
        for corner, stamp in self.pending.items():
            try:
                high, low = self.bus.read_i2c_block_data(self.addresses[corner], DISTANCE, 2)
                value = to_range(high << 8 | low)
            except OSError:
                value = self.lost(corner)
            self.publish(corner, value, stamp)

        self.pending = {}
        self.slot = (self.slot + 1) % len(PAIRS)
        for corner in PAIRS[self.slot]:
            stamp = self.get_clock().now()
            try:
                if corner not in self.configured:
                    self.configure(corner)   # again after a power cut, which resets it
                self.bus.write_byte_data(self.addresses[corner], COMMAND, MEASURE)
                self.pending[corner] = stamp
            except OSError:
                self.publish(corner, self.lost(corner), stamp)

    def lost(self, corner):
        self.configured.discard(corner)
        self.get_logger().warn(f'{corner} (0x{self.addresses[corner]:02X}) does not answer',
                               throttle_duration_sec=5.0)
        return math.nan

    def publish(self, corner, value, stamp):
        message = Range()
        message.header.stamp = stamp.to_msg()
        message.header.frame_id = f'ultrasonic_{corner}_link'
        message.radiation_type = Range.ULTRASOUND
        message.field_of_view = FIELD_OF_VIEW
        message.min_range = MIN_CM / 100.0
        message.max_range = MAX_CM / 100.0
        message.range = value
        self.publishers_by_corner[corner].publish(message)

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Urm09Driver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
