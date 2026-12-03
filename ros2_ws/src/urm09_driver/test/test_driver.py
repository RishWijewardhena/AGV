"""The URM09 node's cycle against a fake I2C bus: no hardware, no spinning."""

import math

import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Range

from urm09_driver.driver import COMMAND, CONFIG, PASSIVE_500CM, Urm09Driver, to_range

ADDRESSES = {'front_left': 0x11, 'front_right': 0x12, 'rear_left': 0x13, 'rear_right': 0x14}


class FakeBus:
    """Sensors that answer with ``distance_cm``; addresses in ``dead`` raise OSError."""

    def __init__(self):
        self.distance_cm = {a: 100 for a in ADDRESSES.values()}
        self.dead = set()
        self.writes = []        # (address, register, value)
        self.closed = False

    def check(self, address):
        if address in self.dead:
            raise OSError(121, 'Remote I/O error')

    def write_byte_data(self, address, register, value):
        self.check(address)
        self.writes.append((address, register, value))

    def read_i2c_block_data(self, address, register, length):
        self.check(address)
        cm = self.distance_cm[address]
        return [cm >> 8, cm & 0xFF]

    def triggered(self):
        """Addresses triggered since the last call."""
        addresses = [a for a, register, _ in self.writes if register == COMMAND]
        self.writes = []
        return addresses

    def close(self):
        self.closed = True


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(bus, **settings):
    node = Urm09Driver(bus=bus, parameter_overrides=[
        Parameter(k, value=v) for k, v in settings.items()])
    node.out = []
    for corner, publisher in node.publishers_by_corner.items():
        publisher.publish = lambda message, c=corner: node.out.append((c, message))
    return node


def ranges(node):
    out = {corner: message.range for corner, message in node.out}
    node.out = []
    return out


def test_to_range():
    assert to_range(100) == 1.0
    assert to_range(2) == 0.02 and to_range(500) == 5.0
    assert to_range(0) == -math.inf and to_range(1) == -math.inf
    assert to_range(501) == math.inf and to_range(0xFFFF) == math.inf   # no echo


def test_start_sets_passive_500cm_on_every_sensor():
    bus = FakeBus()
    make(bus)
    assert sorted(bus.writes) == [(a, CONFIG, PASSIVE_500CM) for a in sorted(ADDRESSES.values())]


def test_pairs_alternate_and_never_overlap():
    bus = FakeBus()
    node = make(bus)
    bus.writes = []
    node.cycle()
    assert bus.triggered() == [0x11, 0x14] and node.out == []
    node.cycle()                       # reads front_left + rear_right, triggers the other pair
    assert bus.triggered() == [0x12, 0x13]
    assert ranges(node) == {'front_left': 1.0, 'rear_right': 1.0}
    node.cycle()
    assert bus.triggered() == [0x11, 0x14]
    assert ranges(node) == {'front_right': 1.0, 'rear_left': 1.0}


def test_message_fields():
    bus = FakeBus()
    bus.distance_cm[0x11] = 37
    node = make(bus)
    node.cycle()
    node.cycle()
    message = dict(node.out)['front_left']
    assert message.header.frame_id == 'ultrasonic_front_left_link'
    assert message.radiation_type == Range.ULTRASOUND
    assert message.range == pytest.approx(0.37)
    assert (message.min_range, message.max_range) == pytest.approx((0.02, 5.0))
    assert message.field_of_view == pytest.approx(1.05)


def test_silent_sensor_publishes_nan_and_is_configured_again():
    bus = FakeBus()
    bus.dead.add(0x14)
    node = make(bus)                   # rear_right fails at start-up too
    node.cycle()                       # its trigger fails: NaN at once
    assert math.isnan(ranges(node)['rear_right'])
    node.cycle()
    node.cycle()
    assert math.isnan(ranges(node)['rear_right'])

    bus.dead.clear()                   # it answers again
    bus.writes = []
    node.cycle()                       # the other pair
    node.cycle()                       # configured again and triggered
    node.cycle()                       # read
    assert (0x14, CONFIG, PASSIVE_500CM) in bus.writes
    assert ranges(node)['rear_right'] == 1.0


def test_sensor_lost_between_trigger_and_read():
    bus = FakeBus()
    node = make(bus)
    node.cycle()
    bus.dead.add(0x11)
    node.cycle()
    assert math.isnan(ranges(node)['front_left'])


@pytest.mark.parametrize('settings', [
    {'front_right': 0x11},             # duplicate address
    {'rear_left': 0x78},               # outside 0x08-0x77
    {'slot_period': 0.03},             # shorter than a measurement
    {'slot_period': 0.2},              # readings would be too old for obstacle_stop
])
def test_bad_settings_are_refused(settings):
    with pytest.raises(ValueError):
        make(FakeBus(), **settings)


def test_destroy_closes_the_bus():
    bus = FakeBus()
    make(bus).destroy_node()
    assert bus.closed
