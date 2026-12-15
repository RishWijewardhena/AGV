"""The BMI160 node against a fake I2C bus: no hardware, no spinning."""

import math
import struct

import pytest
import rclpy
from rclpy.parameter import Parameter

from bmi160_driver.driver import (ACC_CONF, ACC_RANGE, CMD, CONF_50HZ, DATA, GYR_CONF,
                                  GYR_RANGE, GYR_250, PMU_STATUS, SOFT_RESET, Bmi160Driver,
                                  to_si)

ADDRESS = 0x69


def data(gyro_dps=(0, 0, 0), accel_g=(0, 0, 1)):
    """The twelve data bytes for these readings at +-250 deg/s and +-2 g."""
    raw = [round(v * 131.2) for v in gyro_dps] + [round(v * 16384) for v in accel_g]
    return list(struct.pack('<6h', *raw))


class FakeBus:
    """A BMI160 at 0x69. ``dead`` raises OSError; ``reset`` drops it to suspend mode."""

    def __init__(self):
        self.registers = {0x00: 0xD1, 0x02: 0, PMU_STATUS: 0}
        self.data = data()
        self.dead = False
        self.writes = []        # (register, value)
        self.closed = False

    def check(self, address):
        if self.dead or address != ADDRESS:
            raise OSError(121, 'Remote I/O error')

    def read_byte_data(self, address, register):
        self.check(address)
        return self.registers[register]

    def write_byte_data(self, address, register, value):
        self.check(address)
        self.writes.append((register, value))
        if register == CMD and value in (0x11, 0x15):   # accel / gyro to normal mode
            self.registers[PMU_STATUS] |= 0x10 if value == 0x11 else 0x04

    def read_i2c_block_data(self, address, register, length):
        self.check(address)
        assert (register, length) == (DATA, 12)
        return self.data

    def reset(self):
        self.registers[PMU_STATUS] = 0

    def close(self):
        self.closed = True


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(bus, **settings):
    node = Bmi160Driver(bus=bus, sleep=lambda s: None, parameter_overrides=[
        Parameter(k, value=v) for k, v in settings.items()])
    node.out = []
    node.publisher.publish = node.out.append
    return node


def ticks(node, seconds):
    for _ in range(round(seconds / node.period)):
        node.tick()


def test_to_si():
    gyro, accel = to_si(data((90, 0, -45), (0, 0.5, 1)), upside_down=False)
    assert gyro == pytest.approx([math.pi / 2, 0, -math.pi / 4], abs=1e-3)
    assert accel == pytest.approx([0, 4.903, 9.807], abs=1e-3)


def test_upside_down_flips_y_and_z():
    gyro, accel = to_si(data((10, 20, 30), (0.1, 0.2, -1)), upside_down=True)
    upright_gyro, upright_accel = to_si(data((10, 20, 30), (0.1, 0.2, -1)), upside_down=False)
    assert gyro == [upright_gyro[0], -upright_gyro[1], -upright_gyro[2]]
    assert accel == [upright_accel[0], -upright_accel[1], -upright_accel[2]]
    assert accel[2] > 0


def test_start_resets_and_sets_ranges_and_50_hz():
    bus = FakeBus()
    node = make(bus)
    assert node.running and node.period == 0.02
    assert bus.writes[0] == (CMD, SOFT_RESET)
    assert (GYR_RANGE, GYR_250) in bus.writes and (ACC_RANGE, 0x03) in bus.writes
    assert (ACC_CONF, CONF_50HZ) in bus.writes and (GYR_CONF, CONF_50HZ) in bus.writes


def test_publishes_imu_message():
    bus = FakeBus()
    bus.data = data((0, 0, 57.29578), (0, 0, 1))      # 1 rad/s left turn
    node = make(bus)
    node.tick()
    message, = node.out
    assert message.header.frame_id == 'imu_link'
    assert message.angular_velocity.z == pytest.approx(1.0, abs=1e-3)
    assert message.linear_acceleration.z == pytest.approx(9.807, abs=1e-3)
    assert message.orientation_covariance[0] == -1.0
    assert message.angular_velocity_covariance[8] > 0


def test_wrong_chip_is_not_started():
    bus = FakeBus()
    bus.registers[0x00] = 0x00
    node = make(bus)
    node.tick()
    assert not node.running and node.out == []


def test_lost_sensor_restarts_once_it_answers():
    bus = FakeBus()
    node = make(bus)
    bus.dead = True
    node.tick()
    assert not node.running
    node.out.clear()
    ticks(node, 2.0)
    assert node.out == []            # nothing while it is gone
    bus.dead = False
    ticks(node, 1.0)                 # the next start attempt
    assert node.running
    node.tick()
    assert node.out


def test_power_cut_is_noticed_and_restarted():
    bus = FakeBus()
    node = make(bus)
    bus.reset()                      # suspend mode: data reads still work but go stale
    ticks(node, 1.0)                 # the once-a-second mode check
    assert not node.running
    ticks(node, 1.0)
    assert node.running and bus.registers[PMU_STATUS] == 0x14


def test_destroy_closes_the_bus():
    bus = FakeBus()
    make(bus).destroy_node()
    assert bus.closed
