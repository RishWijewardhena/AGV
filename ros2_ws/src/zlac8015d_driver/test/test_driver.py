"""The driver node's callbacks against a fake bus: no serial port, no spinning."""

import math

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool, Trigger

from zlac8015d_driver import driver
from zlac8015d_driver.driver import Zlac8015dDriver
from zlac8015d_driver.modbus import Feedback

SETTINGS = {'wheel_radius': 0.0655, 'wheel_separation': 0.3744, 'counts_per_rev': 16384,
            'left_direction': 1, 'right_direction': -1, 'max_rpm': 100}


class FakeBus:
    """Records what the node asks of the driver; ``faults``/``fail`` change its replies."""

    def __init__(self):
        self.calls = []
        self.rpm = None
        self.counts = (0, 0)
        self.faults = (0, 0)
        self.lines = (4096, 4096)
        self.fail = False

    def feedback(self):
        if self.fail:
            raise IOError('no reply')
        return Feedback(counts=self.counts, rpm=(30.0, -30.0), faults=self.faults,
                        current=(0.5, 0.5), motor_temp=(30, 30), driver_temp=35.0)

    def set_rpm(self, left, right):
        if self.fail:
            raise IOError('no reply')
        self.rpm = (left, right)

    def __getattr__(self, name):          # configure, enable, disable, clear_alarm, close
        if name == 'encoder_lines':
            return lambda: self.lines
        return lambda *args: self.calls.append(name)


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(bus=None, **settings):
    overrides = [Parameter(k, value=v) for k, v in {**SETTINGS, **settings}.items()]
    node = Zlac8015dDriver(bus=bus or FakeBus(), parameter_overrides=overrides)
    node.joints_out = []
    node.joint_pub.publish = node.joints_out.append
    return node


def cmd(linear, angular):
    msg = Twist()
    msg.linear.x, msg.angular.z = linear, angular
    return msg


def test_starts_configured_and_enabled_at_zero():
    node = make()
    assert node.bus.calls[:2] == ['configure', 'enable']
    assert node.enabled and node.bus.rpm == (0, 0)
    node.destroy_node()


@pytest.mark.parametrize('settings', [{'left_direction': 0}, {'max_rpm': 0},
                                      {'comm_timeout_ms': 100}])
def test_refuses_unsafe_settings_before_opening_the_port(settings):
    with pytest.raises(ValueError):
        make(**settings)


def test_refuses_counts_per_rev_that_differ_from_the_encoder():
    bus = FakeBus()
    bus.lines = (1024, 1024)
    with pytest.raises(ValueError, match='4096 counts'):
        make(bus)
    assert 'close' in bus.calls


def test_command_drives_with_directions_then_times_out(monkeypatch):
    node = make()
    clock = [100.0]
    monkeypatch.setattr(driver.time, 'monotonic', lambda: clock[0])
    node.on_cmd(cmd(0.1, 0))
    node.cycle()
    wheel = 0.1 / (2 * math.pi * 0.0655) * 60                  # 14.6 r/min
    assert node.bus.rpm == (round(wheel), -round(wheel))     # right motor mirrored
    clock[0] += 0.31
    node.cycle()
    assert node.bus.rpm == (0, 0)
    node.destroy_node()


def test_ignores_non_finite_commands():
    node = make()
    node.on_cmd(cmd(0.1, 0))
    node.on_cmd(cmd(math.nan, 0))
    node.cycle()
    assert node.bus.rpm == (0, 0)
    node.destroy_node()


def test_joint_states_turn_the_mirrored_wheel_forward():
    node = make()
    node.bus.counts = (16384, -8192)       # left one turn, right motor half a turn backwards
    node.cycle()
    msg = node.joints_out[-1]
    assert msg.name == ['left_wheel_joint', 'right_wheel_joint']
    assert msg.position == pytest.approx([2 * math.pi, math.pi])
    assert msg.velocity == pytest.approx([math.pi, math.pi])   # 30 r/min each, forward
    node.destroy_node()


def test_fault_disables_until_cleared_and_enabled():
    node = make()
    node.on_cmd(cmd(0.1, 0))
    node.bus.faults = (0x0004, 0)
    node.cycle()
    assert not node.enabled and node.bus.calls[-1] == 'disable'
    enable = node.on_enable(SetBool.Request(data=True), SetBool.Response())
    assert not enable.success and 'over current' in enable.message
    node.bus.faults = (0, 0)
    assert node.on_clear_faults(Trigger.Request(), Trigger.Response()).success
    assert not node.enabled                                  # clearing alone never drives
    assert node.on_enable(SetBool.Request(data=True), SetBool.Response()).success
    node.cycle()
    assert node.enabled and node.bus.rpm == (0, 0)           # the old command is dropped
    node.destroy_node()


def test_lost_link_disables_closes_and_stays_down():
    node = make()
    bus = node.bus
    bus.fail = True
    for _ in range(driver.LINK_ERRORS - 1):
        node.cycle()
    assert node.bus is bus                                   # single misses are tolerated
    node.cycle()
    assert node.bus is None and bus.calls[-2:] == ['disable', 'close']
    assert not node.on_enable(SetBool.Request(data=True), SetBool.Response()).success
    node.destroy_node()


def test_shutdown_disables_and_closes():
    node = make()
    bus = node.bus
    node.destroy_node()
    assert bus.calls[-2:] == ['disable', 'close']
