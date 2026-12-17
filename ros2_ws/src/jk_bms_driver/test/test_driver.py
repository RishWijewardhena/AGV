"""The jk_bms node against a fake Bluetooth worker, and end to end against a fake bleak."""

import math
import queue
import time

import diagnostic_updater
from diagnostic_msgs.msg import DiagnosticStatus
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState
from test_jk_bms import ADDRESS, cells_frame_32s, FakeClient, FakeScanner

from jk_bms_driver import jk_bms
from jk_bms_driver.driver import JkBmsDriver
from jk_bms_driver.jk_bms import decode_cells

INFO = {'model': 'BK-BD6A20S10P', 'hw_version': '19A', 'sw_version': '19.05',
        'name': 'test-pack', 'serial': '4045052', 'address': ADDRESS}


class FakeWorker:
    """Stands in for BmsWorker: the test puts its news on ``q``."""

    def __init__(self):
        self.q = queue.Queue()
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def join(self, timeout=None):
        pass


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(worker=None, **params):
    params = {'address': ADDRESS, **params}
    node = JkBmsDriver(worker=worker or FakeWorker(),
                       parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.out = []
    node.pub.publish = node.out.append
    return node


def reading(**changes):
    return {**decode_cells(cells_frame_32s(), sw=19), **changes}


def diagnose(node):
    return node.diagnose(diagnostic_updater.DiagnosticStatusWrapper())


def test_the_address_is_required_unless_demo():
    with pytest.raises(ValueError, match='address'):
        JkBmsDriver(worker=FakeWorker())
    with pytest.raises(ValueError, match='connect_timeout'):
        make(connect_timeout=0.0)
    node = make(address='', demo=True)
    assert node.worker.started
    node.destroy_node()


def test_a_reading_becomes_a_battery_state():
    node = make()
    node.worker.q.put(('info', INFO))
    node.worker.q.put(('reading', reading()))
    node.poll()
    (msg,) = node.out
    assert msg.voltage == pytest.approx(28.207) and msg.current == pytest.approx(-0.388)
    assert msg.percentage == pytest.approx(0.9) and msg.charge == pytest.approx(13.43)
    assert msg.design_capacity == 15 and math.isnan(msg.capacity)
    assert msg.temperature == pytest.approx(25.3)      # the cell probe T2, not the MOSFETs
    assert msg.cell_voltage == pytest.approx([4.029, 4.031, 4.031, 4.029, 4.031, 4.029, 4.029])
    assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    assert msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_GOOD
    assert msg.power_supply_technology == BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
    assert msg.present and msg.serial_number == '4045052'
    assert msg.header.stamp.sec > 0
    node.destroy_node()


@pytest.mark.parametrize('current, soc, status', [
    (2.0, 50, BatteryState.POWER_SUPPLY_STATUS_CHARGING),
    (0.01, 50, BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING),
    (0.0, 100, BatteryState.POWER_SUPPLY_STATUS_FULL),
])
def test_the_charge_status_follows_the_current(current, soc, status):
    node = make()
    node.worker.q.put(('reading', reading(current=current, soc=soc)))
    node.poll()
    assert node.out[0].power_supply_status == status
    node.destroy_node()


def test_without_a_cell_probe_the_temperature_is_unknown():
    node = make()
    node.worker.q.put(('reading', reading(temps=[('MOSFET', 30.0)])))
    node.poll()
    assert math.isnan(node.out[0].temperature)
    node.destroy_node()


def test_diagnostics_follow_the_link_and_the_bms_state():
    node = make()
    node.worker.q.put(('status', ('offline', 'BMS not found')))
    node.poll()
    stat = diagnose(node)
    assert stat.level == DiagnosticStatus.ERROR and 'no reading yet: BMS not found' in stat.message

    node.worker.q.put(('reading', reading()))
    node.poll()
    stat = diagnose(node)
    assert stat.level == DiagnosticStatus.OK and stat.message == '28.21 V, 90 %'
    assert {'key': 'T2 (degC)', 'value': '25.3'} in [{'key': v.key, 'value': v.value}
                                                      for v in stat.values]

    node.last_time = time.monotonic() - 10                  # older than stale_after
    assert diagnose(node).level == DiagnosticStatus.ERROR

    node.worker.q.put(('reading', reading(problem_code=0x0004)))
    node.poll()
    stat = diagnose(node)
    assert stat.level == DiagnosticStatus.ERROR and stat.message == 'BMS alarm 0x0004'
    assert node.out[-1].power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE

    node.worker.q.put(('reading', reading(chg_mosfet=False)))
    node.poll()
    stat = diagnose(node)
    assert stat.level == DiagnosticStatus.WARN and stat.message == 'charge MOSFET off'
    node.destroy_node()


def test_shutting_down_stops_the_worker():
    node = make()
    node.destroy_node()
    assert node.worker.stopped


def test_end_to_end_against_a_fake_bms(monkeypatch):
    """The real BmsWorker on a fake bleak: the node publishes, then disconnects on shutdown."""
    monkeypatch.setattr(jk_bms, 'BleakClient', FakeClient)
    monkeypatch.setattr(jk_bms, 'BleakScanner', FakeScanner)
    FakeClient.disconnected.clear()
    node = JkBmsDriver(parameter_overrides=[Parameter('address', value=ADDRESS)])
    got = []
    node.create_subscription(BatteryState, 'battery', got.append, 10)
    deadline = time.monotonic() + 5
    while not got and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    assert got and got[0].voltage == pytest.approx(28.207)
    assert got[0].serial_number == '4045052'
    assert FakeClient.timeout == 30.0          # connect_timeout's default reaches bleak
    assert FakeClient.disconnected.is_set()
