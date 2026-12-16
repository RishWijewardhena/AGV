"""The Modbus layer against a fake register client: no serial port, no pymodbus."""

import math
from types import SimpleNamespace

import pytest

from zlac8015d_driver import modbus
from zlac8015d_driver.kinematics import counts_to_rad, rpm_to_rad_s, wheel_rpm
from zlac8015d_driver.modbus import Feedback, Zlac8015d, fault_text


class FakeClient:
    """Holding registers in a dict; ``fail`` makes every request return an error."""

    def __init__(self):
        self.registers = {modbus.ENCODER_LINES[0]: 4096, modbus.ENCODER_LINES[1]: 4096}
        self.writes = []
        self.fail = False

    def reply(self, **fields):
        return SimpleNamespace(isError=lambda: self.fail, **fields)

    def read_holding_registers(self, address, count, slave):
        return self.reply(registers=[self.registers.get(address + i, 0) for i in range(count)])

    def write_register(self, address, value, slave):
        return self.write_registers(address, [value], slave)

    def write_registers(self, address, values, slave):
        assert all(0 <= v <= 0xFFFF for v in values)
        self.writes.append((address, list(values)))
        self.registers.update({address + i: v for i, v in enumerate(values)})
        return self.reply()


def test_signed_speeds_are_written_as_16_bit_registers():
    client = FakeClient()
    Zlac8015d(client, 1).set_rpm(-10, 12)
    assert client.writes == [(modbus.TARGET_RPM, [0xFFF6, 12])]


def test_configure_disables_first_and_checks_the_readback():
    client = FakeClient()
    Zlac8015d(client, 1).configure(500, 300, 400)
    assert client.writes[0] == (modbus.CONTROL, [modbus.DISABLE])
    assert client.writes[1] == (modbus.TARGET_RPM, [0, 0])
    assert client.registers[modbus.COMM_TIMEOUT] == 500
    assert [client.registers[modbus.RAMPS + i] for i in range(4)] == [300, 300, 400, 400]
    assert client.registers[modbus.MODE] == modbus.VELOCITY_MODE


def test_configure_refuses_a_ramp_the_driver_did_not_keep():
    client = FakeClient()
    store = client.write_registers
    client.write_registers = lambda address, values, slave: store(
        address, [0] * len(values) if address == modbus.RAMPS else values, slave)
    with pytest.raises(IOError, match='0x2080'):
        Zlac8015d(client, 1).configure(500, 100, 100)


def test_failed_requests_raise():
    client = FakeClient()
    client.fail = True
    bus = Zlac8015d(client, 1)
    with pytest.raises(IOError):
        bus.feedback()
    with pytest.raises(IOError):
        bus.enable()


def test_feedback_decodes_the_status_block():
    r = [0] * modbus.FEEDBACK_COUNT
    r[0] = 0x28_F6                  # motor temperatures: left 40, right -10 degC
    r[1], r[2] = 0x0820, 0          # left: encoder out of tolerance + encoder error
    r[3], r[4] = 0xFFFF, 0xFFFE     # left position -2
    r[5], r[6] = 0x0001, 0x0000     # right position 65536
    r[7], r[8] = 0xFF9C, 125        # speeds -10.0 and 12.5 r/min
    r[9], r[10] = 15, 0xFFF1        # currents 1.5 and -1.5 A
    r[12] = 312                     # driver 31.2 degC
    fb = Feedback.decode(r)
    assert fb.counts == (-2, 65536)
    assert fb.rpm == (-10.0, 12.5)
    assert fb.faults == (0x0820, 0)
    assert fb.current == (1.5, -1.5)
    assert fb.motor_temp == (40, -10)
    assert fb.driver_temp == pytest.approx(31.2)


def test_fault_text():
    assert fault_text(0) == 'none'
    assert fault_text(0x0820) == 'encoder out of tolerance, encoder error'
    assert fault_text(0x4001) == 'over voltage, unknown 0x4000'


def test_wheel_rpm_drives_and_turns():
    per_metre = 60 / (2 * math.pi * 0.0655)
    assert wheel_rpm(0.05, 0, 0.0655, 0.3744, 100) == pytest.approx((0.05 * per_metre,) * 2)
    left, right = wheel_rpm(0, 0.5, 0.0655, 0.3744, 100)
    assert left == pytest.approx(-right) and right > 0          # + angular = left turn


def test_wheel_rpm_scales_both_wheels_to_keep_the_curve():
    free = wheel_rpm(0.3, 0.4, 0.0655, 0.3744, 1000)
    left, right = wheel_rpm(0.3, 0.4, 0.0655, 0.3744, 10)
    assert max(abs(left), abs(right)) == pytest.approx(10)
    assert left / right == pytest.approx(free[0] / free[1])


def test_unit_conversions():
    assert counts_to_rad(16384, 16384) == pytest.approx(2 * math.pi)
    assert rpm_to_rad_s(60) == pytest.approx(2 * math.pi)
