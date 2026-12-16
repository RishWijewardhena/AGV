"""Modbus RTU link to a ZLAC8015D V4 dual hub-motor driver (no ROS).

Register addresses, units and fault bits are from the V4 RS485 manual v1.06
(docs/ZLAC8015D V4 English version). Every request either succeeds or raises IOError;
what to do after a failure is the caller's decision.
"""

from dataclasses import dataclass

COMM_TIMEOUT = 0x2000     # ms without a host request before the driver stops the motors
MODE = 0x200D             # control mode
CONTROL = 0x200E          # control word
RAMPS = 0x2080            # accel left, right, decel left, right: ms per speed change, any size
TARGET_RPM = 0x2088       # target speed left, right (r/min, signed)
ENCODER_LINES = (0x2030, 0x2060)   # left, right
FEEDBACK = 0x20A4         # 0x20A4 to 0x20B0, read in one request (see Feedback.decode)
FEEDBACK_COUNT = 13

VELOCITY_MODE = 3
CLEAR_ALARM, DISABLE, ENABLE = 0x06, 0x07, 0x08

FAULTS = {
    0x0001: 'over voltage', 0x0002: 'under voltage', 0x0004: 'over current',
    0x0008: 'over load', 0x0010: 'current out of tolerance', 0x0020: 'encoder out of tolerance',
    0x0040: 'velocity out of tolerance', 0x0080: 'reference voltage error',
    0x0100: 'EEPROM error', 0x0200: 'hall error', 0x0400: 'motor over temperature',
    0x0800: 'encoder error', 0x2000: 'speed above the rated speed',
}


def fault_text(word):
    """The fault bits of one motor's error word, as text."""
    if word == 0:
        return 'none'
    names = [name for bit, name in FAULTS.items() if word & bit]
    unknown = word & ~sum(FAULTS)
    if unknown:
        names.append(f'unknown 0x{unknown:04X}')
    return ', '.join(names)


def signed(value, bits):
    """A register value read as a two's-complement number."""
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


@dataclass
class Feedback:
    """One read of the driver's status registers, as (left, right) pairs."""

    counts: tuple        # encoder position (counts, signed 32-bit)
    rpm: tuple           # measured speed (r/min)
    faults: tuple        # error words (0 = no fault)
    current: tuple       # motor current (A)
    motor_temp: tuple    # motor temperature (degC)
    driver_temp: float   # driver temperature (degC)

    @classmethod
    def decode(cls, r):
        """Registers 0x20A4 to 0x20B0, in order."""
        return cls(
            counts=(signed(r[3] << 16 | r[4], 32), signed(r[5] << 16 | r[6], 32)),
            rpm=(signed(r[7], 16) / 10, signed(r[8], 16) / 10),          # unit 0.1 r/min
            faults=(r[1], r[2]),
            current=(signed(r[9], 16) / 10, signed(r[10], 16) / 10),     # unit 0.1 A
            motor_temp=(signed(r[0] >> 8, 8), signed(r[0] & 0xFF, 8)),   # left high byte
            driver_temp=signed(r[12], 16) / 10)                          # unit 0.1 degC


class Zlac8015d:
    """Velocity-mode commands and status for both motors of one driver."""

    def __init__(self, client, node_id):
        self.client = client
        self.node_id = node_id

    @classmethod
    def open(cls, port, baudrate, node_id, timeout=0.05):
        """Open the serial port (8N1, as the driver uses).

        One retry per request: the bench library (test/ZLAC8015D_python) found that a read
        straight after a write sometimes gets no reply. It retried forever; here a second
        lost reply is an error.
        """
        from pymodbus.client import ModbusSerialClient
        client = ModbusSerialClient(port=port, baudrate=baudrate, bytesize=8, parity='N',
                                    stopbits=1, timeout=timeout, retries=1)
        if not client.connect():
            raise IOError(f'cannot open {port}')
        return cls(client, node_id)

    def read(self, address, count):
        reply = self.client.read_holding_registers(address, count, slave=self.node_id)
        if reply.isError() or len(reply.registers) != count:
            raise IOError(f'read 0x{address:04X} failed: {reply}')
        return reply.registers

    def write(self, address, *values):
        values = [v & 0xFFFF for v in values]       # signed values as 16-bit registers
        if len(values) == 1:
            reply = self.client.write_register(address, values[0], slave=self.node_id)
        else:
            reply = self.client.write_registers(address, values, slave=self.node_id)
        if reply.isError():
            raise IOError(f'write 0x{address:04X} failed: {reply}')

    def configure(self, comm_timeout_ms, accel_ms, decel_ms):
        """Disable at zero speed, then set velocity mode, the ramps and the driver's watchdog."""
        self.disable()
        self.set_rpm(0, 0)
        self.write(COMM_TIMEOUT, comm_timeout_ms)
        self.write(RAMPS, accel_ms, accel_ms, decel_ms, decel_ms)
        self.write(MODE, VELOCITY_MODE)
        expected = {COMM_TIMEOUT: [comm_timeout_ms], MODE: [VELOCITY_MODE],
                    RAMPS: [accel_ms, accel_ms, decel_ms, decel_ms]}
        for address, values in expected.items():
            if self.read(address, len(values)) != values:
                raise IOError(f'the driver did not keep 0x{address:04X} = {values}')

    def encoder_lines(self):
        return tuple(self.read(address, 1)[0] for address in ENCODER_LINES)

    def feedback(self):
        return Feedback.decode(self.read(FEEDBACK, FEEDBACK_COUNT))

    def set_rpm(self, left, right):
        self.write(TARGET_RPM, left, right)

    def enable(self):
        self.write(CONTROL, ENABLE)

    def disable(self):
        self.write(CONTROL, DISABLE)

    def clear_alarm(self):
        self.write(CONTROL, CLEAR_ALARM)

    def close(self):
        self.client.close()
