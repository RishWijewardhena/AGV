#!/usr/bin/env python3
"""Check the RPLidar A1M8 on its USB serial adapter (no ROS).

    python3 check_lidar.py                 # /dev/ttyUSB0
    python3 check_lidar.py /dev/ttyUSB1

Reads the device info and health, then spins the motor and scans. Once per revolution it prints
the scan rate (about 5.5 Hz), the number of points and the nearest distance in the front, left,
back and right sectors of the robot (+-20 deg each). Hold a hand on one side: only that sector
should drop. Ctrl-C stops the scan and the motor.
Protocol: Slamtec RPLidar serial protocol, 115200 8N1; the A1 adapter switches the motor with DTR.
"""

import struct
import sys
import time

import serial

BAUD = 115200
SYNC, DESCRIPTOR = 0xA5, b'\xa5\x5a'
STOP, GET_INFO, GET_HEALTH, SCAN = 0x25, 0x50, 0x52, 0x20
HEALTH = {0: 'Good', 1: 'Warning', 2: 'Error'}
SAMPLE = 5                       # bytes per scan sample
SECTORS = {'front': 0, 'left': 90, 'back': 180, 'right': 270}   # robot angles, left positive
HALF_WIDTH = 20                  # deg


def request(port, command, length=None):
    """Send a command; with a reply length, check the descriptor and return the reply data."""
    port.write(bytes([SYNC, command]))
    if length is None:
        return None
    descriptor = port.read(7)
    if len(descriptor) < 7 or descriptor[:2] != DESCRIPTOR:
        raise SystemExit(f'no reply to command 0x{command:02X}: check the port, power and cable')
    data = port.read(length)
    if len(data) < length:
        raise SystemExit(f'short reply to command 0x{command:02X}')
    return data


def decode(sample):
    """(start of revolution, quality, lidar angle in deg, distance in m) or None if corrupt."""
    start, not_start, check = sample[0] & 1, sample[0] >> 1 & 1, sample[1] & 1
    if start == not_start or not check:
        return None
    angle = (sample[2] << 7 | sample[1] >> 1) / 64.0
    distance = (sample[4] << 8 | sample[3]) / 4000.0
    return bool(start), sample[0] >> 2, angle, distance


def sector(lidar_angle):
    """Return the robot sector of a lidar angle (the lidar counts clockwise, ROS the other way)."""
    robot = -lidar_angle % 360
    for name, centre in SECTORS.items():
        if abs((robot - centre + 180) % 360 - 180) <= HALF_WIDTH:
            return name
    return None


def report(points, period):
    nearest = {name: None for name in SECTORS}
    for angle, distance in points:
        name = sector(angle)
        if name and (nearest[name] is None or distance < nearest[name]):
            nearest[name] = distance
    sectors = '  '.join(f'{name} {"  --  " if d is None else f"{d:5.2f} m"}'
                        for name, d in nearest.items())
    print(f'{1 / period:4.1f} Hz {len(points):4d} points | {sectors}')


def scan(port):
    request(port, SCAN, 0)
    buffer, points, started, corrupt = bytearray(), [], None, 0
    while True:
        buffer += port.read(port.in_waiting or SAMPLE)
        while len(buffer) >= SAMPLE:
            sample = decode(buffer[:SAMPLE])
            if sample is None:   # out of step: drop one byte and look again
                del buffer[0]
                corrupt += 1
                continue
            del buffer[:SAMPLE]
            new_revolution, quality, angle, distance = sample
            if new_revolution:
                now = time.monotonic()
                if started is not None:
                    report(points, now - started)
                    if corrupt:
                        print(f'  {corrupt} bytes skipped to resynchronise')
                started, points, corrupt = now, [], 0
            if quality and distance:
                points.append((angle, distance))


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    with serial.Serial(name, BAUD, timeout=1) as port:
        port.dtr = True          # motor off while the link is checked
        request(port, STOP)      # in case a previous run left it scanning
        time.sleep(0.01)
        port.reset_input_buffer()

        model, minor, major, hardware = request(port, GET_INFO, 20)[:4]
        status, error = struct.unpack('<BH', request(port, GET_HEALTH, 3))
        print(f'RPLidar on {name}: model 0x{model:02X}, firmware {major}.{minor:02d}, '
              f'hardware {hardware}, health {HEALTH.get(status, status)} (error code {error})')
        if status == 2:
            raise SystemExit('the lidar reports an error: power-cycle it and try again')

        port.dtr = False         # motor on
        time.sleep(1.0)          # let it reach speed
        print('Ctrl-C to stop\n')
        try:
            scan(port)
        except KeyboardInterrupt:
            pass
        finally:
            request(port, STOP)
            port.dtr = True


if __name__ == '__main__':
    main()
