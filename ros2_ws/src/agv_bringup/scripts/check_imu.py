#!/usr/bin/env python3
"""Check the BMI160 IMU on the Pi's I2C bus 1 (no ROS).

    python3 check_imu.py

1. Keep the robot still for 2 s: prints the gyro offset per axis (datasheet: within +-3 deg/s),
   the gyro noise, the gravity magnitude (about 1 g) and the temperature.
2. Then turn the robot by hand: prints the z rate and the angle turned since the start. A turn
   of 90 deg to the LEFT should read about +90 deg; this checks the axis sign and the scale.
Ctrl-C stops. Registers and scales: docs/bmi160_datasheet.pdf (BST-BMI160-DS000-09).
"""

import math
import statistics
import struct
import time

from smbus2 import SMBus

BUS, ADDRESS = 1, 0x69           # SDO pulled high on this board (0x68 with SDO low)
CHIP_ID, ERR_REG, PMU_STATUS = 0x00, 0x02, 0x03
DATA, TEMPERATURE = 0x0C, 0x20   # gyro x, y, z then accel x, y, z: 16-bit, LSB first
ACC_RANGE, GYR_RANGE, CMD = 0x41, 0x43, 0x7E
ACC_2G, GYR_2000 = 0x03, 0x00    # the reset ranges, set explicitly
ACC_LSB_PER_G, GYR_LSB_PER_DPS = 16384.0, 16.4
ACC_NORMAL, GYR_NORMAL, SOFT_RESET = 0x11, 0x15, 0xB6
STILL_TIME = 2.0                 # s


def read_motion(bus):
    """Gyro (deg/s) and accel (g), each (x, y, z)."""
    raw = struct.unpack('<6h', bytes(bus.read_i2c_block_data(ADDRESS, DATA, 12)))
    return ([v / GYR_LSB_PER_DPS for v in raw[:3]], [v / ACC_LSB_PER_G for v in raw[3:]])


def read_temperature(bus):
    raw, = struct.unpack('<h', bytes(bus.read_i2c_block_data(ADDRESS, TEMPERATURE, 2)))
    return 23 + raw / 512        # 0 = 23 degC, 1/512 K per LSB


def start(bus):
    chip = bus.read_byte_data(ADDRESS, CHIP_ID)
    if chip != 0xD1:
        raise SystemExit(f'chip ID 0x{chip:02X} at 0x{ADDRESS:02X}, expected 0xD1: not a BMI160')
    bus.write_byte_data(ADDRESS, CMD, SOFT_RESET)
    time.sleep(0.1)
    bus.write_byte_data(ADDRESS, CMD, ACC_NORMAL)
    time.sleep(0.01)             # accel start-up 3.8 ms
    bus.write_byte_data(ADDRESS, CMD, GYR_NORMAL)
    time.sleep(0.1)              # gyro start-up 55 ms
    bus.write_byte_data(ADDRESS, ACC_RANGE, ACC_2G)
    bus.write_byte_data(ADDRESS, GYR_RANGE, GYR_2000)
    status = bus.read_byte_data(ADDRESS, PMU_STATUS)
    accel_mode, gyro_mode = status >> 4 & 3, status >> 2 & 3
    error = bus.read_byte_data(ADDRESS, ERR_REG)
    print(f'BMI160 found at 0x{ADDRESS:02X}: accel mode {accel_mode}, gyro mode {gyro_mode} '
          f'(1 = normal), error register 0x{error:02X}')
    if (accel_mode, gyro_mode) != (1, 1) or error:
        raise SystemExit('the sensor did not start: check its power and wiring')


def still_check(bus):
    print(f'\nKeep the robot still for {STILL_TIME:.0f} s...')
    gyro, gravity = [], []
    end = time.monotonic() + STILL_TIME
    while time.monotonic() < end:
        g, a = read_motion(bus)
        gyro.append(g)
        gravity.append(math.sqrt(sum(v * v for v in a)))
        time.sleep(0.01)
    offset = [statistics.mean(axis) for axis in zip(*gyro)]
    noise = [statistics.stdev(axis) for axis in zip(*gyro)]
    g_mean = statistics.mean(gravity)
    _, a = read_motion(bus)
    for name, o, n in zip('xyz', offset, noise):
        flag = '' if abs(o) <= 3 else '   <-- above the datasheet +-3 deg/s'
        print(f'  gyro {name}: offset {o:+6.2f} deg/s, noise {n:5.3f} deg/s{flag}')
    flag = '' if abs(g_mean - 1) <= 0.05 else '   <-- expected about 1.00 g'
    print(f'  gravity: {g_mean:.3f} g{flag}')
    print(f'  accel z: {a[2]:+.2f} g -> chip faces {"UP" if a[2] > 0 else "DOWN"} '
          '(face down flips the sign of the z rate)')
    print(f'  temperature: {read_temperature(bus):.1f} degC')
    return offset[2]


def turn_check(bus, z_offset):
    print('\nNow turn the robot by hand. Ctrl-C to stop.')
    turned, last, shown = 0.0, time.monotonic(), 0.0
    try:
        while True:
            g, _ = read_motion(bus)
            now = time.monotonic()
            rate = g[2] - z_offset
            turned += rate * (now - last)
            last = now
            if now - shown >= 0.2:
                print(f'  z rate {rate:+7.2f} deg/s   turned {turned:+8.1f} deg')
                shown = now
            time.sleep(0.005)
    except KeyboardInterrupt:
        print(f'\nTotal turned: {turned:+.1f} deg (left turns are positive)')


def main():
    with SMBus(BUS) as bus:
        start(bus)
        turn_check(bus, still_check(bus))


if __name__ == '__main__':
    main()
