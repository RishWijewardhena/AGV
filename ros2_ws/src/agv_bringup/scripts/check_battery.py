#!/usr/bin/env python3
"""Check the battery voltage through the ADS1115 ADC on the Pi's I2C bus 1 (no ROS).

    python3 check_battery.py

Reads A0 in single-shot mode twice a second and scales it by the R1/R2 divider on the I/O PCB
(PCB/README.md). Compare the battery voltage with a multimeter. Ctrl-C stops.
"""

import time

from smbus2 import SMBus

BUS, ADDRESS = 1, 0x48          # ADDR tied to GND
CONVERSION, CONFIG = 0x00, 0x01
# Start one conversion: A0 against GND, +-4.096 V range, single-shot, 128 samples/s,
# comparator off.
SINGLE_A0 = 0xC383
VOLTS_PER_LSB = 4.096 / 32768
DIVIDER = (100e3 + 10e3) / 10e3  # (R1 + R2) / R2: 100 kOhm and 10 kOhm


def read_a0(bus):
    bus.write_i2c_block_data(ADDRESS, CONFIG, [SINGLE_A0 >> 8, SINGLE_A0 & 0xFF])
    for _ in range(20):          # a conversion takes about 8 ms at 128 samples/s
        time.sleep(0.002)
        high, _ = bus.read_i2c_block_data(ADDRESS, CONFIG, 2)
        if high & 0x80:          # bit 15 set again: conversion done
            break
    else:
        raise OSError('the ADS1115 did not finish a conversion')
    high, low = bus.read_i2c_block_data(ADDRESS, CONVERSION, 2)
    raw = high << 8 | low        # big-endian, two's complement
    if raw & 0x8000:
        raw -= 0x10000
    return raw * VOLTS_PER_LSB


def main():
    with SMBus(BUS) as bus:
        print(f'ADS1115 at 0x{ADDRESS:02X}, divider x{DIVIDER:.0f}. Ctrl-C to stop.')
        try:
            while True:
                a0 = read_a0(bus)
                print(f'A0 {a0:6.3f} V   battery {a0 * DIVIDER:6.2f} V')
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
