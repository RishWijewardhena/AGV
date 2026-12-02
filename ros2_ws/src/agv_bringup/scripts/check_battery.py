#!/usr/bin/env python3
"""Check the battery voltage through the ADS1115 ADC on the Pi's I2C bus 1 (no ROS).

    python3 check_battery.py

Twice a second, converts each input A0-A3 once (single-shot, A0 = battery through the R1/R2
divider on the I/O PCB, see PCB/README.md) and prints its voltage and raw value. The battery
voltage is A0 x 11; compare it with a multimeter. A1-A3 are unconnected and drift. The
settings read back from the chip are checked on every conversion. Ctrl-C stops.
Settings are the Adafruit ADS1x15 library's defaults: +-4.096 V, 128 samples/s, single-shot.
"""

import time

from smbus2 import SMBus

BUS, ADDRESS = 1, 0x48          # ADDR tied to GND
CONVERSION, CONFIG = 0x00, 0x01
START = 0x8000                  # OS: start one conversion; reads back 1 when it is done
SETTINGS = 0x0383               # +-4.096 V, single-shot, 128 samples/s, comparator off
INPUTS = {'A0': 0x4000, 'A1': 0x5000, 'A2': 0x6000, 'A3': 0x7000}   # each against GND
VOLTS_PER_LSB = 4.096 / 32768
DIVIDER = (100e3 + 10e3) / 10e3  # (R1 + R2) / R2: 100 kOhm and 10 kOhm


def read_word(bus, register):
    high, low = bus.read_i2c_block_data(ADDRESS, register, 2)
    return high << 8 | low       # the ADS1115 sends the high byte first


def convert(bus, mux):
    """One single-shot conversion of one input: the raw signed value."""
    config = START | mux | SETTINGS
    bus.write_i2c_block_data(ADDRESS, CONFIG, [config >> 8, config & 0xFF])
    for _ in range(20):          # a conversion takes about 8 ms at 128 samples/s
        time.sleep(0.002)
        readback = read_word(bus, CONFIG)
        if readback & START:
            break
    else:
        raise OSError('the ADS1115 did not finish a conversion')
    if readback & 0x7FFF != config & 0x7FFF:
        raise OSError(f'the ADS1115 did not take the settings: wrote 0x{config:04X}, '
                      f'read back 0x{readback:04X}')
    raw = read_word(bus, CONVERSION)
    return raw - 0x10000 if raw & 0x8000 else raw


def main():
    with SMBus(BUS) as bus:
        print(f'ADS1115 at 0x{ADDRESS:02X}, battery = A0 x {DIVIDER:.0f}. Ctrl-C to stop.')
        try:
            while True:
                raw = {name: convert(bus, mux) for name, mux in INPUTS.items()}
                inputs = '  '.join(f'{name} {r * VOLTS_PER_LSB:6.3f} V ({r:6d})'
                                   for name, r in raw.items())
                print(f'battery {raw["A0"] * VOLTS_PER_LSB * DIVIDER:6.2f} V | {inputs}')
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
