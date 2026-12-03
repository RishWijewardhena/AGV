#!/usr/bin/env python3
"""Check the four URM09 ultrasonic sensors on the Pi's I2C bus 1 (no ROS).

    python3 check_ultrasonic.py                 # all four
    python3 check_ultrasonic.py rear_right      # one or more corners

The sensors are put in passive mode and triggered one at a time, so they never hear each
other's echoes. Cover one sensor with a hand: only its reading should drop. Ctrl-C stops.
Registers: DFRobot SEN0304 wiki (0x03/0x04 distance in cm, 0x07 config, 0x08 command).
"""

import sys
import time

from smbus2 import SMBus

BUS = 1
SENSORS = {'front_left': 0x11, 'front_right': 0x12, 'rear_left': 0x13, 'rear_right': 0x14}
CONFIG, COMMAND, DISTANCE = 0x07, 0x08, 0x03
PASSIVE = 0x20      # bit 7 = 0: measure only when triggered (V1.0: bits 5-4 = 500 cm range)
MEASURE = 0x01
ECHO_WAIT = 0.05    # s; a measurement takes up to about 40 ms


def distance_cm(bus, address):
    bus.write_byte_data(address, COMMAND, MEASURE)
    time.sleep(ECHO_WAIT)
    return bus.read_byte_data(address, DISTANCE) << 8 | bus.read_byte_data(address, DISTANCE + 1)


def main():
    names = sys.argv[1:] or list(SENSORS)
    unknown = [n for n in names if n not in SENSORS]
    if unknown:
        sys.exit(f'unknown corner {unknown}; choose from {list(SENSORS)}')

    with SMBus(BUS) as bus:
        for name in names:
            try:
                bus.write_byte_data(SENSORS[name], CONFIG, PASSIVE)
                print(f'{name:12s} 0x{SENSORS[name]:02X}  found')
            except OSError:
                print(f'{name:12s} 0x{SENSORS[name]:02X}  NO REPLY: check its wiring and address')
        print('Ctrl-C to stop\n')
        try:
            while True:
                readings = []
                for name in names:
                    try:
                        cm = distance_cm(bus, SENSORS[name])
                        # Outside 2-500 cm (e.g. no echo) the register value is not documented.
                        raw = '' if 2 <= cm <= 500 else f' (raw 0x{cm:04X}, outside 2-500)'
                        readings.append(f'{name} {cm:5d} cm{raw}')
                    except OSError:
                        readings.append(f'{name} no reply')
                print('   '.join(readings))
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
