#!/usr/bin/env python3
"""Bench step test for the ZLAC8015D speed response (no ROS). WHEELS LIFTED.

Prints the driver's speed-loop registers, then commands a series of speed steps to both
motors and measures how fast each wheel follows: the delay to 10, 50 and 90 % of each step
and the overshoot. ``--set`` changes registers for this run only: nothing is stored in the
driver's EEPROM (register 0x2010 is refused), so a power cycle restores its own values.

Stop the ROS driver first; only one program may own the port. From ros2_ws:

    source install/setup.bash
    python3 src/zlac8015d_driver/scripts/step_test.py
    python3 src/zlac8015d_driver/scripts/step_test.py --set 0x2037=100 --set 0x2067=100

Registers: RS485 manual v1.06 (docs/ZLAC8015D V4 English version).
"""

import argparse
import csv
import time

from zlac8015d_driver.modbus import Zlac8015d

REGISTERS = [   # (left, right or None, name)
    (0x2022, None, 'speed resolution (1 = 1 r/min, 10 = 0.1 r/min)'),
    (0x2023, None, 'velocity overshoot (0 off, 1 on)'),
    (0x2080, 0x2081, 'acceleration time (ms)'),
    (0x2082, 0x2083, 'deceleration time (ms)'),
    (0x2037, 0x2067, 'velocity smoothing factor'),
    (0x203C, 0x206C, 'velocity loop Kp'),
    (0x203D, 0x206D, 'velocity loop Ki'),
    (0x203E, 0x206E, 'velocity loop Kf'),
    (0x2038, 0x2068, 'current loop Kp'),
    (0x2039, 0x2069, 'current loop Ki'),
    (0x203A, 0x206A, 'feedforward output smoothing'),
    (0x203B, 0x206B, 'torque output smoothing'),
]
STORE = 0x2010           # writing 1 here saves to EEPROM: never done by this script
PERIOD = 0.02            # s per cycle (50 Hz, as the ROS driver)
LEVELS = (0.1, 0.5, 0.9)


def register(text):
    address, value = text.split('=')
    address, value = int(address, 0), int(value, 0)
    if address == STORE:
        raise argparse.ArgumentTypeError('0x2010 would save to EEPROM; not allowed here')
    return address, value


def show(bus, title):
    print(title)
    for left, right, name in REGISTERS:
        values = [bus.read(left, 1)[0]] + ([bus.read(right, 1)[0]] if right else [])
        where = f'0x{left:04X}' + (f'/0x{right:04X}' if right else '')
        print(f'  {where:14s} {name:48s} {" / ".join(str(v) for v in values)}')


def run(bus, steps, hold):
    """Command each speed for ``hold`` s; return rows (t, target, left, right) in r/min."""
    rows = []
    start = time.monotonic()
    tick = start
    for target in steps:
        end = tick + hold
        while tick < end:
            bus.set_rpm(target, target)
            feedback = bus.feedback()
            if any(feedback.faults):
                raise IOError(f'driver fault {feedback.faults}')
            rows.append((time.monotonic() - start, target, *feedback.rpm))
            tick += PERIOD
            time.sleep(max(0.0, tick - time.monotonic()))
    return rows


def analyse(rows, steps, hold):
    """Per step and wheel: time to 10/50/90 % of the change, overshoot, mean of the last 0.3 s.

    The driver reports each motor's speed in that motor's own direction, as the target.
    """
    print('\nstep (r/min)  wheel    10 %     50 %     90 %  overshoot   final')
    for i in range(1, len(steps)):
        before, after = steps[i - 1], steps[i]
        if before == after:
            continue
        t0 = i * hold
        part = [r for r in rows if t0 <= r[0] < t0 + hold]
        for column, wheel in ((2, 'left'), (3, 'right')):
            done = [((r[column] - before) / (after - before), r[0] - t0) for r in part]
            times = []
            for level in LEVELS:
                hit = next((t for f, t in done if f >= level), None)
                times.append(f'{hit * 1000:5.0f} ms' if hit is not None else '   never')
            tail = [r[column] for r in part if r[0] >= t0 + hold - 0.3]
            overshoot = max(f for f, _ in done) - 1
            print(f'{before:4d} -> {after:<4d}  {wheel:5s} {" ".join(times)}  '
                  f'{overshoot * 100:6.0f} %  {sum(tail) / len(tail):+6.1f}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--port', default='/dev/zlac')
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--node-id', type=int, default=1)
    parser.add_argument('--steps', default='0,20,25,20,0',
                        help='target speeds in r/min (default: %(default)s)')
    parser.add_argument('--hold', type=float, default=1.5, help='s at each speed')
    parser.add_argument('--ramp', type=int, default=500, help='accel and decel time (ms)')
    parser.add_argument('--set', type=register, action='append', default=[],
                        metavar='ADDR=VALUE', help='write a register for this run only')
    parser.add_argument('--csv', help='save every sample to this file')
    args = parser.parse_args()
    steps = [int(s) for s in args.steps.split(',')]
    if max(abs(s) for s in steps) > 60:
        parser.error('keep bench steps within 60 r/min')

    bus = Zlac8015d.open(args.port, args.baudrate, args.node_id)
    try:
        bus.configure(500, args.ramp, args.ramp)   # velocity mode, disabled; 0.5 s watchdog
        for address, value in args.set:
            bus.write(address, value)
            if bus.read(address, 1)[0] != value & 0xFFFF:
                raise IOError(f'0x{address:04X} did not keep {value}')
        show(bus, 'Driver settings for this run (RAM only):')
        input('\nWheels lifted and clear? Press Enter to run, Ctrl-C to stop. ')
        bus.enable()
        rows = run(bus, steps, args.hold)
    finally:
        try:
            bus.set_rpm(0, 0)
            bus.disable()
        finally:
            bus.close()
    analyse(rows, steps, args.hold)
    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            csv.writer(f).writerows([('t', 'target', 'left', 'right'), *rows])
        print(f'\nsamples saved to {args.csv}')


if __name__ == '__main__':
    main()
