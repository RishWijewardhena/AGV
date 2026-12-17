#!/usr/bin/env python3
"""JK BMS bench monitor (no ROS): live window, text in the terminal, or a Bluetooth scan.

Stop the jk_bms ROS node and close the JK phone app first: the BMS accepts only one
Bluetooth connection. Needs bleak (Pi: sudo apt install python3-bleak python3-tk;
Windows: pip install bleak). It runs from the source tree, so ROS need not be sourced:

    python3 bms_monitor.py                       # live window, finds the BMS by itself
    python3 bms_monitor.py 28:D4:1E:DC:35:85     # live window, known address (our test BMS)
    python3 bms_monitor.py --demo                # live window with made-up data, no BMS needed
    python3 bms_monitor.py --cli                 # text in the terminal (works over SSH)
    python3 bms_monitor.py --scan                # only list nearby Bluetooth devices

--cli also takes an address or --demo. Ctrl+C stops it and disconnects.
"""

import asyncio
from pathlib import Path
import queue
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # jk_bms_driver, unsourced

from bleak import BleakScanner  # noqa: E402
from jk_bms_driver.jk_bms import (BmsWorker, DISCONNECT_WAIT_S, firmware_major,  # noqa: E402
                                  is_jk)


def show(d):
    print('-' * 60)
    print(f"Pack voltage : {d['voltage']:.3f} V")
    print(f"Current      : {d['current']:.3f} A   (+ charging / - discharging)")
    print(f"Power        : {d['voltage'] * d['current']:.1f} W")
    print(f"SOC / SOH    : {d['soc']} % / {d['soh']} %")
    print(f"Remaining    : {d['remaining_ah']:.2f} Ah of {d['capacity_ah']} Ah   "
          f"cycles {d['cycles']}")
    print(f"Charge MOSFET: {'ON' if d['chg_mosfet'] else 'OFF'}   "
          f"Discharge MOSFET: {'ON' if d['dsg_mosfet'] else 'OFF'}")
    print(f"Balancer     : {'active' if d['balancer'] else 'off'}   {d['balance_current']:.3f} A")
    if d['temps']:
        print('Temperatures : ' + ', '.join(f'{n} {t:.1f} C' for n, t in d['temps']))
    cells = d['cells']
    print(f"Cells ({len(cells)}), spread {d['delta_v']:.3f} V:")
    for i in range(0, len(cells), 4):
        row = enumerate(cells[i:i + 4], start=i + 1)
        print('   ' + '   '.join(f'C{n:02d} {v:.3f} V' for n, v in row))
    if d['problem_code']:
        print(f"!! BMS problem code: {d['problem_code']:#06x}")


async def scan():
    """List every nearby Bluetooth device, strongest first, and mark the JK BMS."""
    print('Scanning for 10 seconds...')
    found = await BleakScanner.discover(timeout=10, return_adv=True)
    for dev, adv in sorted(found.values(), key=lambda x: -x[1].rssi):
        mark = '  <-- JK BMS' if is_jk(adv) else ''
        print(f"  {dev.address}  rssi {adv.rssi:4d}  name {dev.name or '-'}{mark}")


def cli(address=None, demo=False):
    """Print every reading in the terminal. Ctrl+C disconnects and stops."""
    q = queue.Queue()
    worker = BmsWorker(q, address, demo)
    worker.start()
    try:
        while True:
            try:
                kind, data = q.get(timeout=0.5)           # a timeout, so Ctrl+C works on Windows
            except queue.Empty:
                continue
            if kind == 'status':
                print(f'[{data[0]}] {data[1]}')
            elif kind == 'info':
                sw = firmware_major(data['sw_version'])
                print('Device info:', data)
                layout = 'JK02_32S' if sw >= 11 else 'JK02_24S'
                print(f'Firmware major version {sw} -> {layout} layout')
            elif kind == 'reading':
                show(data)
    except KeyboardInterrupt:
        print('\nDisconnecting...')
        worker.stop()
        worker.join(DISCONNECT_WAIT_S)


if __name__ == '__main__':
    argv = sys.argv[1:]
    addr = next((a for a in argv if not a.startswith('--')), None)
    if '--scan' in argv:
        try:
            asyncio.run(scan())
        except KeyboardInterrupt:
            print('\nStopped.')
    elif '--cli' in argv:
        cli(addr, demo='--demo' in argv)
    else:                                            # default: the live window
        import jk_bms_gui
        jk_bms_gui.run(address=addr, demo='--demo' in argv)
