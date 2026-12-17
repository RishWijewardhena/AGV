"""JK BMS over Bluetooth: protocol, background reader and start-up. Python 3.8+, needs only bleak.

Setup:
    pip install bleak                                     (Windows)
    sudo apt install python3-bleak python3-tk             (Raspberry Pi / Ubuntu)

Run:
    python3 jk_bms.py                       # live window (jk_bms_gui.py), finds the BMS by itself
    python3 jk_bms.py 28:D4:1E:DC:35:85     # live window, known address (our test BMS)
    python3 jk_bms.py --demo                # live window with made-up data, no BMS needed
    python3 jk_bms.py --cli                 # text in the terminal instead (works over SSH, no screen)
    python3 jk_bms.py --scan                # only list nearby Bluetooth devices

--cli also takes an address or --demo. Before running: close the JK app on your phone
(one connection at a time) and switch the BMS on.

Protocol: JK "JK02" over BLE service FFE0 / characteristic FFE1.
Frame layout and offsets follow the open-source aiobmsble Jikong driver (Apache-2.0).
"""
import asyncio
import math
import queue
import random
import sys
import threading
import time

from bleak import BleakClient, BleakScanner

JK_SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb"
JK_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"
JK_MANUFACTURER_ID = 0x0B65                   # 2917, seen in the real BMS advertisement
HEAD_RSP = bytes.fromhex("55aaeb90")          # start of every BMS reply
HEAD_CMD = bytes.fromhex("aa5590eb")          # start of every command
READY_MSG = HEAD_CMD + bytes([0xC8, 0x01, 0x01]) + bytes(12) + bytes([0x44])
AT_MSG = b"AT\r\n"                            # noise sent by the BLE module
FRAME_LEN = 300

READ_EVERY_S = 1.0
RETRY_S = 3.0
DISCONNECT_WAIT_S = 3.0                       # on exit: time the worker gets to disconnect from the BMS


def make_cmd(cmd):
    """20-byte command: header, cmd, length 0, 13 zero bytes, checksum."""
    frame = HEAD_CMD + bytes([cmd, 0]) + bytes(13)
    return frame + bytes([sum(frame) & 0xFF])


def u(data, pos, size, signed=False):
    return int.from_bytes(data[pos:pos + size], "little", signed=signed)


def ascii_str(b):
    s = b.decode("ascii", errors="ignore")
    out = ""
    for c in s:
        if not c.isprintable():
            break
        out += c
    return out.strip()


class JKReader:
    def __init__(self):
        self.buf = bytearray()
        self.frames = {}                 # frame type -> latest valid 300-byte frame
        self.events = {}                 # frame type -> asyncio.Event
        self.ready = False

    def _event(self, ftype):
        if ftype not in self.events:
            self.events[ftype] = asyncio.Event()
        return self.events[ftype]

    def on_notify(self, _sender, data):
        data = bytes(data)
        if data.startswith(AT_MSG):
            data = data[len(AT_MSG):]
        if not data:
            return
        if data.startswith(HEAD_RSP) or data.startswith(HEAD_CMD):
            self.buf = bytearray()       # a new message starts
        elif not (self.buf.startswith(HEAD_RSP) or self.buf.startswith(HEAD_CMD)):
            return                       # ignore stray data
        self.buf.extend(data)
        self._process()

    def _process(self):
        while self.buf:
            if self.buf.startswith(HEAD_CMD):            # 20-byte "BMS ready" message
                if len(self.buf) < len(READY_MSG):
                    return
                if bytes(self.buf[:len(READY_MSG)]) == READY_MSG:
                    self.ready = True
                del self.buf[:len(READY_MSG)]
            elif self.buf.startswith(HEAD_RSP):          # 300-byte data frame
                if len(self.buf) < FRAME_LEN:
                    return
                frame = bytes(self.buf[:FRAME_LEN])
                del self.buf[:FRAME_LEN]
                if sum(frame[:-1]) & 0xFF != frame[-1]:
                    print("  (checksum error, frame ignored)")
                    continue
                ftype = frame[4]
                self.frames[ftype] = frame
                self._event(ftype).set()
            elif self.buf.startswith(AT_MSG):
                del self.buf[:len(AT_MSG)]
            else:
                self.buf = bytearray()
                return

    async def wait_frame(self, ftype, timeout=8.0):
        ev = self._event(ftype)
        ev.clear()
        await asyncio.wait_for(ev.wait(), timeout)
        return self.frames[ftype]


def firmware_major(sw_version):
    """Leading digits of the firmware version, e.g. "11.XW_S11.26" -> 11."""
    lead = ""
    for c in sw_version:
        if not c.isdigit():
            break
        lead += c
    return int(lead) if lead else 0


def decode_info(f):
    return {
        "model": ascii_str(f[6:22]),
        "hw_version": ascii_str(f[22:30]),
        "sw_version": ascii_str(f[30:38]),
        "name": ascii_str(f[46:62]),
        "serial": ascii_str(f[86:94]),
    }


def temp_positions(sw):
    v11 = [(0, 144, "MOSFET"), (1, 162, "T1"), (2, 164, "T2"), (3, 254, "MOSFET2")]
    if sw >= 14:
        return v11 + [(4, 256, "T3"), (5, 258, "T4")]
    if sw >= 11:
        return v11
    return [(0, 130, "T1"), (1, 132, "T2"), (2, 134, "MOSFET")]


def decode_cells(f, sw):
    o = 0 if sw >= 11 else -32          # older firmware (JK02_24S) is shifted by 32 bytes
    h = o // 2
    cell_count = bin(u(f, 70 + h, 4)).count("1")
    cells = []
    for i in range(cell_count):
        v = u(f, 6 + 2 * i, 2)
        if v:
            cells.append(v / 1000)
    problem = u(f, 166 + o, 4)
    problem = (problem >> 16) if o else (problem & 0xFFFF)
    mask = f[214 + o]
    temps = []
    for idx, pos, name in temp_positions(sw):
        raw = u(f, pos, 2, signed=True)
        if mask & (1 << idx) and raw != -2000:
            temps.append((name, raw / 10))
    return {
        "voltage": u(f, 150 + o, 4) / 1000,
        "current": u(f, 158 + o, 4, signed=True) / 1000,
        "problem_code": problem,
        "balance_current": u(f, 170 + o, 2, signed=True) / 1000,
        "balancer": f[172 + o],
        "soc": f[173 + o],
        "remaining_ah": u(f, 174 + o, 4) / 1000,
        "capacity_ah": u(f, 178 + o, 4) // 1000,
        "cycles": u(f, 182 + o, 4),
        "soh": f[190 + o],
        "chg_mosfet": bool(f[198 + o]),
        "dsg_mosfet": bool(f[199 + o]),
        "delta_v": u(f, 76 + h, 2) / 1000,
        "cells": cells,
        "temps": temps,
    }


def is_jk(adv):
    """JK advertises service FFE0 and/or manufacturer id 0x0B65 (seen on the real BMS)."""
    return JK_SERVICE in [x.lower() for x in adv.service_uuids] or JK_MANUFACTURER_ID in adv.manufacturer_data


# ================================================================ Bluetooth worker (background thread)
class BmsWorker(threading.Thread):
    """Reads the BMS once a second and puts ("status" | "info" | "reading", data) on a queue.

    It reconnects by itself if the BMS goes away. stop() disconnects it cleanly.
    """

    def __init__(self, out_q, address=None, demo=False):
        super().__init__(daemon=True)
        self.q, self.address, self.demo = out_q, address, demo
        self.loop = self.task = None

    def post(self, kind, data):
        self.q.put((kind, data))

    def status(self, state, text):
        self.post("status", (state, text))   # the main thread prints it, so lines never interleave

    def run(self):
        try:
            asyncio.run(self.main())
        except asyncio.CancelledError:          # stop() was called
            pass

    async def main(self):
        self.loop, self.task = asyncio.get_running_loop(), asyncio.current_task()
        await (self.demo_loop() if self.demo else self.ble_loop())

    def stop(self):
        """Called from another thread. Cancelling leaves 'async with BleakClient', which disconnects."""
        if self.task:
            self.loop.call_soon_threadsafe(self.task.cancel)

    async def find(self):
        if self.address:
            return await BleakScanner.find_device_by_address(self.address, timeout=10)
        found = await BleakScanner.discover(timeout=8, return_adv=True)
        best = None
        for dev, adv in found.values():
            if is_jk(adv) and (best is None or adv.rssi > best[1]):
                best = (dev, adv.rssi)
        return best[0] if best else None

    async def session(self, dev):
        reader = JKReader()
        lost = asyncio.Event()
        async with BleakClient(dev, disconnected_callback=lambda _c: lost.set()) as client:
            char = None
            for service in client.services:
                for ch in service.characteristics:
                    if ch.uuid.lower() == JK_CHAR and "notify" in ch.properties:
                        char = ch
            if char is None:
                raise RuntimeError("characteristic FFE1 not found - not a JK BMS?")
            with_response = "write-without-response" not in char.properties
            await client.start_notify(char, reader.on_notify)
            await client.write_gatt_char(char, make_cmd(0x97), response=with_response)
            info = decode_info(await reader.wait_frame(0x03))
            sw = firmware_major(info["sw_version"])
            info.update(address=dev.address)
            self.post("info", info)
            for _ in range(50):                    # up to 5 s for the "ready" message
                if reader.ready:
                    break
                await asyncio.sleep(0.1)
            self.status("live", f"Connected to {info['name'] or dev.address}")
            while not lost.is_set():
                started = time.monotonic()
                await client.write_gatt_char(char, make_cmd(0x96), response=with_response)
                frame = await reader.wait_frame(0x02, timeout=5)
                self.post("reading", decode_cells(frame, sw))
                await asyncio.sleep(max(0.0, READ_EVERY_S - (time.monotonic() - started)))
        raise RuntimeError("Bluetooth connection lost")

    async def ble_loop(self):
        while True:
            try:
                self.status("searching", "Searching for the BMS (close the phone app)...")
                dev = await self.find()
                if dev is None:
                    self.status("offline", "BMS not found - is it on, in range, phone app closed?")
                    await asyncio.sleep(RETRY_S)
                    continue
                self.address = self.address or dev.address   # stay with the same BMS
                self.status("connecting", f"Connecting to {dev.name or dev.address}...")
                await self.session(dev)
            except Exception as e:                            # any Bluetooth error: show it, retry
                msg = "no reply from the BMS" if isinstance(e, asyncio.TimeoutError) else (str(e) or type(e).__name__)
                self.status("offline", f"Lost the BMS: {msg}. Retrying...")
                await asyncio.sleep(RETRY_S)

    async def demo_loop(self):
        """Made-up readings so the window can be checked without a BMS."""
        self.post("info", {"model": "DEMO (no BMS)", "hw_version": "-", "sw_version": "20.29",
                           "name": "demo-pack", "serial": "DEMO", "address": "-"})
        self.status("live", "Demo data - no BMS connected")
        soc, t0 = 95.0, time.time()
        while True:
            t = time.time() - t0
            cur = -12 * max(0.0, math.sin(t / 20)) + (4 if math.sin(t / 47) > 0.8 else 0) + random.uniform(-0.2, 0.2)
            soc = max(5.0, min(100.0, soc + cur * READ_EVERY_S / 3600 / 15 * 100))
            base = 3.3 + 0.9 * soc / 100 + cur * 0.004
            cells = [round(base + random.uniform(-0.004, 0.004) + (0.012 if i == 4 else 0), 3) for i in range(7)]
            heat = abs(cur) * 0.4
            spread = max(cells) - min(cells)
            self.post("reading", {
                "voltage": sum(cells), "current": cur, "problem_code": 0,
                "balance_current": 0.06 if spread > 0.01 else 0.0, "balancer": int(spread > 0.01),
                "soc": round(soc), "remaining_ah": 15 * soc / 100, "capacity_ah": 15, "cycles": 0, "soh": 100,
                "chg_mosfet": True, "dsg_mosfet": True, "delta_v": spread, "cells": cells,
                "temps": [("MOSFET", 26 + heat), ("T2", 25 + heat * 0.5), ("MOSFET2", 26.2 + heat)],
            })
            await asyncio.sleep(READ_EVERY_S)


# ================================================================ text mode
def show(d):
    print("-" * 60)
    print(f"Pack voltage : {d['voltage']:.3f} V")
    print(f"Current      : {d['current']:.3f} A   (+ charging / - discharging)")
    print(f"Power        : {d['voltage'] * d['current']:.1f} W")
    print(f"SOC / SOH    : {d['soc']} % / {d['soh']} %")
    print(f"Remaining    : {d['remaining_ah']:.2f} Ah of {d['capacity_ah']} Ah   cycles {d['cycles']}")
    print(f"Charge MOSFET: {'ON' if d['chg_mosfet'] else 'OFF'}   "
          f"Discharge MOSFET: {'ON' if d['dsg_mosfet'] else 'OFF'}")
    print(f"Balancer     : {'active' if d['balancer'] else 'off'}   {d['balance_current']:.3f} A")
    if d["temps"]:
        print("Temperatures : " + ", ".join(f"{n} {t:.1f} C" for n, t in d["temps"]))
    cells = d["cells"]
    print(f"Cells ({len(cells)}), spread {d['delta_v']:.3f} V:")
    for i in range(0, len(cells), 4):
        print("   " + "   ".join(f"C{i + j + 1:02d} {v:.3f} V" for j, v in enumerate(cells[i:i + 4])))
    if d["problem_code"]:
        print(f"!! BMS problem code: {d['problem_code']:#06x}")


async def scan():
    """List every nearby Bluetooth device, strongest first, and mark the JK BMS."""
    print("Scanning for 10 seconds...")
    found = await BleakScanner.discover(timeout=10, return_adv=True)
    for dev, adv in sorted(found.values(), key=lambda x: -x[1].rssi):
        print(f"  {dev.address}  rssi {adv.rssi:4d}  name {dev.name or '-'}{'  <-- JK BMS' if is_jk(adv) else ''}")


def cli(address=None, demo=False):
    """Print every reading in the terminal. Ctrl+C disconnects and stops."""
    q = queue.Queue()
    worker = BmsWorker(q, address, demo)
    worker.start()
    try:
        while True:
            try:
                kind, data = q.get(timeout=0.5)           # a timeout, so Ctrl+C also works on Windows
            except queue.Empty:
                continue
            if kind == "status":
                print(f"[{data[0]}] {data[1]}")
            elif kind == "info":
                sw = firmware_major(data["sw_version"])
                print("Device info:", data)
                print(f"Firmware major version {sw} -> {'JK02_32S' if sw >= 11 else 'JK02_24S'} layout")
            elif kind == "reading":
                show(data)
    except KeyboardInterrupt:
        print("\nDisconnecting...")
        worker.stop()
        worker.join(DISCONNECT_WAIT_S)


if __name__ == "__main__":
    argv = sys.argv[1:]
    addr = next((a for a in argv if not a.startswith("--")), None)
    if "--scan" in argv:
        try:
            asyncio.run(scan())
        except KeyboardInterrupt:
            print("\nStopped.")
    elif "--cli" in argv:
        cli(addr, demo="--demo" in argv)
    else:                                            # default: the live window
        import jk_bms_gui
        jk_bms_gui.run(address=addr, demo="--demo" in argv)
