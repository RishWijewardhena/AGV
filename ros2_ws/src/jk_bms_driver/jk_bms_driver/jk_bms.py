"""JK BMS over Bluetooth: the JK02 protocol and a background reader (no ROS, needs only bleak).

Shared by the ROS node and the bench monitor (scripts/bms_monitor.py). Python 3.8+.

Protocol: JK "JK02" over BLE service FFE0 / characteristic FFE1. Frame layout and offsets
follow the open-source aiobmsble Jikong driver (Apache-2.0). Firmware 11 and newer uses the
JK02_32S layout; older firmware (JK02_24S) is shifted by 32 bytes.
"""

import asyncio
import math
import random
import threading
import time

from bleak import BleakClient, BleakScanner

JK_SERVICE = '0000ffe0-0000-1000-8000-00805f9b34fb'
JK_CHAR = '0000ffe1-0000-1000-8000-00805f9b34fb'
JK_MANUFACTURER_ID = 0x0B65                   # 2917, seen in the real BMS advertisement
HEAD_RSP = bytes.fromhex('55aaeb90')          # start of every BMS reply
HEAD_CMD = bytes.fromhex('aa5590eb')          # start of every command
READY_MSG = HEAD_CMD + bytes([0xC8, 0x01, 0x01]) + bytes(12) + bytes([0x44])
AT_MSG = b'AT\r\n'                            # noise sent by the BLE module
FRAME_LEN = 300
CMD_INFO, CMD_CELLS = 0x97, 0x96              # requests
FRAME_CELLS, FRAME_INFO = 0x02, 0x03          # reply frame types

READ_EVERY_S = 1.0
RETRY_S = 3.0
CONNECT_TIMEOUT_S = 30.0                      # s per link attempt (bleak's default is 10)
INFO_TIMEOUT_S = 8.0                          # s for the device-info reply after connecting
READ_TIMEOUT_S = 5.0                          # s for each cell-info reply
DISCONNECT_WAIT_S = 3.0                       # on exit: time the worker gets to disconnect


def make_cmd(cmd):
    """20-byte command: header, cmd, length 0, 13 zero bytes, checksum."""
    frame = HEAD_CMD + bytes([cmd, 0]) + bytes(13)
    return frame + bytes([sum(frame) & 0xFF])


def u(data, pos, size, signed=False):
    return int.from_bytes(data[pos:pos + size], 'little', signed=signed)


def ascii_str(b):
    """Text up to the first unprintable character."""
    out = ''
    for c in b.decode('ascii', errors='ignore'):
        if not c.isprintable():
            break
        out += c
    return out.strip()


class JKReader:
    """Joins BLE notifications into frames; wait_frame() returns the next one of a type."""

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
                    print('  (checksum error, frame ignored)')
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
    """Leading digits of the firmware version, e.g. '11.XW_S11.26' -> 11."""
    lead = ''
    for c in sw_version:
        if not c.isdigit():
            break
        lead += c
    return int(lead) if lead else 0


def decode_info(f):
    return {
        'model': ascii_str(f[6:22]),
        'hw_version': ascii_str(f[22:30]),
        'sw_version': ascii_str(f[30:38]),
        'name': ascii_str(f[46:62]),
        'serial': ascii_str(f[86:94]),
    }


def temp_positions(sw):
    """(mask bit, byte offset, name) of each temperature sensor for this firmware."""
    v11 = [(0, 144, 'MOSFET'), (1, 162, 'T1'), (2, 164, 'T2'), (3, 254, 'MOSFET2')]
    if sw >= 14:
        return v11 + [(4, 256, 'T3'), (5, 258, 'T4')]
    if sw >= 11:
        return v11
    return [(0, 130, 'T1'), (1, 132, 'T2'), (2, 134, 'MOSFET')]


def decode_cells(f, sw):
    """One cell-info frame as a dict. Current is + charging / - discharging."""
    o = 0 if sw >= 11 else -32          # older firmware (JK02_24S) is shifted by 32 bytes
    h = o // 2
    cell_count = bin(u(f, 70 + h, 4)).count('1')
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
        'voltage': u(f, 150 + o, 4) / 1000,
        'current': u(f, 158 + o, 4, signed=True) / 1000,
        'problem_code': problem,
        'balance_current': u(f, 170 + o, 2, signed=True) / 1000,
        'balancer': f[172 + o],
        'soc': f[173 + o],
        'remaining_ah': u(f, 174 + o, 4) / 1000,
        'capacity_ah': u(f, 178 + o, 4) // 1000,
        'cycles': u(f, 182 + o, 4),
        'soh': f[190 + o],
        'chg_mosfet': bool(f[198 + o]),
        'dsg_mosfet': bool(f[199 + o]),
        'delta_v': u(f, 76 + h, 2) / 1000,
        'cells': cells,
        'temps': temps,
    }


def is_jk(adv):
    """JK advertises service FFE0 and/or manufacturer id 0x0B65 (seen on the real BMS)."""
    return (JK_SERVICE in [x.lower() for x in adv.service_uuids]
            or JK_MANUFACTURER_ID in adv.manufacturer_data)


class BmsWorker(threading.Thread):
    """Reads the BMS once a second and puts ('status' | 'info' | 'reading', data) on a queue.

    It reconnects by itself if the BMS goes away. stop() disconnects it cleanly.
    """

    def __init__(self, out_q, address=None, demo=False, connect_timeout=CONNECT_TIMEOUT_S):
        super().__init__(daemon=True)
        self.q, self.address, self.demo = out_q, address, demo
        self.connect_timeout = connect_timeout
        self.loop = self.task = None
        self.stopping = False
        self.since, self.attempt = None, 0     # start of the current connection try, tries

    def post(self, kind, data):
        self.q.put((kind, data))

    def status(self, state, text):
        self.post('status', (state, text))   # the main thread prints it, so lines never interleave

    def run(self):
        try:
            asyncio.run(self.main())
        except asyncio.CancelledError:          # stop() was called
            pass

    async def main(self):
        self.loop, self.task = asyncio.get_running_loop(), asyncio.current_task()
        if not self.stopping:                    # stop() may come before the task existed
            await (self.demo_loop() if self.demo else self.ble_loop())

    def stop(self):
        """Call from another thread. Cancelling leaves 'async with BleakClient' (disconnects)."""
        self.stopping = True
        if self.task:
            try:
                self.loop.call_soon_threadsafe(self.task.cancel)
            except RuntimeError:                 # the loop has already finished
                pass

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
        client = BleakClient(dev, disconnected_callback=lambda _c: lost.set(),
                             timeout=self.connect_timeout)
        started = time.monotonic()
        try:
            await client.connect()
        except asyncio.TimeoutError:
            raise ConnectionError(f'connection timed out after '
                                  f'{time.monotonic() - started:.0f} s') from None
        try:
            char = None
            for service in client.services:
                for ch in service.characteristics:
                    if ch.uuid.lower() == JK_CHAR and 'notify' in ch.properties:
                        char = ch
            if char is None:
                raise RuntimeError('characteristic FFE1 not found - not a JK BMS?')
            with_response = 'write-without-response' not in char.properties
            await client.start_notify(char, reader.on_notify)
            await client.write_gatt_char(char, make_cmd(CMD_INFO), response=with_response)
            info = decode_info(await reader.wait_frame(FRAME_INFO, INFO_TIMEOUT_S))
            sw = firmware_major(info['sw_version'])
            info.update(address=dev.address)
            self.post('info', info)
            for _ in range(50):                    # up to 5 s for the "ready" message
                if reader.ready:
                    break
                await asyncio.sleep(0.1)
            self.status('live', f"Connected to {info['name'] or dev.address} after "
                                f'{time.monotonic() - self.since:.0f} s (attempt {self.attempt})')
            self.since = None                      # the next loss starts a new count
            while not lost.is_set():
                started = time.monotonic()
                await client.write_gatt_char(char, make_cmd(CMD_CELLS), response=with_response)
                frame = await reader.wait_frame(FRAME_CELLS, READ_TIMEOUT_S)
                self.post('reading', decode_cells(frame, sw))
                await asyncio.sleep(max(0.0, READ_EVERY_S - (time.monotonic() - started)))
        finally:
            await client.disconnect()              # also on stop(): the task's cancel lands here
        raise RuntimeError('Bluetooth connection lost')

    async def ble_loop(self):
        while True:
            if self.since is None:                 # a new connection starts
                self.since, self.attempt = time.monotonic(), 0
            self.attempt += 1
            try:
                self.status('searching', 'Searching for the BMS (close the phone app)...')
                dev = await self.find()
                if dev is None:
                    self.status('offline', 'BMS not found - is it on, in range, phone app closed?')
                    await asyncio.sleep(RETRY_S)
                    continue
                self.address = self.address or dev.address   # stay with the same BMS
                self.status('connecting', f'Connecting to {dev.name or dev.address}...')
                await self.session(dev)
            except Exception as e:                            # any Bluetooth error: show it, retry
                if isinstance(e, asyncio.TimeoutError):   # wait_frame: linked, but silent
                    msg = 'connected, but the BMS sent no data'
                else:
                    msg = str(e) or type(e).__name__
                if isinstance(e, ConnectionError):        # a link timeout: try again at once
                    self.status('offline', f'Lost the BMS: {msg}. Retrying now...')
                else:                                     # may fail at once: don't spin
                    self.status('offline', f'Lost the BMS: {msg}. Retrying...')
                    await asyncio.sleep(RETRY_S)

    async def demo_loop(self):
        """Made-up readings, so everything can be checked without a BMS."""
        self.post('info', {'model': 'DEMO (no BMS)', 'hw_version': '-', 'sw_version': '20.29',
                           'name': 'demo-pack', 'serial': 'DEMO', 'address': '-'})
        self.status('live', 'Demo data - no BMS connected')
        soc, t0 = 95.0, time.time()
        while True:
            t = time.time() - t0
            cur = (-12 * max(0.0, math.sin(t / 20)) + (4 if math.sin(t / 47) > 0.8 else 0)
                   + random.uniform(-0.2, 0.2))
            soc = max(5.0, min(100.0, soc + cur * READ_EVERY_S / 3600 / 15 * 100))
            base = 3.3 + 0.9 * soc / 100 + cur * 0.004
            cells = [round(base + random.uniform(-0.004, 0.004) + (0.012 if i == 4 else 0), 3)
                     for i in range(7)]
            heat = abs(cur) * 0.4
            spread = max(cells) - min(cells)
            self.post('reading', {
                'voltage': sum(cells), 'current': cur, 'problem_code': 0,
                'balance_current': 0.06 if spread > 0.01 else 0.0, 'balancer': int(spread > 0.01),
                'soc': round(soc), 'remaining_ah': 15 * soc / 100, 'capacity_ah': 15,
                'cycles': 0, 'soh': 100, 'chg_mosfet': True, 'dsg_mosfet': True,
                'delta_v': spread, 'cells': cells,
                'temps': [('MOSFET', 26 + heat), ('T2', 25 + heat / 2), ('MOSFET2', 26.2 + heat)],
            })
            await asyncio.sleep(READ_EVERY_S)
