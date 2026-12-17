"""The JK02 protocol and BmsWorker against made-up frames and a fake bleak: no BMS needed.

The 32S frame holds the reading taken from the robot's BMS on 2026-12-17.
"""

import asyncio
import queue
import threading
import time
from types import SimpleNamespace

import pytest

from jk_bms_driver import jk_bms
from jk_bms_driver.jk_bms import (AT_MSG, BmsWorker, CMD_CELLS, CMD_INFO, DISCONNECT_WAIT_S,
                                  FRAME_CELLS, FRAME_INFO, FRAME_LEN, HEAD_RSP, JK_CHAR,
                                  JKReader, READY_MSG, decode_cells, decode_info,
                                  firmware_major, make_cmd)

ADDRESS = '28:D4:1E:DC:35:85'
CELLS_MV = [4029, 4031, 4031, 4029, 4031, 4029, 4029]


def le(value, size, signed=False):
    return value.to_bytes(size, 'little', signed=signed)


def frame(ftype, fields):
    """A 300-byte JK reply; fields maps byte offset -> bytes. The checksum is filled in."""
    f = bytearray(FRAME_LEN)
    f[0:4], f[4] = HEAD_RSP, ftype
    for pos, data in fields.items():
        f[pos:pos + len(data)] = data
    f[-1] = sum(f[:-1]) & 0xFF
    return bytes(f)


def cells_frame_32s():
    fields = {6 + 2 * i: le(mv, 2) for i, mv in enumerate(CELLS_MV)}
    fields.update({
        70: le(0x7F, 4),                 # 7 cells
        76: le(2, 2),                    # spread 2 mV
        144: le(268, 2, True),           # MOSFET 26.8 C
        150: le(28207, 4),               # 28.207 V
        158: le(-388, 4, True),          # -0.388 A (discharging)
        162: le(999, 2, True),           # T1: not in the mask below, so ignored
        164: le(253, 2, True),           # T2 25.3 C
        173: bytes([90]),                # SOC
        174: le(13430, 4),               # 13.43 Ah left
        178: le(15000, 4),               # 15 Ah
        190: bytes([100]),               # SOH
        198: bytes([1, 1]),              # charge and discharge MOSFETs on
        214: bytes([0b1101]),            # temperature sensors 0, 2 and 3 fitted
        254: le(268, 2, True),           # MOSFET2 26.8 C
    })
    return frame(FRAME_CELLS, fields)


def info_frame():
    return frame(FRAME_INFO, {6: b'BK-BD6A20S10P', 22: b'19A', 30: b'19.05',
                              46: b'test-pack\x00junk', 86: b'4045052'})


def test_commands_match_the_published_jk_bytes():
    assert make_cmd(CMD_INFO) == bytes.fromhex('aa5590eb97' + '00' * 14 + '11')
    assert make_cmd(CMD_CELLS) == bytes.fromhex('aa5590eb96' + '00' * 14 + '10')


def test_firmware_major_takes_the_leading_digits():
    assert firmware_major('11.XW_S11.26') == 11
    assert firmware_major('19.05') == 19
    assert firmware_major('V3') == 0


def test_decode_info_stops_each_text_at_the_first_unprintable_byte():
    assert decode_info(info_frame()) == {'model': 'BK-BD6A20S10P', 'hw_version': '19A',
                                         'sw_version': '19.05', 'name': 'test-pack',
                                         'serial': '4045052'}


def test_decode_cells_reads_the_robot_reading():
    d = decode_cells(cells_frame_32s(), sw=19)
    assert d['cells'] == [mv / 1000 for mv in CELLS_MV]
    assert (d['voltage'], d['current'], d['soc'], d['soh']) == (28.207, -0.388, 90, 100)
    assert (d['remaining_ah'], d['capacity_ah'], d['delta_v']) == (13.43, 15, 0.002)
    assert d['temps'] == [('MOSFET', 26.8), ('T2', 25.3), ('MOSFET2', 26.8)]
    assert d['chg_mosfet'] and d['dsg_mosfet'] and d['problem_code'] == 0


def test_decode_cells_reads_the_older_24s_layout():
    """Fields 32 bytes earlier; the alarm code is the upper half of the word whose lower
    half is the MOSFET temperature."""
    fields = {6 + 2 * i: le(mv, 2) for i, mv in enumerate(CELLS_MV)}
    fields.update({54: le(0x7F, 4), 60: le(5, 2), 118: le(28207, 4), 126: le(1500, 4, True),
                   130: le(251, 2, True), 134: le(300, 2, True), 136: le(0x0004, 2),
                   141: bytes([88]), 182: bytes([0b101])})
    d = decode_cells(frame(FRAME_CELLS, fields), sw=10)
    assert len(d['cells']) == 7 and d['delta_v'] == 0.005
    assert (d['voltage'], d['current'], d['soc']) == (28.207, 1.5, 88)
    assert d['temps'] == [('T1', 25.1), ('MOSFET', 30.0)]
    assert d['problem_code'] == 0x0004


def test_reader_joins_chunks_and_skips_the_modules_noise():
    reader, data = JKReader(), cells_frame_32s()
    reader.on_notify(None, AT_MSG + READY_MSG)
    for i in range(0, FRAME_LEN, 20):                   # BLE delivers ~20-byte pieces
        reader.on_notify(None, data[i:i + 20])
    assert reader.ready
    assert reader.frames[FRAME_CELLS] == data


def test_reader_drops_a_frame_with_a_bad_checksum():
    reader, bad = JKReader(), bytearray(cells_frame_32s())
    bad[-1] ^= 0xFF
    reader.on_notify(None, bytes(bad))
    assert FRAME_CELLS not in reader.frames


class FakeClient:
    """bleak's BleakClient for one JK BMS: answers each request with its frame, in pieces."""

    disconnected = threading.Event()
    connect_fails = silent = False         # the next connection times out / never replies
    timeout = None                         # the connect timeout it was given

    def __init__(self, dev, disconnected_callback=None, timeout=10.0):
        FakeClient.timeout = timeout
        char = SimpleNamespace(uuid=JK_CHAR.upper(), properties=['notify', 'write'])
        self.services = [SimpleNamespace(characteristics=[char])]

    async def connect(self):
        if FakeClient.connect_fails:
            FakeClient.connect_fails = False
            raise asyncio.TimeoutError

    async def disconnect(self):
        FakeClient.disconnected.set()

    async def start_notify(self, char, callback):
        self.callback = callback

    async def write_gatt_char(self, char, data, response=True):
        if FakeClient.silent:
            FakeClient.silent = False
            return
        replies = [READY_MSG, info_frame()] if data == make_cmd(CMD_INFO) else [cells_frame_32s()]
        loop = asyncio.get_running_loop()
        for reply in replies:
            for i in range(0, len(reply), 128):
                loop.call_soon(self.callback, char, reply[i:i + 128])


class FakeScanner:

    @staticmethod
    async def find_device_by_address(address, timeout=0):
        return SimpleNamespace(address=address, name='JK-test')


@pytest.fixture
def fake_bleak(monkeypatch):
    monkeypatch.setattr(jk_bms, 'BleakClient', FakeClient)
    monkeypatch.setattr(jk_bms, 'BleakScanner', FakeScanner)
    monkeypatch.setattr(jk_bms, 'RETRY_S', 0.01)
    monkeypatch.setattr(jk_bms, 'INFO_TIMEOUT_S', 0.1)
    FakeClient.disconnected.clear()
    FakeClient.connect_fails = FakeClient.silent = False


def run_until_reading(worker):
    """Every (kind, data) the worker posts up to its first reading; then it is stopped."""
    got = []
    worker.start()
    while not got or got[-1][0] != 'reading':
        got.append(worker.q.get(timeout=5))
    worker.stop()
    worker.join(DISCONNECT_WAIT_S)
    assert not worker.is_alive()
    return got


def test_worker_reads_the_bms_and_disconnects_on_stop(fake_bleak):
    got = dict(reversed(run_until_reading(BmsWorker(queue.Queue(), ADDRESS))))
    assert FakeClient.disconnected.is_set()
    assert got['info']['name'] == 'test-pack' and got['info']['address'] == ADDRESS
    assert got['reading']['voltage'] == 28.207


def test_worker_says_which_step_failed_and_counts_the_attempts(fake_bleak, monkeypatch):
    monkeypatch.setattr(jk_bms, 'RETRY_S', 5.0)
    FakeClient.connect_fails = True        # attempt 1: the link is not made
    started = time.monotonic()
    got = run_until_reading(BmsWorker(queue.Queue(), ADDRESS, connect_timeout=12.5))
    assert time.monotonic() - started < 2.0    # a link timeout retries without the pause
    assert FakeClient.timeout == 12.5
    texts = [data[1] for kind, data in got if kind == 'status']
    assert 'Lost the BMS: connection timed out after 0 s. Retrying now...' in texts
    assert texts[-1].startswith('Connected to test-pack after 0 s (attempt 2)')

    monkeypatch.setattr(jk_bms, 'RETRY_S', 0.01)
    FakeClient.disconnected.clear()
    FakeClient.silent = True               # linked, but no device-info reply
    got = run_until_reading(BmsWorker(queue.Queue(), ADDRESS))
    texts = [data[1] for kind, data in got if kind == 'status']
    assert any('connected, but the BMS sent no data' in t for t in texts)
    assert FakeClient.disconnected.is_set()    # the silent link was closed before the retry
