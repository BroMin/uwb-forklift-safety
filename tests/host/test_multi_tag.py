"""장비 없이 서로 다른 태그 시계, 같은 Blink 번호와 손실을 재현한다."""

from binascii import crc_hqx
from struct import pack
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from host.scan_update_modules import SerialReader
from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.tracker import Tracker
from host.classes.web_viewer import WebViewer
from host.common import telemetry as wire
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import U, CNT_M, WRAP
from host.common.positioning import make_xy_solver
from host.common.protocol import process_position_report, frame_sync_id

CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)
ROLES = (CONFIG.master, *CONFIG.slaves)
ANCHORS = np.array([CONFIG.anchor_positions_m[name] for name in ROLES])


def uw1(kind, data):
    body = wire.HEAD.pack(kind, len(data)) + data
    body += pack('<H', crc_hqx(body, 0xffff))
    return wire.MAGIC + body.replace(b'}', b'}]').replace(b'\n', b'}*')


def header(seq, mac):
    return pack('<BBBHHH', 0x41, 0x88, seq, 0x26, 0xffff, mac)


def blink(mac, seq, previous_tx, sync_rx, sync_id, count=8):
    batch = wire.BLINK.pack(b'\xa8\x01', 12, 400, 65533, 0xffffff00, 1)
    return (header(seq, mac) + bytes([(seq-1) % 256]) + (previous_tx % WRAP).to_bytes(5, 'big')
            + bytes([sync_id % 256]) + (sync_rx % WRAP).to_bytes(5, 'big')
            + b'\xa7\x01' + sync_id.to_bytes(4, 'big') + batch
            + b''.join(pack('<hhh', mac, -i, 1000) for i in range(count)) + b'\0\0')


def receive(tracker, anchor, rx, frame):
    body = wire.RX_HEADER.pack((rx % WRAP).to_bytes(5, 'little'), 10, -7100, -7300) + frame
    process_position_report(anchor, wire.decode(uw1(wire.RX, body)), tracker)


class MultiTagTests(unittest.TestCase):
    def test_interleaved_twr_tdoa(self):
        for count in (1, 2, 5, 10):
            with self.subTest(count=count):
                tracker = Tracker(0.0, 0.0, CONFIG, make_xy_solver(ANCHORS))
                positions = {i+2: np.array([.4+i*.08, .5+i*.05]) for i in range(count)}
                # 24 ms gives the last of ten tags 4 ms before the next Sync.
                period = round(.024 / U)
                for step in range(24):
                    sync = WRAP + (step-10)*period
                    sync_id = (0xfffffff6 + step) % 2**32
                    seq = (step+249) % 256
                    frame = (header(sync_id % 256, 1) + b'\xa7\x01' + sync_id.to_bytes(4, 'big')
                             + pack('<BBHHH', 0xa9, 1, 12, 24, 400)
                             + b''.join(pack('<HH', mac, (mac-1)*2000) for mac in positions) + b'\0\0')
                    self.assertEqual(frame_sync_id(frame), sync_id)
                    for index, role in enumerate(CONFIG.slaves, 1):
                        receive(tracker, role, sync + index*2000 + round(tracker.tau[role]), frame)
                    tx = wire.TX_HEADER.pack(sync_id, (sync % WRAP).to_bytes(5, 'little'))
                    process_position_report(CONFIG.master, wire.decode(uw1(wire.TX, tx)), tracker)
                    for mac, point in positions.items():
                        flight = np.rint(np.linalg.norm(ANCHORS-point, axis=1)/CNT_M).astype(int).tolist()
                        offset = mac * 345678
                        sent = sync + flight[0] + round(.002*(mac-1)/U)
                        packet = blink(mac, seq, sent-period+offset if step else 0, sync+flight[0]+offset, sync_id)
                        for i, role in enumerate(ROLES):
                            if step == 16 and i == 2 and mac == 3:
                                continue
                            receive(tracker, role, sent + flight[i] + i*2000, packet)
                results = tracker.drain_tagged()
                for mac, point in positions.items():
                    fixes = [fix for source, fix, _ in results if source == mac]
                    self.assertGreaterEqual(len(fixes), 12)
                    self.assertEqual(9 in [f[1] for f in fixes], mac != 3)
                    self.assertIn(0, [f[1] for f in fixes])
                    for fix in fixes:
                        np.testing.assert_allclose(fix[2:4], point, atol=.03)

    def test_scanner_counts_binary_traffic(self):
        reader = SerialReader(None)
        body = wire.RX_HEADER.pack(bytes(5), 0, -7000, -7300) + blink(300, 7, 1, 10, 3)
        reader.process_line(uw1(wire.RX, body))
        reader.process_line(uw1(wire.TX, bytes(9)))
        reader.process_line(uw1(wire.RX, body)[:-1])
        self.assertEqual(reader.traffic.rx[300], 1)
        self.assertTrue(reader.traffic.tag_observed)
        self.assertEqual((reader.traffic.tx, reader.traffic.malformed), (1, 1))

    def test_crc_length_and_capacity(self):
        packet = blink(300, 125, 10, 100, 0xffffffff, 14)
        self.assertEqual(len(packet), 127)
        self.assertEqual(frame_sync_id(packet), 0xffffffff)
        self.assertIsNone(wire.blink_batch(packet + bytes(6)))
        encoded = uw1(wire.RX, wire.RX_HEADER.pack(bytes(5), 0, 0, 0) + packet)
        self.assertEqual(bytes(wire.parse_rx(wire.decode(encoded))[1]), packet)
        for bad in (encoded[:-1], encoded + b'}', encoded[:8] + b'x' + encoded[9:], uw1(wire.TX, bytes(8))):
            with self.assertRaises(ValueError):
                wire.decode(bad)

    def test_live_and_recorded_sensor_isolation(self):
        with TemporaryDirectory() as path:
            viewer = WebViewer(CONFIG)
            log = Logger(path, CONFIG, on_sensor=viewer.publish_sensor)
            try:
                for mac in (2, 300):
                    packet = blink(mac, 125, 10, 100, 100, 14)
                    log.record_accel('RX1', 100, packet)
                    data = wire.CIR_HEADER.pack(mac, 125, bytes(5), 10, 11*64, -7000, -7300) + bytes([mac % 256])*12
                    self.assertTrue(log.record_binary('RX1', wire.decode(uw1(wire.CIR, data))))
                    log.record_fix(1, 125, mac/100, 1, 3, [1, 2, 3], [-70]*4, 0, 0, tag_mac=mac)
                    viewer.publish_fix(1, mac/100, 1, 3, [-70]*4, tag_mac=mac)
            finally:
                log.close()
            playback = LogPlayback(log.path)
            for mac in (2, 300):
                for state in (viewer.snapshot(query={'tag': [str(mac)]}), playback.snapshot(playback.duration, tag_mac=mac)):
                    self.assertEqual(state['pts'][0][1], mac/100)
                    self.assertEqual(len(state['imu']), 14)
                    self.assertEqual(state['latest_imu']['xyz_mg'][0], mac)
                    self.assertEqual(state['latest_imu']['sample_seq'], 10)
                    self.assertEqual(state['latest_imu']['sample_us'], 32244)
                    self.assertEqual(state['cir']['RX1']['blink_seq'], 125)
                    self.assertEqual(sorted(state['latest_tags']), [2, 300])
