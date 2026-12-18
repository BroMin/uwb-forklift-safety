"""장비 없이 서로 다른 태그 시계, 같은 Blink 번호와 손실을 재현한다."""

from binascii import crc_hqx
import json
from pathlib import Path
from contextlib import closing
from unittest.mock import Mock, patch
from struct import pack
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from host.scan_update_modules import SerialReader
from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.realtime_session import handle_anchor_report
from host.common.binlog import read_log_header, read_records
from host.common.sensors import SensorLog
from host.classes.tracker import Tracker
from host.classes.web_viewer import WebViewer, sensor_record
from host.common import telemetry as wire
from host.common.serial import tag_display_names
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import U, CNT_M, WRAP
from host.common.positioning import make_xy_solver
from host.common.protocol import process_position_report, frame_sync_id
from host.filters import FilterChain, load_filters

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
    def test_anchor_imu_batch_keeps_all_samples_and_one_write_and_notification(self):
        samples = [(0xffffffff, -32768, 0, 32767, 65535), (2499, 1, 2, 3, 0), (4999, 4, 5, 6, 1)]
        data = wire.ACCEL_HEADER.pack(8, (77).to_bytes(5, 'little'), 400, 2)
        packet = wire.decode(uw1(wire.ACCEL, data + b''.join(wire.SAMPLE.pack(*s) for s in samples)))
        with TemporaryDirectory() as path:
            viewer = WebViewer(CONFIG)
            with closing(Logger(path, CONFIG, on_sensor=viewer.publish_sensor)) as log:
                log.on_anchor_batch = viewer.publish_anchor_batch
                before = viewer._graph_revision
                with patch.object(log.stream, 'write', wraps=log.stream.write) as write:
                    log.record_binary('RX3', packet)
                    self.assertEqual(write.call_count, 1)
                self.assertEqual(viewer._graph_revision, before + 1)
                self.assertEqual(log.record_count, 3)
            frames = (viewer.snapshot(query={'imu': ['local']}),
                      LogPlayback(log.path).snapshot(10, include_local_imu=True))
            for frame in frames:
                rows = frame['anchor_imu']['RX3']['samples']
                self.assertEqual([(r['sample_us'], *r['xyz_mg'], r['sample_seq']) for r in rows], samples)
                self.assertTrue(all(r['sample_hz'] == 400 and r['dropped'] == 2 for r in rows))
            legacy = []
            SensorLog(on_sensor=legacy.append).record_binary('RX3', packet)
            self.assertEqual([r['rx_ts40'] for r in legacy], [77] * 3)

    def test_four_anchor_solver_matches_lstsq_and_falls_back_for_parallel_directions(self):
        solve = make_xy_solver(ANCHORS)
        for target in ((.13, -.4), (4., 3.), (200., 170.)):
            ranges = np.linalg.norm(ANCHORS - target, axis=1) + [.01, -.012, .008, -.004]
            point = solve(ranges, iterations=0)
            for _ in range(6):
                offsets = point - ANCHORS
                distances = np.linalg.norm(offsets, axis=1)
                point -= np.linalg.lstsq(offsets / distances[:, None], distances - ranges, rcond=None)[0]
            with patch.object(np.linalg, 'lstsq', wraps=np.linalg.lstsq) as fallback:
                np.testing.assert_allclose(solve(ranges), point, atol=1e-8, rtol=0)
                self.assertEqual(fallback.called, target[0] == 200.)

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
                results = tracker.drain_tagged(include_timing=True)
                layers = ['range_ekf.py', 'signal_quality.py']
                chain = FilterChain(layers, CONFIG, load_filters(layers))
                for mac, point in positions.items():
                    fixes = [fix for source, fix, _ in results if source == mac]
                    self.assertGreaterEqual(len(fixes), 12)
                    self.assertEqual(9 in [f[1] for f in fixes], mac != 3)
                    self.assertIn(0, [f[1] for f in fixes])
                    for fix in fixes:
                        np.testing.assert_allclose(fix[2:4], point, atol=.03)
                        timing = fix[7]
                        self.assertEqual(timing.fsl_dbm, (-73.,)*4)
                        self.assertIsNotNone(timing.sync_id)
                        result = chain.run(mac, *fix[:6], 0., fix[6], timing=timing, tag_k=0.)
                        self.assertIsNotNone(result, chain.status(mac))
                        np.testing.assert_allclose(result[:2], point, atol=.04)

    def test_scheduled_blinks_recover_after_asymmetric_loss(self):
        """한 태그의 RX1 또는 RX3 보고만 여러 바퀴 빠져도 다른 태그와 독립적으로 복구한다."""
        period = round(.005 / U)
        point = np.array([.4, .5])
        flight = np.rint(np.linalg.norm(ANCHORS - point, axis=1) / CNT_M).astype(int).tolist()
        for missing, lost in (('RX1', 6400), ('RX3', 256)):
            with self.subTest(missing=missing, lost=lost):
                tr = Tracker(0., 0., CONFIG, make_xy_solver(ANCHORS), compare_prediction=True)
                resume = 20 + lost
                for step in range(resume + 20):
                    sync = WRAP + (step - 10) * period
                    # 복귀 직후 32비트 Sync ID도 순환한다.
                    sid = (step - resume - 5) % 2**32
                    frame = (header(sid % 256, 1) + b'\xa7\x01' + sid.to_bytes(4, 'big')
                             + pack('<BBHHHHHHH', 0xa9, 1, 12, 5, 400, 2, 600, 3, 2000) + b'\0\0')
                    for i, role in enumerate(CONFIG.slaves, 1):
                        receive(tr, role, sync + i*2000 + round(tr.tau[role]), frame)
                    tx = wire.TX_HEADER.pack(sid, (sync % WRAP).to_bytes(5, 'little'))
                    process_position_report(CONFIG.master, wire.decode(uw1(wire.TX, tx)), tr)

                    for mac, delay in ((2, .0006), (3, .002)):
                        sent = sync + flight[0] + round(delay / U)
                        offset = mac * 345678
                        packet = blink(mac, step % 256, sent-period+offset if step else 0,
                                       sync+flight[0]+offset, sid, count=2)
                        for i, role in enumerate(ROLES):
                            if mac == 2 and role == missing and 20 <= step < resume:
                                continue
                            receive(tr, role, sent + flight[i] + i*2000, packet)

                    if step in (19, resume - 1, resume, resume + 19):
                        rows = tr.drain_tagged()
                        fixes = [fix for mac, fix, _ in rows if mac == 2]
                        if step == 19:
                            self.assertTrue(fixes)
                        elif step == resume - 1:
                            self.assertEqual(sum(mac == 3 for mac, _, _ in rows), lost)
                            self.assertEqual(len(fixes), int(missing != 'RX1'))
                        elif step == resume:
                            self.assertFalse(fixes)
                        else:
                            self.assertGreaterEqual(len(fixes), 17)
                            self.assertEqual(fixes[-1][1], (step - 1) % 256)
                            for fix in fixes:
                                np.testing.assert_allclose(fix[2:4], point, atol=.03)
                self.assertEqual(tr.stat['tag_reacquire'], int(missing == 'RX1'))
                self.assertEqual(tr.by_mac[3].stat['tag_reacquire'], 0)

    def test_scanner_counts_binary_traffic(self):
        reader = SerialReader(None)
        body = wire.RX_HEADER.pack(bytes(5), 0, -7000, -7300) + blink(300, 7, 1, 10, 3)
        reader.process_line(uw1(wire.RX, body))
        reader.process_line(uw1(wire.TX, bytes(9)))
        reader.process_line(uw1(wire.RX, body)[:-1])
        self.assertEqual(reader.traffic.rx[300], 1)
        self.assertEqual(reader.traffic.blinks, {300: 1})
        reader.traffic.receive(header(7, 300) + bytes(34))
        reader.traffic.receive(blink(2, 7, 1, 10, 3))
        reader.traffic.receive(blink(2, 7, 1, 10, 4))
        self.assertEqual(reader.traffic.blinks, {300: 1, 2: 2})
        self.assertTrue(reader.traffic.tag_observed)
        self.assertEqual((reader.traffic.tx, reader.traffic.malformed), (1, 1))

    def test_wire_accepts_only_the_two_escape_codes(self):
        for code in range(256):
            if code in (0x2a, 0x5d):
                continue
            with self.subTest(code=code), self.assertRaisesRegex(ValueError, 'UW1 escape'):
                wire.decode(wire.MAGIC + b'}' + bytes([code]) + b'}*')
        with self.assertRaisesRegex(ValueError, 'UW1 escape'):
            wire.decode(wire.MAGIC + b'}')
        for data in (b'}*}\n]' * 2, bytes(10)):
            self.assertEqual(wire.decode(uw1(wire.TX, data[:9])), bytes([wire.TX]) + data[:9])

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

    def test_first_imu_only_preserves_reports_and_source_in_live_and_replay(self):
        viewer = WebViewer(CONFIG)
        tracker = Tracker(0., 0., CONFIG, make_xy_solver(ANCHORS))
        monitor, controls = Mock(), Mock()
        with TemporaryDirectory() as path, patch.object(wire, 'blink_axes', wraps=wire.blink_axes) as decode:
            with closing(Logger(path, CONFIG, on_sensor=viewer.publish_sensor)) as log:
                log.on_tag_batch = viewer.publish_tag_batch
                for i, first in enumerate(('RX3', 'RX2')):
                    packet = bytearray(blink(2, 125, 10, 100, 100))
                    packet[33:39] = pack('<HI', (65533 + i*8) % 65536, (0xffffff00 + i*20000) % 2**32)
                    for anchor in (first, *(a for a in ROLES if a != first)):
                        stamp = (500 + i*100 + ROLES.index(anchor)).to_bytes(5, 'little')
                        body = wire.RX_HEADER.pack(stamp, 0, -7000, -7300) + packet
                        event = handle_anchor_report(anchor, bytes([wire.RX]) + body, tracker, log, log,
                                                     monitor=monitor, controls=controls)
                        self.assertEqual(event, 'blink')
                self.assertEqual(decode.call_count, 2)
                self.assertEqual(log.status()[1][2], (2, -7, 1000))
                self.assertEqual(tracker.stat['tag'], 8)
                self.assertEqual(monitor.blink_report.call_count, 8)
                self.assertTrue(all(call.args == (True,) for call in monitor.blink_report.call_args_list))
                self.assertEqual(controls.observe_schedule.call_count, 2)
            with log.path.open('rb') as stream:
                _, meta = read_log_header(stream)
                self.assertTrue(meta['tag_imu_first'])
                records = [record for _, record in read_records(stream)]
            self.assertEqual(sum(row.kind == 'report' for row in records), 8)
            self.assertEqual([row.anchor for row in records if row.kind == 'imu'], ['RX3']*8 + ['RX2']*8)
            replay = LogPlayback(log.path)
            for state in (viewer.snapshot(), replay.snapshot(replay.duration, next_update=True)):
                self.assertEqual(len(state['imu']), 16)
                self.assertEqual(state['imu'][0]['anchor'], 'RX3')
                self.assertEqual(state['latest_imu']['anchor'], 'RX2')
                self.assertEqual(state['latest_imu']['sample_seq'], 12)
                self.assertEqual(set(state['signal']), set(ROLES))

    def test_tag_batch_preserves_rows_with_one_write_and_notification(self):
        viewer = WebViewer(CONFIG)
        frame = blink(300, 125, 10, 100, 100, 14)
        with TemporaryDirectory() as path:
            with closing(Logger(path, CONFIG, on_sensor=viewer.publish_sensor)) as log:
                log.on_tag_batch = viewer.publish_tag_batch
                before = viewer._graph_revision
                with patch.object(log.stream, 'write', wraps=log.stream.write) as write:
                    for role in ROLES:
                        log.record_accel(role, 77, frame)
                    self.assertEqual(write.call_count, 1)
                self.assertEqual(viewer._graph_revision, before + 1)
                self.assertEqual(log.record_count, 14)
            live = viewer.snapshot(query={'tag': ['300']})
            playback = LogPlayback(log.path)
            rows = playback.snapshot(playback.duration, tag_mac=300)['imu']
            self.assertEqual(live['imu'], [dict(sensor_record(row)[2], xyz_filtered_mg=row['xyz_filtered_mg'],
                                                speed_mps=row['speed_mps']) for row in rows])
            self.assertEqual(len(rows), 14)
            self.assertEqual(rows[-1]['sample_seq'], 10)
            self.assertEqual(rows[-1]['sample_us'], 32244)

    def test_duplicate_key_uses_sensor_time_and_sample_number_with_bounded_history(self):
        rows = []
        log = SensorLog(on_sensor=rows.append)
        packet = bytearray(blink(2, 1, 2, 3, 4, count=1))
        for seq, timestamp in [(1, 8), (2, 8), (1, 9), (1, 8)]:
            packet[33:39] = pack('<HI', seq, timestamp)
            self.assertTrue(log.record_accel('RX2', 500, packet, primary=False))
        self.assertEqual(len(rows), 3)
        self.assertFalse(log.record_accel('RX1', 500, blink(2, 1, 2, 3, 4, count=0)))
        for i in range(150):
            packet[33:39] = pack('<HI', i, 1000+i)
            log.record_accel('RX1', i, packet)
        self.assertEqual(len(log.imu_batches[2]), 128)

    def test_verified_cir_matches_normal_callback_without_decoding_base64_again(self):
        viewer = WebViewer(CONFIG)
        log = SensorLog(on_sensor=viewer.publish_sensor)
        log.on_binary_cir = viewer.publish_binary_cir
        data = wire.CIR_HEADER.pack(300, 125, bytes(5), 10, 11*64, -7000, -7300) + bytes(range(12))
        packet = wire.decode(uw1(wire.CIR, data))
        with patch('host.common.sensors.base64.b64decode', side_effect=AssertionError):
            self.assertTrue(log.record_binary('RX3', packet))
            self.assertFalse(log.record_binary('RX3', packet[:-1]))
        row = viewer.snapshot(query={'tag': ['300']})['cir']['RX3']
        self.assertEqual(sensor_record(dict(kind='cir', anchor='RX3', samples=2, **row))[2], row)
        self.assertEqual(log.status()[2]['RX3'], (125, row['iq48_base64']))

    def test_registered_tag_ids_follow_group_and_unique_mac(self):
        with TemporaryDirectory() as path:
            table = Path(path, 'modules.json')
            table.write_text(json.dumps({'PI4': {'TAG': {}, 'TAG 2': {'MAC': '3'}, 'RX1': {'MAC': 4},
                                                  'TAG 3': {'MAC': 5}, 'TAG 4': {'MAC': 5}},
                                         'PI5': {'Cart': {'MODE': 'SIMPLETX', 'MAC': 2}}}))
            self.assertEqual(tag_display_names('PI4', table), {2: 'TAG', 3: 'TAG 2'})
            self.assertEqual(tag_display_names('PI5', table), {2: 'Cart'})
        with patch('host.classes.web_viewer.tag_display_names', return_value={2: '</script>TAG 1'}):
            self.assertIn(br'\u003c/script>TAG 1', WebViewer(CONFIG).page({}))

    def test_all_tag_trails_delta_and_series_selection(self):
        viewer = WebViewer(CONFIG)
        query = {'all': ['1'], 'compare': ['1'], 'tag': ['2']}
        for mac in (2, 3, 4):
            viewer.publish_fix(10, mac, 1, 2, [], tag_mac=mac, comparison=(-mac, 1, 2))
        first = viewer.snapshot(query=query)
        self.assertEqual(set(first['other_trails']), {3, 4})
        self.assertEqual(first['other_trails'][3]['comparison'][0][1], -3)
        query['history'] = [first['history']]
        viewer.publish_fix(10, 6, 2, 4, [], tag_mac=4)
        update = viewer.snapshot(query=query)
        self.assertTrue(update['points_delta'])
        self.assertEqual(update['pts'], [])
        self.assertEqual(update['other_trails'][3], {'pts': [], 'comparison': []})
        self.assertEqual(update['other_trails'][4]['pts'], [(10, 6, 2, 4, 0)])
        single = viewer.snapshot(query=dict(query, all=['0']))
        self.assertNotIn('other_trails', single)
        self.assertFalse(single['points_delta'])
        viewer.publish_fix(11, 1, 1, 1, [], tag_mac=5)
        self.assertFalse(viewer.snapshot(query=query)['points_delta'])
        self.assertNotIn('comparison', viewer.snapshot(query={'all': ['1']})['other_trails'][3])

    def test_replay_trails_stop_at_playhead(self):
        with TemporaryDirectory() as path:
            with closing(Logger(path, CONFIG)) as log:
                for wall in (10, 11, 12):
                    for mac in (2, 3):
                        log.record_fix(wall, wall, wall, mac, 1, [1, 2, 3], [-70]*4, 0, 0, tag_mac=mac,
                                       comparison=(-wall, mac, 1))
            playback = LogPlayback(log.path)
            state = WebViewer(CONFIG, playback=playback).snapshot(1, query={'all': ['1'], 'compare': ['1']})
            other = state['other_trails'][3]
            self.assertEqual([p[1] for p in other['pts']], [10, 11])
            self.assertEqual([p[1] for p in other['comparison']], [-10, -11])
            self.assertNotIn('other_trails', playback.snapshot(1))

    def test_live_and_recorded_sensor_isolation(self):
        with TemporaryDirectory() as path:
            viewer = WebViewer(CONFIG)
            log = Logger(path, CONFIG, on_sensor=viewer.publish_sensor)
            log.on_binary_cir = viewer.publish_binary_cir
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
