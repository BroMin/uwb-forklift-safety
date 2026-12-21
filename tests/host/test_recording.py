import base64
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, redirect_stdout
import csv
from dataclasses import asdict
from datetime import datetime
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.parse import urlencode
from urllib.request import urlopen
import json
from zlib import crc32

import numpy as np

from host import binlog_to_csv
from host.analysis import replay
from host.classes.log_library import LogLibrary, LogPlayback
from host.classes.logger import Logger
from host.classes.realtime_session import RealtimeSession
from host.classes.tracker import Tracker
from host.classes.web_viewer import WebViewer
from host.common.binlog import (
    CIR_HEADER, FIX, HEADER_V1, IMU, OLD_MAGIC, SIZE, fix_fields, ground_truth_fields,
    read_header, read_log_header, read_records, sensor_fields, write_record,
)
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.positioning import prepare_positioning
from host.stages.defaults import DistanceStatus, NoPostProcessing


class SessionLoggerTests(unittest.TestCase):
    def test_large_host_counters_keep_next_record_readable(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                log.record_counters({'detail': 'x' * 12000})
                log.record_counters({'end': True})
            with log.path.open('rb') as stream:
                read_log_header(stream)
                rows = [json.loads(r.payload) for _, r in read_records(stream) if r.kind == 'counters']
            self.assertEqual([len(rows[0]['detail']), rows[1]['end']], [12000, True])


    def test_binlog_writer_drains_in_order_and_reports_errors(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                log.start_writer()
                for i in range(512):
                    log.record_raw('RX1', str(i))
                    if i == 250:
                        log.flush()
            with log.path.open('rb') as stream:
                read_log_header(stream)
                self.assertEqual([int(r.payload) for _, r in read_records(stream)], list(range(512)))
            log = Logger(directory, config)
            log.start_writer()
            log.stream.close()
            log.record_raw('RX1', 'closed')
            with self.assertRaises(ValueError):
                log.flush()
            with self.assertRaises(ValueError):
                log.close()

    def test_position_postprocessor_reaches_live_view_and_replay(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        tracker = Tracker(0., 0., config, lambda _: (1., 2.))
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0,
                               span=None, trail=400, true_xy=None)
        session = RealtimeSession(args, config, tracker, postprocessor=DistanceStatus())
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                session.logger = log
                tracker.fixes.append(((100., 1, 1., 2., 3., [0.]*3, [-70.]*4), None))
                session.publish_fixes(show=False)
                view = session.viewer.snapshot()['view']
                self.assertEqual(view, {'status': 'RX1 기준 거리 3.00m', 'marker': [1., 2.]})
                session.postprocessor = NoPostProcessing()
                tracker.fixes.append(((102., 2, 2., 3., 4., [0.]*3, [-70.]*4), None))
                session.publish_fixes(show=False)
                self.assertNotIn('view', session.viewer.snapshot())

            playback = LogLibrary(directory).load(log.path.name)
            self.assertEqual(playback.snapshot(1.)['view'], view)
            self.assertIsNone(playback.snapshot(2.)['view'])
            self.assertEqual(playback.snapshot(2.)['pts'][-1][1:3], (2., 3.))

    def test_replay_uses_the_last_performance_snapshot_at_each_playhead_position(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        first = {'checkpoints_ns': {'program_start': 0, 'first_report': 1_250_000},
                 'durations': {'positioning.solve': {'count': 1, 'mean_ns': 800_000, 'max_ns': 800_000}}}
        second = {'checkpoints_ns': dict(first['checkpoints_ns'], first_fix=4_500_000),
                  'durations': {'positioning.solve': {'count': 2, 'mean_ns': 900_000, 'max_ns': 1_000_000}}}
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                log.record_fix(100., 1, 1., 2., 3., [0.] * 3, [-70.] * 4, 0., 0.)
                with patch('host.classes.logger.time.time', return_value=101.):
                    log.record_counters({'performance': first})
                with patch('host.classes.logger.time.time', return_value=103.):
                    log.record_counters({'performance': second})

            viewer = WebViewer(config, playback=LogLibrary(directory).load(log.path.name))
            query = {'performance': ['1']}
            self.assertNotIn('performance', viewer.snapshot(3.))
            self.assertIsNone(viewer.snapshot(0.5, query=query)['performance'])
            end = viewer.snapshot(3., query=query)['performance']
            self.assertEqual(end['elapsed_ms'], {'first_report': 1.25, 'first_fix': 4.5})
            self.assertEqual(end['durations']['positioning.solve'], {'count': 2, 'mean_ms': 0.9, 'max_ms': 1.})
            past = viewer.snapshot(1., query=query)['performance']
            self.assertEqual(past['elapsed_ms'], {'first_report': 1.25})
            self.assertEqual(past['durations']['positioning.solve']['count'], 1)
            self.assertIsNone(viewer.snapshot(0., query=query)['performance'])
            next_query = dict(query, next_update=['1'])
            expected = ((0., 1.), (1., 3.), (3., None))
            for seconds, next_performance in expected:
                state = viewer.snapshot(seconds, query=next_query)
                self.assertIsNone(state['next_frame'])
                self.assertEqual(state['next_performance'], next_performance)

    def test_comparison_is_saved_for_the_same_blink_and_optional_in_playback_and_csv(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                log.record_fix(100., 1, 1., 2., 3., [0.] * 3, [-70.] * 4, 0., 0.)
                log.record_fix(102., 2, 2., 2., 3., [0.] * 3, [-70.] * 4, 0., 0.,
                               comparison=(1.5, 2.5, 2.75))

            playback = LogLibrary(directory).load(log.path.name)
            self.assertEqual(playback.snapshot(1., include_comparison=True)['comparison'], [])
            self.assertNotIn('comparison', playback.snapshot(2.))
            state = playback.snapshot(2., include_comparison=True)
            self.assertEqual(state['pts'][-1], (102., 2., 2., 3., -70.))
            self.assertEqual(state['comparison'], [(102., 1.5, 2.5, 2.75, -70.)])

            output, count = binlog_to_csv.convert(log.path, None, {'fix'}, set(), 0, 2)
            self.assertEqual(count, 2)
            with output.open(encoding='utf-8', newline='') as stream:
                old, new = csv.DictReader(stream)
            self.assertEqual((old['x_no_prediction'], new['x_no_prediction'], new['d1_no_prediction']),
                             ('', '1.5', '2.75'))

    def test_optional_truth_and_device_counters_share_recording_and_export(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config, metadata={'transport': 'J20'})) as log:
                log.record_ground_truth(100.0, 1.2, -0.3)
                with self.assertRaises(ValueError):
                    log.record_ground_truth(101, float('nan'), 0)
                log.record_device_info('RX1', {'RX Events': {'CRCG': 12}})
                log.record_counters({'tracker': {'fix': 2}, 'cir': {'RX1': 3}})
            with log.path.open('rb') as stream:
                _, session = read_log_header(stream)
                truth, device, counters = [record for _, record in read_records(stream)]
            self.assertEqual(ground_truth_fields(truth), {'wall': 100, 'x': 1.2, 'y': -0.3, 'z': None})
            self.assertEqual(session['transport'], 'J20')
            self.assertLessEqual(session['started_mono_ns'], truth.recorded_mono_ns)
            self.assertLessEqual(truth.recorded_mono_ns, device.recorded_mono_ns)
            self.assertLessEqual(device.recorded_mono_ns, counters.recorded_mono_ns)
            self.assertEqual(json.loads(counters.payload)['tracker'], {'fix': 2})
            viewer = WebViewer(config, playback=LogLibrary(directory).load(log.path.name))
            self.assertIsNone(viewer.snapshot(100., query={'performance': ['1']})['performance'])
            self.assertEqual(binlog_to_csv.inspect_metadata(log.path)['device_responses']['RX1'],
                             {'RX Events': {'CRCG': 12}})
            output, count = binlog_to_csv.convert(log.path, None, {'ground_truth'}, set(), 0, 0)
            self.assertEqual(count, 1)
            with output.open(encoding='utf-8', newline='') as stream:
                row, = csv.DictReader(stream)
            self.assertEqual((row['x'], row['y'], row['z'], row['recorded_mono_ns']),
                             ('1.2', '-0.3', '', str(truth.recorded_mono_ns)))

    def test_previous_log_version_opens_without_timing_or_session_metadata(self):
        settings = json.dumps(asdict(parse_run_config(DEFAULT_RUN_CONFIG))).encode('utf-8')
        payload = b'TXTS: 01 0x0000000020'
        record = HEADER_V1.pack(4, 1, 100.0, len(payload), crc32(payload)) + payload
        with TemporaryDirectory() as directory:
            path = Path(directory, 'legacy.binlog')
            path.write_bytes(OLD_MAGIC + SIZE.pack(len(settings)) + settings + record)
            output, count = binlog_to_csv.convert(path, None, {'txts'}, set(), 0, 1)
            self.assertEqual(count, 1)
            with output.open(encoding='utf-8', newline='') as stream:
                row, = csv.DictReader(stream)
            self.assertEqual((row['tx_ts40'], row['recorded_mono_ns']), ('32', ''))
            self.assertEqual(binlog_to_csv.inspect_metadata(path)['metadata'], {})

    def test_legacy_playback_recovers_tag_imu_from_raw_blink(self):
        settings = json.dumps(asdict(parse_run_config(DEFAULT_RUN_CONFIG))).encode('utf-8')
        frame = bytes.fromhex('41 88 7F 26 00 FF FF 02 00') + bytes(12)
        frame += bytes.fromhex('A5 01 FF 9C 00 04 03 E8 00 00')
        raw = ('JS0000{"LSTN":[%s],"TS40":"0x0102030405","O":0,"rsl":-75.0,"fsl":-76.0}'
               % ','.join(f'{byte:02X}' for byte in frame)).encode('ascii')
        explicit = IMU.pack(0x7F, 0x0102030405, -100, 4, 1000)
        records = [
            HEADER_V1.pack(4, 1, 100., len(raw), crc32(raw)) + raw,
            HEADER_V1.pack(2, 1, 100.1, len(explicit), crc32(explicit)) + explicit,
            HEADER_V1.pack(4, 3, 101., len(raw), crc32(raw) ^ 1) + raw,
            HEADER_V1.pack(4, 2, 102., len(raw), crc32(raw)) + raw,
        ]
        with TemporaryDirectory() as directory:
            path = Path(directory, 'legacy-anchors.binlog')
            path.write_bytes(OLD_MAGIC + SIZE.pack(len(settings)) + settings + b''.join(records))
            playback = LogPlayback(path)
            before = playback.snapshot(1., include_anchor_imu=True)['imu_by_anchor']
            self.assertIsNone(before['RX2']['latest'])
            end = playback.snapshot(playback.duration, include_anchor_imu=True)['imu_by_anchor']
            self.assertEqual(set(end), {'RX1', 'RX2'})
            self.assertEqual([row['wall_s'] for row in end['RX1']['samples']], [100.1])
            self.assertEqual(end['RX2']['latest']['xyz_mg'], [-100, 4, 1000])
            self.assertEqual(end['RX2']['latest']['rx_ts40'], 0x0102030405)
            local = playback.snapshot(playback.duration, include_local_imu=True)
            self.assertEqual(local['latest_imu']['xyz_mg'], [-100, 4, 1000])
            self.assertEqual(local['anchor_imu'], {})
            with path.open('rb') as source:
                read_header(source)
                with self.assertRaisesRegex(ValueError, '검사가 실패'):
                    list(read_records(source))

    def test_one_file_keeps_coordinates_and_sensor_sample_times(self):
        received = []
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        frame = list(bytes.fromhex("41 88 7f 26 00 ff ff 02 00") + bytes(12) +
                     bytes.fromhex("a5 01 ff 9c 00 04 03 e8") + bytes(2))
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config, tag_k=0.1, on_sensor=received.append)) as log:
                log.record_fix(100.5, 12, 0.12, -0.5, 2.2, [-12.5, 0, 1], [-65.2, -72, -70, -71], 0.1, 0.05)
                log.record_raw("RX1", "TXTS: 0A 0x0000001234")
                log.record_accel("RX1", 500, frame)
                log.flush()
                self.assertEqual(list(Path(directory).iterdir()), [log.path])
                with log.path.open('rb') as stream:
                    settings = read_header(stream)
                    records = [record for _, record in read_records(stream)]
            self.assertAlmostEqual(settings.tag_k_m, 0.1)
            fix, report, imu = records
            self.assertEqual(report.payload, b'TXTS: 0A 0x0000001234')
            self.assertEqual(received, [sensor_fields(imu)])
            self.assertEqual(received[0]["xyz_mg"], [-100, 4, 1000])
            row = fix_fields(fix, settings)
            self.assertEqual((row['dt_RX2'], row['seq'], row['rsl_RX1']), (-12.5, 12, -65.2))
            self.assertEqual((row['x'], row['y'], row['d1']), (0.12, -0.5, 2.2))
            self.assertAlmostEqual(row['tof1'], 4.5)
            log.close()
            with self.assertRaises(ValueError):
                log.record_accel("RX1", 501, frame)

    def test_concurrent_starts_never_overwrite_a_session(self):
        fixed = datetime(2026, 11, 1, 2, 3, 4, 5)
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory, patch("host.classes.logger.datetime") as clock:
            clock.now.return_value = fixed
            stamp = fixed.strftime("%Y%m%d_%H%M%S_%f")
            existing = Path(directory, f"uwb_{stamp}.binlog")
            existing.write_bytes(b"old")
            with ThreadPoolExecutor(max_workers=3) as pool:
                logs = list(pool.map(lambda _: Logger(directory, config), range(3)))
            try:
                self.assertEqual(len({log.path for log in logs}), 3)
                self.assertEqual(len(list(Path(directory).iterdir())), 4)
            finally:
                for log in logs:
                    log.close()
            self.assertEqual(existing.read_bytes(), b"old")

    def test_filter_expands_cir_samples_and_ignores_truncated_final_record(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        iq = b"".join(value.to_bytes(3, "little", signed=True) for value in (-3, 4)) * 992
        cir = CIR_HEADER.pack(4, 1234) + iq
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                write_record(log.stream, 'report', 'RX1', 100.0, b'TXTS: 01 0x0000000001')
                write_record(log.stream, 'cir', 'RX2', 101.0, cir)
                write_record(log.stream, 'cir', 'RX1', 102.0, cir)
                write_record(log.stream, 'cir', 'RX2', 103.0, cir)
                write_record(log.stream, 'cir', 'RX2', 104.0, cir)
            with log.path.open('r+b') as stream:
                stream.truncate(log.path.stat().st_size - 20)
            output, count = binlog_to_csv.convert(log.path, None, {'cir'}, {'RX2'}, 1.0, 2.0)
            with output.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(count, 992)
            self.assertEqual({(r['elapsed_s'], r['anchor'], r['i'], r['q']) for r in rows}, {('1.0', 'RX2', '-3', '4')})
            self.assertEqual(rows[-1]['sample'], '991')
            with self.assertRaises(FileExistsError):
                binlog_to_csv.convert(log.path, output, {'cir'}, set(), 0, 5)
            self.assertEqual(LogLibrary(Path(directory)).load(log.path.name).duration, 3.0)

    def test_viewer_serves_saved_fix_and_cir_at_requested_time(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        iq = bytes(range(6)) * 992
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                write_record(log.stream, 'fix', '', 100.0, FIX.pack(1, 0.12, -0.5, 2.2, 0.1, 0.05, *[0.0] * 3,
                                                                    *[-75.0] * 4))
                write_record(log.stream, 'cir', 'RX2', 102.0, CIR_HEADER.pack(4, 1234) + iq)
            library = LogLibrary(directory)
            self.assertEqual(library.list_recordings()[0]['files'], ['바이너리'])
            with closing(WebViewer(config, port=0, library=library, live=False)) as viewer:
                viewer.start()
                for t in (2, 0, 2):
                    query = urlencode(dict(log=log.path.name, t=t))
                    with urlopen(f'http://127.0.0.1:{viewer.port}/data?{query}', timeout=3) as response:
                        frame = json.load(response)
                    self.assertEqual(frame['pts'][0][1:3], [0.12, -0.5])
                    if t == 0:
                        self.assertFalse(frame['cir'])
                    else:
                        self.assertEqual(base64.b64decode(frame['cir']['RX2']['iq48_base64']), iq)

    def test_binary_replay_matches_original_capture(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        k, delta, solver = prepare_positioning(config, None, None)
        source = Path(__file__).resolve().parents[2] / 'data' / 'calib' / 'A.txt'
        with TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            with closing(Logger(directory, config)) as log:
                for anchor, line in replay.position_reports(source):
                    log.record_raw(anchor, line)
            old = replay.replay_raw(source, delta, k, config, solver)
            new = replay.replay_raw(log.path, delta, k, config, solver)
        self.assertEqual(len(new), 461)
        np.testing.assert_array_equal(old, new)
