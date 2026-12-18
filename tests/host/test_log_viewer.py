import base64
from contextlib import closing
import csv
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from host.classes.log_library import LogLibrary, LogPlayback, matching_sensor_log
from host.classes.logger import Logger
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


PAYLOAD = base64.b64encode(bytes(range(6)) * 992).decode('ascii')


def cir(wall, seq, anchor):
    """wall (시각 [s]), seq (Blink 번호), anchor (앵커 이름)로 CIR 시험 행을 만든다."""
    return dict(kind='cir', wall_s=wall, anchor=anchor, blink_seq=seq, rx_ts40=seq,
                samples=992, iq48_base64=PAYLOAD)


def imu(wall, seq):
    """wall (시각 [s])과 seq (Blink 번호)로 가속도 시험 행을 만든다."""
    return dict(kind='imu', wall_s=wall, anchor='RX1', blink_seq=seq, xyz_mg=[seq, -seq, 1000])


class PlaybackTests(unittest.TestCase):
    def test_seek_uses_recording_clock_for_all_streams(self):
        with TemporaryDirectory() as directory:
            fix = Path(directory, 'fix_session.csv')
            fix.write_text('wall,x,y,d1,rsl_RX1,rsl_RX2\n'
                           '104,2,2,2.1,-52,-53\n'
                           '101,1,1,1.1,-62,-61\n'
                           '102,31,0,31,-65,-66\n'
                           'bad,bad,bad,bad,bad,bad\n', encoding='utf-8')
            sensor = matching_sensor_log(fix)
            events = (cir(100, 1, 'RX1'), imu(101, 2), cir(103, 3, 'RX2'),
                      imu(107, 4), cir(105, 5, 'RX1'), imu(103, 6))
            sensor.write_text('\n'.join(json.dumps(event) for event in events) + '\n{"kind":',
                              encoding='utf-8')
            playback = LogPlayback(sensor)
            self.assertEqual(playback.filename, fix.name)
            self.assertEqual(playback.duration, 7)
            end = playback.snapshot(30)
            self.assertEqual(end['server_time'], 107)
            self.assertEqual([p[0] for p in end['pts']], [101, 104])
            self.assertEqual([row['blink_seq'] for row in end['imu']], [2, 6, 4])
            self.assertEqual(end['bad'], 1)
            self.assertEqual({k: v['blink_seq'] for k,v in end['cir'].items()}, {'RX1': 5, 'RX2': 3})

            rewind = playback.snapshot(1)
            self.assertEqual(rewind['server_time'], 101)
            self.assertEqual(rewind['pts'], [(101.0, 1.0, 1.0, 1.1, -62.0)])
            self.assertEqual([row['blink_seq'] for row in rewind['imu']], [2])
            self.assertEqual(set(rewind['cir']), {'RX1'})
            self.assertEqual(rewind['cir']['RX1']['blink_seq'], 1)
            self.assertEqual(rewind['bad'], 0)
            self.assertEqual(playback.snapshot(-100)['rows'], 0)
            for seconds, next_frame in ((0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 7), (7, None)):
                self.assertEqual(playback.snapshot(seconds, next_update=True)['next_frame'], next_frame)

    def test_csv_only_and_empty_sensor_only_logs(self):
        with TemporaryDirectory() as directory:
            fix = Path(directory, 'fix_old.csv')
            fix.write_text('wall,x,y\n1,0,0\n', encoding='utf-8')
            playback = LogPlayback(fix)
            self.assertEqual(playback.duration, 0)
            self.assertEqual(playback.snapshot(0)['pts'], [(1.,0.,0.,None,None)])
            self.assertEqual(playback.snapshot(0)['cir'], {})
            with self.assertRaises(ValueError):
                playback.snapshot(float('nan'))

            sensor = Path(directory, 'sensor_lone.jsonl')
            sensor.write_text('{}\n', encoding='utf-8')
            self.assertEqual(LogPlayback(sensor).duration, 0)
            sensor.write_text(json.dumps(cir(82, 12, 'RX4')) + '\n' + json.dumps(imu(83, 13)), encoding='utf-8')
            playback = LogPlayback(sensor)
            self.assertEqual(playback.filename, sensor.name)
            self.assertEqual(playback.duration, 1)
            self.assertEqual(playback.snapshot(1)['cir']['RX4']['blink_seq'], 12)

    def test_history_limits_preserve_total_counts(self):
        with TemporaryDirectory() as directory:
            fix = Path(directory, 'fix_dense.csv')
            with fix.open('w', encoding='utf-8', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['wall', 'x', 'y', 'd1'])
                writer.writerows((i / 100, 0, 0, 0) for i in range(500))
            sensor = matching_sensor_log(fix)
            sensor.write_text('\n'.join(json.dumps(imu(i / 100, i % 256)) for i in range(500)), encoding='utf-8')
            frame = LogPlayback(fix).snapshot(5)
            self.assertEqual(frame['rows'], 500)
            self.assertEqual(len(frame['pts']), 400)
            self.assertEqual(frame['pts'][0][0], 1)
            self.assertEqual(len(frame['imu']), 500)
            self.assertEqual(len(frame['twr']), 500)
            self.assertEqual(frame['imu'][0]['wall_s'], 0)
            playback = LogPlayback(fix, trail=475)
            update = playback.snapshot(4, imu_since=3.95)
            self.assertEqual(update['imu'], frame['imu'][395:401])
            self.assertEqual(playback.snapshot(1, imu_since=3.95)['imu'], frame['imu'][:101])
            long_trail = playback.snapshot(5)
            self.assertEqual(len(long_trail['pts']), 475)
            self.assertEqual(long_trail['pts'][0][0], 0.25)

    def test_playback_trail_expansion_keeps_only_points_before_the_playhead(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                for i in range(2200):
                    log.record_fix(i, i % 256, 0, 0, 1, [0] * 3, [-70] * 4, 0, 0, comparison=(0.1, 0.2, 1))
            playback = LogPlayback(log.path)
            for seconds, limit, count in ((2100, 1000, 1000), (2100, 2000, 2000), (400, 2000, 401)):
                state = playback.snapshot(seconds, point_limit=limit, include_comparison=True)
                for key in ('twr', 'comparison_twr'):
                    self.assertEqual([item[0] for item in state[key]], list(range(seconds-10, seconds+1)))
                for key in ('pts', 'comparison'):
                    self.assertEqual(len(state[key]), count)
                    self.assertEqual(state[key][0][0], seconds - count + 1)
                    self.assertEqual(state[key][-1][0], seconds)

    def test_stale_imu_remains_available_only_after_its_timestamp(self):
        with TemporaryDirectory() as directory:
            fix = Path(directory, 'fix_imu.csv')
            fix.write_text('wall,x,y,d1\n0,0,0,1\n20,0,0,1\n', encoding='utf-8')
            matching_sensor_log(fix).write_text(json.dumps(imu(2, 7)), encoding='utf-8')
            playback = LogPlayback(fix)
            stale = playback.snapshot(12.01)
            self.assertEqual(stale['imu'], [])
            self.assertEqual(stale['latest_imu']['blink_seq'], 7)
            self.assertEqual(playback.snapshot(12)['imu'], [stale['latest_imu']])
            self.assertIsNone(playback.snapshot(1)['latest_imu'])


class LibraryTests(unittest.TestCase):
    def test_display_time_and_open_raw_file_by_session_id(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            for session in ('20261204_142500_123456_2', '20261204_142501', 'my_demo'):
                (root / f'uwb_{session}.txt').write_bytes(session.encode())
            (root / 'fix_no_raw.csv').touch()
            library = LogLibrary(root)
            labels = {r['id']: r['label'] for r in library.list_recordings()}
            self.assertEqual(labels['fix_20261204_142500_123456_2.csv'], '2026-12-04 14:25:00.123456_2')
            self.assertEqual(labels['fix_20261204_142501.csv'], '2026-12-04 14:25:01')
            self.assertEqual(labels['fix_my_demo.csv'], 'my_demo')
            with library.open_raw('fix_my_demo.csv') as stream:
                self.assertEqual(stream.read(), b'my_demo')
            with self.assertRaises(FileNotFoundError):
                library.open_raw('fix_no_raw.csv')
            with self.assertRaises(ValueError):
                library.open_raw('../uwb_my_demo.txt')

    def test_scans_same_session_once_and_marks_raw_only(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ('fix_session.csv', 'sensor_session.jsonl', 'uwb_session.txt',
                         'sensor_lone.jsonl', 'uwb_raw.txt', 'manual.csv', 'other.jsonl'):
                (root / name).touch()
            os.utime(root / 'sensor_lone.jsonl', (2_000_000_000, 2_000_000_000))
            library = LogLibrary(root)
            entries = library.list_recordings()
            self.assertEqual(entries[0]['id'], 'fix_lone.csv')
            by_id = {row['id']: row for row in entries}
            self.assertEqual(set(by_id), {'fix_session.csv', 'fix_lone.csv', 'fix_raw.csv'})
            self.assertEqual(by_id['fix_session.csv']['files'], ['좌표', '센서', '원시'])
            self.assertTrue(by_id['fix_lone.csv']['playable'])
            self.assertFalse(by_id['fix_raw.csv']['playable'])
            self.assertEqual(library.id_for('sensor_lone.jsonl'), 'fix_lone.csv')
            with self.assertRaises(ValueError):
                library.load('fix_raw.csv')
            with self.assertRaises(FileNotFoundError):
                library.load('fix_missing.csv')
            for key in ('../manual.csv', 'not/a/file', '..\\manual.csv'):
                with self.assertRaises(ValueError):
                    library.load(key)

    def test_new_log_and_reopen_after_append(self):
        with TemporaryDirectory() as directory:
            root = Path(directory) / 'logs'
            library = LogLibrary(root)
            self.assertEqual(library.list_recordings(), [])
            root.mkdir()
            fix = root / 'fix_demo.csv'
            fix.write_text('wall,x,y,d1\n10,1,1,2\n', encoding='utf-8')
            first = library.load(fix.name)
            with fix.open('a', encoding='utf-8') as stream:
                stream.write('15,1,2,3\n')
            self.assertIs(library.load(fix.name), first)
            second = library.load(fix.name, refresh=True)
            self.assertEqual(second.duration, 5)
            self.assertIsNot(second, first)
            self.assertIs(library.load(fix.name, refresh=True), second)

    def test_explicit_nonstandard_csv_is_registered_only_in_its_directory(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            selected = root / 'saved.csv'
            selected.write_text('wall,x,y\n1,1,2\n', encoding='utf-8')
            with self.assertRaises(FileNotFoundError):
                LogLibrary(root).load(selected.name)
            library = LogLibrary(root, selected_path=selected)
            self.assertEqual(library.id_for(selected), 'saved.csv')
            self.assertEqual(library.load(selected.name).snapshot(0)['rows'], 1)
            with self.assertRaises(ValueError):
                LogLibrary(root / 'subfolder', selected_path=selected)

    def test_symlinked_sidecar_does_not_enter_playback(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            logs = root / 'logs'
            logs.mkdir()
            fix = logs / 'fix_demo.csv'
            fix.write_text('wall,x,y\n1,1,2\n', encoding='utf-8')
            outside = root / 'outside.jsonl'
            outside.write_text(json.dumps(imu(2, 2)), encoding='utf-8')
            try:
                matching_sensor_log(fix).symlink_to(outside)
            except OSError:
                self.skipTest('심볼릭 링크 생성 권한 없음')
            library = LogLibrary(logs)
            self.assertEqual(library.list_recordings()[0]['files'], ['좌표'])
            self.assertEqual(library.load(fix.name).snapshot(10)['imu'], [])
