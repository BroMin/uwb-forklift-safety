"""IMU 원본·필터 분리, 단기 속력 및 영점 검증."""

from contextlib import closing
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.imu_motion import ImuMotion, TagMotion, board_speed


CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)


def sample(i, x=0, hz=50):
    return dict(wall_s=100+i/hz, xyz_mg=[x, 0, 1000], blink_seq=i % 256,
                sample_seq=i % 65536, sample_us=(0xffff0000+i*1000000//hz) & 0xffffffff,
                sample_hz=hz, dropped=0)


class ImuTests(unittest.TestCase):
    def test_acceleration_coast_brake_and_timer_wrap(self):
        for hz in (10, 50, 100, 400):
            motion = ImuMotion()
            for i in range(4*hz):
                t = i/hz
                row = sample(i, 100 if 1 <= t < 1.5 else -100 if 2.5 <= t < 3 else 0, hz)
                # USB는 100ms씩 묶어서 도착하더라도 장치 시각으로 적분한다.
                row['wall_s'] = 100+int(t*10)/10
                motion.update(row)
                if t == 0:
                    self.assertIsNone(row['speed_mps'])
                elif t == 2:
                    self.assertAlmostEqual(row['speed_mps'], .49033, places=3)
            self.assertEqual(row['speed_mps'], 0.)

    def test_long_coast_keeps_speed_until_manual_zero(self):
        for motion in (ImuMotion(), TagMotion()):
            with self.subTest(sensor=motion.source):
                # 1초 정지 후 0.5초 동안 650 mg로 가속하고 14.5초 등속 이동한다.
                for i in range(801):
                    row = sample(i, 650 if 50 <= i < 75 else 0)
                    if isinstance(motion, TagMotion):
                        motion.update_tag(row, [], {})
                    else:
                        motion.update(row)
                    if i >= 100:
                        self.assertAlmostEqual(row['speed_mps'], 3.187, places=3)
                motion.set_zero((0, 0, 1000))
                row = sample(801)
                motion.update(row)
                self.assertEqual(row['speed_mps'], 0.)

    def test_tilt_and_missing_samples_break_integration(self):
        motion = ImuMotion()
        for i in range(50):
            motion.update(sample(i))
        for i in range(50, 63):
            row = dict(sample(i), xyz_mg=[500, 0, 866])
            motion.update(row)
        self.assertIsNone(row['speed_mps'])
        motion.set_zero((0, 0, 1000))
        after = sample(90, 150)
        motion.update(after)
        self.assertIsNone(after['speed_mps'])
        self.assertEqual(after['xyz_filtered_mg'], (150, 0, 1000))

    def test_board_robust_to_one_outlier_and_stale_streams(self):
        anchors = {i: [dict(wall_s=10., speed_mps=s)] for i, s in enumerate([.5, .5, .6, 8.])}
        self.assertEqual(board_speed(anchors, 10.), .55)
        anchors[3][0]['wall_s'] = 9.
        self.assertEqual(board_speed(anchors, 10.), .5)
        anchors[2][0]['wall_s'] = 10.1
        self.assertIsNone(board_speed(anchors, 10.))

    def test_filter_reads_both_streams_without_changing_originals(self):
        seen = []

        class Probe:
            sensors = True

            def process(self, frame):
                seen.append(frame.sensors)
                return frame

        viewer = WebViewer(CONFIG, filter_modules={'probe.py': ('probe', Probe)})
        viewer.set_filters(['probe.py'])
        rows = [sample(i) for i in range(55)] + [sample(55, 100)]
        viewer.publish_tag_batch(3, 'RX1', rows)
        for name in CONFIG.anchor_positions_m:
            viewer.publish_anchor_batch(name, rows)
        viewer.publish_fix(101.11, 1, 2, 3, [-70]*4, tag_mac=3)
        self.assertNotIn('speed_mps', rows[-1])
        for batch in [seen[0]['imu'], *seen[0]['anchor_imu'].values()]:
            self.assertEqual(batch[-1]['xyz_mg'][0], 100)
            self.assertNotIn('xyz_filtered_mg', batch[-1])
            self.assertNotIn('speed_mps', batch[-1])
        self.assertNotIn('board_speed_mps', seen[0])
        self.assertGreater(viewer._tags[3]._tag_imu[-1]['speed_mps'], 0)

    def test_manual_zero_is_atomic_and_tag_specific(self):
        viewer = WebViewer(CONFIG)
        for target in [2, 3]:
            viewer.publish_tag_batch(target, 'RX1', [sample(i) for i in range(51)])
        for name in CONFIG.anchor_positions_m:
            viewer.publish_anchor_batch(name, [sample(i, (i%2)*200 if name=='RX4' else 0) for i in range(51)])
        with patch('host.classes.web_viewer.time.time', return_value=101.05):
            viewer.zero_imu({'target': 3})
            self.assertEqual(viewer._tags[3].motion.quiet, 0)
            self.assertGreater(viewer._tags[2].motion.quiet, 0)
            with self.assertRaisesRegex(RuntimeError, 'RX4'):
                viewer.zero_imu({'target': 'board'})
            self.assertGreater(viewer.anchor_motion['RX1'].quiet, 0)
        with self.assertRaises(RuntimeError):
            viewer.zero_imu({'target': 3})
        with self.assertRaises(ValueError):
            viewer.zero_imu({'target': True})

    def test_logged_zero_replays_after_seek(self):
        viewer = WebViewer(CONFIG)
        with TemporaryDirectory() as folder:
            with closing(Logger(folder, CONFIG)) as log:
                viewer.record_zero = log.record_view
                for start, end in [(0, 106), (106, 120)]:
                    rows = [sample(i, 0 if i < 50 else 25) for i in range(start, end)]
                    log.save_tag_batch(3, 'RX1', 7, rows)
                    viewer.publish_tag_batch(3, 'RX1', rows)
                    for name in CONFIG.anchor_positions_m:
                        log.save_anchor_batch(name, 7, rows)
                        viewer.publish_anchor_batch(name, rows)
                    if start == 0:
                        with patch('host.classes.web_viewer.time.time', return_value=102.11):
                            viewer.zero_imu({'target': 'board'})
                            viewer.zero_imu({'target': 3})
            replay = LogPlayback(log.path)
            for t in [2.3, 2., 2.3]:
                frame = replay.snapshot(t, tag_mac=3, include_local_imu=True)
                self.assertEqual(frame['latest_imu']['speed_mps'], frame['board_speed'][-1]['speed_mps'])
                if t < 2.1:
                    self.assertGreater(frame['latest_imu']['speed_mps'], .2)
                else:
                    self.assertEqual(frame['latest_imu']['speed_mps'], 0.)
                    self.assertEqual(frame['latest_imu']['speed_mps'], viewer._tags[3]._tag_imu[-1]['speed_mps'])
