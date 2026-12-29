"""IMU 적응형 측위와 태그 자동 영점의 분리 및 재현성 검증."""

from contextlib import closing
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.imu_motion import motion_mg, TagMotion
from host.filters.position import PositionFrame
from host.filters.position.imu_kalman import Filter as Adaptive
from host.filters.position.kalman import Filter as Baseline


def frame(i, x, motion):
    return PositionFrame(2, i/50, i, (x, 0.), .5, dict(motion_mg=motion))


def sample(i, hz=50, xyz=(0, 0, 1000)):
    return dict(wall_s=100+i/hz, xyz_mg=list(xyz), sample_us=i*1000000//hz,
                sample_seq=i, blink_seq=i % 256, sample_hz=hz, dropped=0)


class AdaptiveTests(unittest.TestCase):
    def test_missing_input_matches_baseline(self):
        for missing in ((None, None), (40., None), (None, 40.)):
            a, b = Adaptive(), Baseline()
            for i in range(100):
                obs = frame(i, 23. if i == 50 else i*.02, missing)
                self.assertEqual(a.process(obs), b.process(obs))

    def test_quiet_motion_and_outlier_rejection(self):
        a, b = Adaptive(), Baseline()
        output = []
        for i, x in enumerate(np.random.default_rng(42).normal(0, .05, 250)):
            obs = frame(i, x, (2., 3.))
            output.append([kf.process(obs).xy_m[0] for kf in (a, b)])
        adaptive, baseline = np.std(output[50:], axis=0)
        self.assertLess(adaptive, baseline*.8)
        self.assertIsNone(a.process(frame(250, 23., (100., 0.))))
        self.assertLess(abs(a.process(frame(251, 0., (0., 0.))).xy_m[0]), .15)

    def test_tag_and_board_cues_can_both_wake_filter(self):
        for cue in ((80., 0.), (0., 80.)):
            a, b = Adaptive(), Adaptive()
            for i in range(150):
                a.process(frame(i, 0., (0., 0.)))
                b.process(frame(i, 0., (0., 0.)))
            for i in range(150, 155):
                x = (i-150)*.02
                fast = a.process(frame(i, x, cue))
                quiet = b.process(frame(i, x, (0., 0.)))
            self.assertGreater(fast.xy_m[0], quiet.xy_m[0])
            self.assertEqual(fast.master_distance_m, .5)
            self.assertEqual(a.process(frame(200, 6., cue)).xy_m, (6., 0.))

    def test_no_future_samples_and_one_noisy_anchor(self):
        def rows(x):
            return [dict(wall_s=t, xyz_filtered_mg=(a, 0., 1000.), speed_mps=100.)
                    for t, a in [(0., 0.), (.11, x), (.12, 500.)]]
        anchors = dict(a=rows(500), b=rows(3), c=rows(3), d=rows(3))
        self.assertEqual(motion_mg(.11, rows(40), anchors), (40., 3.))
        self.assertEqual(motion_mg(.5, rows(40), anchors), (None, None))

    def test_replay_live_and_rewind(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        viewer = WebViewer(config)
        viewer.set_filters(['imu_kalman.py'])
        with TemporaryDirectory() as folder:
            with closing(Logger(folder, config)) as log:
                for i in range(160):
                    for k in config.anchor_positions_m:
                        log.save_anchor_batch(k, 1, [sample(i)])
                        viewer.publish_anchor_batch(k, [sample(i)])
                    tag = sample(i, xyz=(0, 0, 1200 if 60 <= i < 70 else 1000))
                    log.save_tag_batch(2, 'RX1', 1, [tag])
                    viewer.publish_tag_batch(2, 'RX1', [dict(tag, anchor='RX1')])
                    t, x = tag['wall_s'], .05*(-1)**i
                    viewer.publish_fix(t, x, 0, .5, [-70]*4, seq=i, dts=[0]*3)
                    log.record_fix(t, i, x, 0., .5, [0]*3, [-70]*4, 0, 0)
            replay = WebViewer(config, playback=LogPlayback(log.path))
            with patch('host.classes.web_viewer.time.time', return_value=103.18):
                live = viewer.snapshot()
            self.assertTrue(any(s.get('auto_zero') for s in live['imu']))
            for end in (3.18, 1., 3.18):
                result = replay.snapshot(end, query={'filters': ['["imu_kalman.py"]']})
                self.assertIsNone(result['filters']['error'])
                n = len(result['filtered'])
                self.assertEqual(n, round(end*50)+1)
                self.assertEqual([p[:4] for p in result['filtered']], [p[:4] for p in live['filtered'][:n]])
                self.assertEqual([p['speed_mps'] for p in result['imu']], [p['speed_mps'] for p in live['imu'][:n]])


class TagZeroTests(unittest.TestCase):
    def simulate(self, hz, scenario):
        motion = TagMotion()
        rows, points = [], []
        anchors = {k: [] for k in range(4)}
        for i in range(4*hz):
            t = i/hz
            xyz = (0, 0, 1000) if t < 1.2 else (0, 0, 1250) if t < 1.4 else (110, 0, 994)
            row = sample(i, hz, xyz)
            for stream in anchors.values():
                stream.append(dict(wall_s=row['wall_s'], speed_mps=.5 if scenario=='board' else 0.))
            if scenario != 'missing':
                points.append((row['wall_s'], t if scenario=='coast' else 0., 0.))
            motion.update_tag(row, points, anchors)
            rows.append(row)
        return rows

    def test_lift_put_down(self):
        for hz in (10, 50, 400):
            rows = self.simulate(hz, 'rest')
            self.assertTrue(any(r.get('auto_zero') for r in rows))
            self.assertEqual(rows[-1]['speed_mps'], 0.)

    def test_no_zero_without_rest_evidence(self):
        for scenario in ('coast', 'board', 'missing'):
            rows = self.simulate(50, scenario)
            self.assertFalse(any(r.get('auto_zero') for r in rows))
            self.assertIsNone(rows[-1]['speed_mps'])
