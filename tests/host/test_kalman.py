"""2D 등속 칼만 모듈의 수치 계산과 웹 뷰어 연결 검증."""

from contextlib import closing
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.filters.position import PositionFrame
from host.filters._kalman import ACCEL_PSD, INITIAL_SPEED_STD_MPS, MEASUREMENT_STD_M
from host.filters.position.kalman import Filter


def sample(t, x=0., y=0.):
    return PositionFrame(2, t, 5, (x, y), .35)


class KalmanTests(unittest.TestCase):
    def test_irregular_times_match_full_matrix_filter(self):
        kf = Filter()
        state = np.array([.1, -.3, 0., 0.])
        r = MEASUREMENT_STD_M ** 2
        cov = np.diag([r, r, INITIAL_SPEED_STD_MPS**2, INITIAL_SPEED_STD_MPS**2])
        h = np.eye(4)[:2]
        previous = 0.
        kf.process(sample(previous, *state[:2]))
        for t, x, y in [(.01, .14, -.28), (.01, .11, -.29), (.06, .16, -.34), (.19, .24, -.35)]:
            dt = t - previous
            transition = np.eye(4)
            transition[:2, 2:] = dt * np.eye(2)
            noise = ACCEL_PSD * np.kron([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]], np.eye(2))
            state = transition @ state
            cov = transition @ cov @ transition.T + noise
            gain = cov @ h.T @ np.linalg.inv(h @ cov @ h.T + r * np.eye(2))
            state += gain @ (np.array([x, y]) - h @ state)
            cov = (np.eye(4) - gain @ h) @ cov
            point = kf.process(sample(t, x, y))
            np.testing.assert_allclose(point.xy_m, state[:2], atol=1e-12)
            self.assertEqual(point.master_distance_m, .35)
            previous = t

    def test_bad_samples_and_reacquisition(self):
        kf = Filter()
        self.assertIsNone(kf.process(sample(0, float('nan'))))
        self.assertIsNone(kf.process(sample(0, 1e9)))
        self.assertEqual(kf.process(sample(.01)).xy_m, (0., 0.))
        self.assertIsNone(kf.process(sample(0., .2)))
        self.assertIsNone(kf.process(sample(.03, 23., -12.)))
        self.assertEqual(kf.process(sample(.05)).xy_m, (0., 0.))
        for t, x in [(.07, 3.), (.09, -8.), (.11, 4.), (.13, 4.05)]:
            self.assertIsNone(kf.process(sample(t, x)))
        self.assertEqual(kf.process(sample(.15, 4.)).xy_m, (4., 0.))
        self.assertEqual(kf.process(sample(1., -4., 1.)).xy_m, (-4., 1.))

    def test_static_noise_and_motion(self):
        rng = np.random.default_rng(43)
        kf = Filter()
        noise = rng.normal(0, .06, (500, 2))
        output = [kf.process(sample(i / 50, *xy)).xy_m for i, xy in enumerate(noise)]
        self.assertLess(np.std(output[25:]), np.std(noise[25:]) * .6)
        kf = Filter()
        for i in range(300):
            t = i / 50
            x = min(max(t - 1, 0), 3.) * 1.5
            point = kf.process(sample(t, x))
            self.assertIsNotNone(point)
            self.assertLess(abs(point.xy_m[0] - x), .08)
        self.assertAlmostEqual(point.xy_m[0], 4.5, places=3)

    def test_live_replay_and_tag_isolation(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        viewer = WebViewer(config)
        viewer.set_filters(['kalman.py'])
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config)) as log:
                for i in range(40):
                    for mac, x in [(2, .1), (3, 3.)]:
                        t = 100 + i / 50
                        xy = (x + .04 * (-1)**i, .4)
                        viewer.publish_fix(t, *xy, .35, [-60.]*4, tag_mac=mac, seq=i,
                                           dts=[0]*3, comparison=(2., 3., 1.))
                        log.record_fix(t, i, *xy, .35, [0]*3, [-60.]*4, 0, 0, tag_mac=mac)
            replay = WebViewer(config, playback=LogPlayback(log.path))
            for mac, x in [(2, .1), (3, 3.)]:
                query = {'tag': [str(mac)], 'compare': ['1']}
                live = viewer.snapshot(query=query)
                data = replay.snapshot(1., query=dict(query, filters=['["kalman.py"]']))
                self.assertEqual([p[:4] for p in live['filtered']], [p[:4] for p in data['filtered']])
                self.assertAlmostEqual(live['filtered'][-1][1], x, delta=.02)
                self.assertEqual(live['pts'][-1][1], x - .04)
                self.assertEqual(live['comparison'][-1][1:3], (2., 3.))
            viewer.set_filters([])
            self.assertNotIn('filtered', viewer.snapshot())
            viewer.set_filters(['kalman.py'])
            self.assertEqual(viewer.publish_fix(101, 7., 4., .35, [])['result'], (7., 4., .35))
