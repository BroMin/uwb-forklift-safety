"""동일 평면 앵커의 높이 해, 모드 전환과 필터 경계를 검증한다."""

from dataclasses import replace
import unittest

import numpy as np

from host.classes.realtime_session import RealtimeSession
from host.classes.tracker import Tracker
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.positioning import make_spatial_solver, prepare_positioning
from host.realtime import build_parser
from host.stages.defaults import LeastSquaresSolver, LinearSolver


class SpatialPositioning(unittest.TestCase):
    def setUp(self):
        self.cfg = parse_run_config(DEFAULT_RUN_CONFIG | dict(
            anchor_height_m=1.8, tag_height_m=.75, filters=['kalman.py'],
            save_logs=False, neural_networks=[], multi_processing=False))
        self.anchors = np.asarray(list(self.cfg.anchor_positions_m.values()))
        self.xyz = (.72, -.18, .75)
        self.ranges = np.linalg.norm(np.column_stack((self.anchors, [1.8]*4)) - self.xyz, axis=1)

    def test_geometry_and_mirror(self):
        for mode in ('2.5D', '3D'):
            config = replace(self.cfg, positioning_mode=mode)
            for solver in (None, LeastSquaresSolver(), LinearSolver()):
                estimate = prepare_positioning(config, None, None, solver=solver)[2]
                np.testing.assert_allclose(estimate(self.ranges), self.xyz, atol=1e-8)
            estimate = make_spatial_solver(self.anchors[:3], config)
            np.testing.assert_allclose(estimate(self.ranges[:3], (1., .3, 1.)), self.xyz)
        above = replace(config, height_side='above')
        np.testing.assert_allclose(make_spatial_solver(self.anchors, above)(self.ranges), (.72, -.18, 2.85))
        for distances in (self.ranges*.1, self.ranges+3):
            point = make_spatial_solver(self.anchors, config)(distances)
            self.assertTrue(np.isfinite(point).all() and 0 <= point[2] <= 1.8)

    def test_fixed_height_affects_xy_and_weights(self):
        config = replace(self.cfg, positioning_mode='2.5D')
        estimate = make_spatial_solver(self.anchors, config)
        noisy = self.ranges.copy()
        noisy[3] += .25
        error = lambda point: np.linalg.norm(np.asarray(point)-self.xyz)
        self.assertLess(error(estimate(noisy, (1, 1, 1, .01))), error(estimate(noisy)))
        wrong = make_spatial_solver(self.anchors, replace(config, tag_height_m=1.8))
        self.assertGreater(np.linalg.norm(np.asarray(wrong(self.ranges)[:2])-self.xyz[:2]), .1)

    def test_runtime_switch_all_tags(self):
        estimator = LeastSquaresSolver().build(self.cfg)
        tracker = Tracker(0., 0., self.cfg, estimator)
        args = build_parser().parse_args(['--execution', 'threads'])
        session = RealtimeSession(args, self.cfg, tracker, comparison_estimator=estimator)
        viewer = session.viewer
        self.addCleanup(viewer.close)
        viewer.set_filters(['kalman.py'])
        child = tracker.for_mac(3)
        model = child.model
        for revision, mode in enumerate(('2D', '2.5D', '3D', '2D')):
            body = dict(mode=mode, anchor_height_m=1.8, tag_height_m=.75, height_side='below')
            response = viewer.set_positioning(body)
            self.assertEqual(response['positioning']['revision'], revision)
            self.assertEqual(viewer.snapshot()['pts'], [])
            self.assertIs(child.model, model)
            self.assertEqual(viewer.filters.selection, ['kalman.py'])
            for mac in (2, 3, 4):
                x, y, *z = tracker.for_mac(mac).estimate_xy(self.ranges)
                fix = (10., 1, x, y, self.ranges[0], [0.]*3, [-60.]*4, None, *z)
                session.publish_one(mac, fix, self.ranges, False)
                tag = viewer._tags[mac]
                for points in (tag._points, tag._comparison, tag._filtered):
                    self.assertEqual(len(points), 1)
                    self.assertEqual(points[-1][4], -60.)
                    if mode == '2D':
                        self.assertEqual(len(points[-1]), 5)
                    else:
                        self.assertAlmostEqual(points[-1][5], .75)
            self.assertEqual(viewer.set_positioning(body), response)
            self.assertTrue(viewer._tags[2]._points)
            with self.assertRaises(ValueError):
                viewer.set_positioning(dict(body, tag_height_m=-1))
            self.assertEqual(viewer.positioning, response['positioning'])

    def test_invalid_settings(self):
        for key, value in [('positioning_mode', '4D'), ('height_side', 'both'),
                           ('tag_height_m', True), ('anchor_height_m', float('nan'))]:
            with self.assertRaises(ValueError):
                parse_run_config(DEFAULT_RUN_CONFIG | {key: value})
