"""속력에 따른 구역 크기와 실시간·재생 데이터 경로 검증."""

from contextlib import closing
from math import cos, pi, sin
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.classes.zone import ZONES, make_zones, zone_state
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)
REST = [(6., 6.), (4.5, 4.5), (3., 3.)]
LIMIT = [(10., 7.), (8.5, 5.5), (7., 4.)]


class ZoneTests(unittest.TestCase):
    def test_configured_radii_and_rejected_values(self):
        zones = make_zones([8, 5, 2])
        self.assertEqual(zone_state(10/3.6, 1, zones)['axes_m'], [(12., 9.), (9., 6.), (6., 3.)])
        self.assertEqual(zone_state(None, 1, zones)['radii_m'], [8., 5., 2.])
        self.assertEqual(parse_run_config(DEFAULT_RUN_CONFIG | {'detection_radii_m': [8, 5, 2]}).detection_radii_m,
                         (8., 5., 2.))
        for values in ([True, 2, 1], [3, 3, 1], [3, 2, 0], [3, 2], [float('inf'), 2, 1],
                       [3, float('nan'), 1], ['3', 2, 1], [1e100, 2, 1], [10**1000, 2, 1]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                make_zones(values)

    def test_speed_limits_and_invalid_samples(self):
        for speed in (None, -1., float('inf'), float('nan')):
            state = zone_state(speed, 100.)
            self.assertIsNone(state['speed_mps'])
            self.assertEqual(state['axes_m'], REST)
        self.assertEqual(zone_state(0., 100.)['axes_m'], REST)
        self.assertEqual(zone_state(5/3.6, 100.)['axes_m'], [(8., 6.5), (6.5, 5.), (5., 3.5)])
        for kmh in (10, 12, 30):
            self.assertEqual(zone_state(kmh/3.6, 100.)['axes_m'], LIMIT)

    def test_boundaries_do_not_cross_at_any_bearing(self):
        for step in range(101):
            axes = [zone.axes_m(step/36) for zone in ZONES]
            for deg in range(0, 360, 5):
                theta = deg*pi/180
                distances = [((cos(theta)/a)**2+(sin(theta)/b)**2)**-.5 for a, b in axes]
                self.assertGreater(distances[0], distances[1])
                self.assertGreater(distances[1], distances[2])

    def test_live_zones_are_shared_across_tags_and_expire(self):
        viewer = WebViewer(CONFIG)
        for i, rows in enumerate(viewer._anchor_imu.values()):
            rows.append(dict(wall_s=100+i*.01, speed_mps=1. if i else 5.))
        with patch('host.classes.web_viewer.time.time', return_value=100.1):
            for mac in ('2', '3'):
                state = viewer.snapshot(query={'imu': ['local'], 'tag': [mac]})['zones']
                self.assertEqual(state['speed_mps'], 1.)
                self.assertAlmostEqual(state['valid_until'], 100.26)
        with patch('host.classes.web_viewer.time.time', return_value=100.27):
            state = viewer.snapshot(query={'imu': ['local']})['zones']
            self.assertIsNone(state['speed_mps'])
            self.assertEqual(state['axes_m'], REST)

    def test_replay_seeks_to_same_axes_as_live(self):
        viewer = WebViewer(CONFIG)
        rows = [dict(wall_s=100+i/50, xyz_mg=[100 if i >= 50 else 0, 0, 1000], blink_seq=i,
                     sample_us=i*20000, sample_seq=i, sample_hz=50, dropped=0) for i in range(76)]
        with TemporaryDirectory() as folder:
            with closing(Logger(folder, CONFIG)) as log:
                for name in CONFIG.anchor_positions_m:
                    log.save_anchor_batch(name, 10, rows)
                    viewer.publish_anchor_batch(name, rows)
            replay = LogPlayback(log.path)
            with patch('host.classes.web_viewer.time.time', return_value=101.5):
                live = viewer.snapshot(query={'imu': ['local']})['zones']
            self.assertGreater(live['axes_m'][2][0], 3.)
            for t in (1.5, .9, 1.5):
                state = replay.snapshot(t, include_local_imu=True)['zones']
                self.assertEqual(state['axes_m'], REST if t == .9 else live['axes_m'])
