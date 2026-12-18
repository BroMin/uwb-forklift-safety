"""속력에 따른 구역 크기와 실시간·재생 데이터 경로 검증."""

from math import cos, pi, sin
import unittest

from host.classes.zone import ZONES, zone_state


REST = [(6., 6.), (4.5, 4.5), (3., 3.)]
LIMIT = [(10., 7.), (8.5, 5.5), (7., 4.)]


class ZoneTests(unittest.TestCase):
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
