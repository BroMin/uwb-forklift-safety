"""Spatial position and slant range filter regression checks."""
import unittest
from dataclasses import replace
import numpy as np
from host.filters.position import PositionFrame
from host.filters.position.kalman import Filter as Kalman
from host.filters.position.imu_kalman import Filter as IMUKalman
from host.filters.solver import SolverFrame
from host.filters.solver.range_ekf import Filter as EKF

class SpatialFilters(unittest.TestCase):
    def test_position_height(self):
        for cls in (Kalman, IMUKalman):
            layer = cls()
            frame = PositionFrame(1, 1., 1, (1., 2., .7), 4.)
            self.assertEqual(layer.process(frame).xy_m, (1., 2., .7))
            result = layer.process(replace(frame, wall_s=1.1, xy_m=(1.01, 2.01, .7)))
            self.assertAlmostEqual(result.xy_m[2], .7)

    def test_slant_ekf(self):
        positions = ((0., 0.), (4., 0.), (0., 4.), (4., 4.))
        point = (1., 1., .8)
        ranges = tuple(np.linalg.norm(np.array(point)-np.array((*a, 2.))) for a in positions)
        frame = SolverFrame(1, 1., 1, ('a','b','c','d'), positions, ranges, (), point, ranges[0], positioning_mode='2.5D', anchor_height_m=2.)
        layer = EKF()
        self.assertEqual(layer.process(frame).xy_m, point)
        result = layer.process(replace(frame, wall_s=1.1))
        np.testing.assert_allclose(result.xy_m, point)
        self.assertEqual(layer.cov.shape, (4, 4))
        layer = EKF()
        spatial = replace(frame, positioning_mode='3D')
        layer.process(spatial)
        np.testing.assert_allclose(layer.process(replace(spatial, wall_s=1.1)).xy_m, point)
        self.assertEqual(layer.cov.shape, (6, 6))
        flat = tuple(np.linalg.norm(np.array(point[:2])-a) for a in positions)
        layer = EKF()
        layer.process(replace(spatial, xy_m=(1., 1., 2.), ranges_m=flat))
        result = layer.process(replace(spatial, wall_s=1.1))
        np.testing.assert_allclose(result.xy_m, point)

    def test_spatial_chains(self):
        from types import SimpleNamespace
        from host.filters import FilterChain, load_filters
        from host.common.positioning import make_spatial_solver
        positions = {'a': (0., 0.), 'b': (4., 0.), 'c': (0., 4.), 'd': (4., 4.)}
        for mode in ('2.5D', '3D'):
            config = SimpleNamespace(master='a', slaves=('b','c','d'), anchor_positions_m=positions,
                                     positioning_mode=mode, anchor_height_m=2., tag_height_m=.8, height_side='below')
            point = (1., 1., .8)
            ranges = np.array([np.linalg.norm(np.array(point)-np.array((*a, 2.))) for a in positions.values()])
            solve = make_spatial_solver(tuple(positions.values()), config)
            np.testing.assert_allclose(solve(ranges), point, atol=1e-6)
            for selection in (['range_kalman.py', 'kalman.py'], ['range_imu_kalman.py', 'imu_kalman.py'],
                              ['range_ekf.py', 'imu_kalman.py']):
                chain = FilterChain(selection, config, load_filters(selection))
                from host.common.constants import CNT_M
                for t in (1., 1.1, 1.2):
                    result = chain.run(1, t, 1, *point[:2], ranges[0], (ranges[1:]-ranges[0])/CNT_M,
                                       0., (), z_m=point[2])
                    self.assertIsNotNone(result, chain.errors)
                    np.testing.assert_allclose(result, (1., 1., ranges[0], .8), atol=1e-6)
