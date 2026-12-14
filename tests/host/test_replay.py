import io
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from host.analysis.replay import replay, replay_raw
from host.common.positioning import make_xy_solver


class PositionReplayTests(unittest.TestCase):
    def setUp(self):
        self.config = SimpleNamespace(master='RX1', slaves=('RX2', 'RX3', 'RX4'), anchor_positions_m={
            'RX1': (0, 0), 'RX2': (0, -0.45), 'RX3': (-0.50, -0.45), 'RX4': (-0.50, 0),
        })
        self.solver = make_xy_solver(list(self.config.anchor_positions_m.values()))

    def test_calibration_capture_matches_original_realtime_tracker(self):
        path = Path(__file__).resolve().parents[2] / 'data' / 'calib' / 'A.txt'
        with redirect_stdout(io.StringIO()):
            points = replay_raw(path, -0.296, -0.643, self.config, self.solver)
        self.assertEqual(points.shape, (461, 2))
        np.testing.assert_allclose(points[[0, -1]], [[1.981483, -0.088603], [0.981970, -0.523405]], atol=1e-6)

    def test_raw_without_fix_reports_recognized_position_events(self):
        with TemporaryDirectory() as directory:
            path = Path(directory, 'uwb_empty.txt')
            path.write_text('[2026-08-30 14:11:21.625793] [RX1] TXTS: 4B 0x9779BAD015\n'
                            '[RX1] CIR: 1\n[RX2] TXTS: 4C 0x97CA45FE15\n', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'TXTS 1, Sync 0, Blink 0'):
                replay_raw(path, 0, 0, self.config, self.solver)

    def test_legacy_csv_uses_stored_master_distance_and_rejects_incomplete_rows(self):
        with TemporaryDirectory() as directory:
            path = Path(directory, 'fix.csv')
            header = 'd1,dt_RX2,dt_RX3,dt_RX4\n'
            path.write_text(header + '2,0,0,0\n', encoding='utf-8')
            with redirect_stdout(io.StringIO()):
                points = replay(path, 0, None, self.config.slaves, self.solver)
            np.testing.assert_allclose(points[0], self.solver(np.array([2, 2, 2, 2])))
            for rows, error in [('', '한 행도'), ('2,0\n', '2행')]:
                path.write_text(header + rows, encoding='utf-8')
                with self.assertRaisesRegex(ValueError, error):
                    replay(path, 0, None, self.config.slaves, self.solver)
