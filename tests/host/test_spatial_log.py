import unittest
from types import SimpleNamespace
from host.common.binlog import FIX, FIX_COMPARISON, FIX_SPATIAL, Record, fix_fields, fix_timing, valid_record_size

class SpatialLogTests(unittest.TestCase):
    def test_old_and_spatial_fields(self):
        config = SimpleNamespace(master='RX1', slaves=('RX2', 'RX3', 'RX4'))
        base = FIX.pack(1, *range(12))
        old = Record('fix', '', 10., base)
        self.assertNotIn('z', fix_fields(old, config))
        for mode in range(3):
            payload = base + FIX_COMPARISON.pack(1, 2, 3) + FIX_SPATIAL.pack(b'XYZ1', 2., 3., 4., 2., mode, 0, 7)
            record = Record('fix', '', 11., payload)
            self.assertTrue(valid_record_size('fix', 0, len(payload)))
            row = fix_fields(record, config)
            self.assertEqual(row['z'], 2.)
            self.assertEqual(row['z_no_prediction'], 3.)
            self.assertEqual(row['positioning']['mode'], ('2D', '2.5D', '3D')[mode])
            self.assertEqual(row['positioning']['revision'], 7)
            self.assertIsNone(fix_timing(record))
            from host.binlog_to_csv import csv_columns, csv_rows
            fields = next(csv_rows(record, config, {}))
            self.assertTrue(set(fields).issubset(csv_columns({'fix'})))
            self.assertEqual(fields['z'], 2.)
            self.assertEqual(fields['positioning_mode'], row['positioning']['mode'])

    def test_multitag_mode_transitions(self):
        from tempfile import TemporaryDirectory
        from host.common.config import parse_run_config, DEFAULT_RUN_CONFIG
        from host.classes.logger import Logger
        from host.classes.log_library import LogPlayback
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            log = Logger(directory, config)
            for revision, mode in enumerate(('2D', '2.5D', '3D', '2D')):
                position = dict(mode=mode, anchor_height_m=2., tag_height_m=1., height_side='below', revision=revision)
                for sample in range(2):
                    for mac in (2, 3):
                        log.record_fix(10.+revision*10+sample, revision*2+sample, 1., 2., 3.,
                                       (0., 0., 0.), (-70.,)*4, 0., 0., tag_mac=mac,
                                       z_m=None if mode == '2D' else 1., positioning=position,
                                       comparison=(1., 2., 3.) if mode == '2D' else (1., 2., 3., 1.))
            log.close()
            replay = LogPlayback(log.path)
            for revision, mode in enumerate(('2D', '2.5D', '3D', '2D')):
                state = replay.snapshot(revision*10+1, all_tags=True, include_comparison=True)
                self.assertEqual(state['positioning']['mode'], mode)
                self.assertEqual(len(state['pts']), 2)
                for rows in (state['pts'], state['comparison'], state['other_trails'][3]['pts'], state['other_trails'][3]['comparison']):
                    self.assertEqual(len(rows), 2)
                    self.assertEqual(len(rows[-1]), 5 if mode == '2D' else 6)
                    if mode != '2D':
                        self.assertEqual(rows[-1][-1], 1.)
            self.assertEqual(len(replay.tags[2].positioning_events), 4)
            from host.filters import load_filters
            modules = load_filters(['kalman.py'])
            for revision, mode in enumerate(('2D', '2.5D', '3D', '2D')):
                state = replay.snapshot(revision*10+1, all_tags=True)
                replay.apply_filters(state, ['kalman.py'], config, modules)
                self.assertEqual(replay.tags[2].recalculation[2].config.positioning_mode, mode)
                self.assertEqual(len(state['filtered']), 2)
                self.assertEqual(len(state['filtered'][-1]), 5 if mode == '2D' else 6)


if __name__ == '__main__':
    unittest.main()
