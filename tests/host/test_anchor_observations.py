"""선택한 태그의 앵커별 시각차와 거리 이력을 실시간·재생에서 대조한다."""

from contextlib import closing
import json
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import CNT_M, WRAP
from host.common.positioning import BlinkTiming


CFG = parse_run_config(DEFAULT_RUN_CONFIG)
QUERY = {'observations': ['1'], 'tag': ['3']}
RAW = BlinkTiming(WRAP-2, (1, WRAP-4, WRAP+8, 0), (1., 2., 3., 4.))
PREVIOUS = (.49, .51, .6, .55)


class AnchorObservations(unittest.TestCase):
    def test_window_and_rolling_counters(self):
        viewer = WebViewer(CFG)
        for wall in (89., 90., 99., 100.):
            viewer.publish_fix(wall, 0., 0., .5, [-65]*4, timing=RAW, dts=[1, -3, 5],
                               tag_k=-.1, delta=.02, tag_mac=3, comparison_ranges=PREVIOUS)
        with patch('host.classes.web_viewer.time.time', return_value=100.):
            self.assertNotIn('observations', viewer.snapshot())
            self.assertEqual(viewer.snapshot(query={'observations': ['1']})['observations'], [])
            state = viewer.snapshot(query=QUERY)
            rows = state['observations']
            self.assertEqual([r[0] for r in rows], [90., 99., 100.])
            self.assertEqual(rows[0][5], [3, -2, 10, 2])
            self.assertEqual(rows[0][4], list(PREVIOUS))
            self.assertAlmostEqual(rows[0][3][2], .5 - 3*CNT_M + .02)
            part = viewer.snapshot(query=dict(QUERY, imu_since=['99.5'], history=[state['history']]))
            self.assertEqual(part['observations'], rows[-1:])

    def test_live_replay_recorded_and_missing_data(self):
        viewer = WebViewer(CFG)
        files = ['range_kalman.py', 'kalman.py']
        viewer.set_filters(files)
        with TemporaryDirectory() as folder:
            with closing(Logger(folder, CFG)) as log:
                for i in range(3):
                    kw = dict(timing=RAW if i else None, comparison=(0., 0., PREVIOUS[0]),
                              comparison_ranges=PREVIOUS if i else None, tag_mac=3)
                    wall, d1 = 100.+i, .5+i*.01
                    log.record_fix(wall, i, 0., 0., d1, [1, -3, 5], [-65]*4, -.1, .02, **kw)
                    report = viewer.publish_fix(wall, 0., 0., d1, [-65]*4, seq=i, tag_k=-.1, delta=.02,
                                                dts=[1, -3, 5], **kw)
                    log.record_view(wall, {'filter_result': report}, tag_mac=3)
            replay = WebViewer(CFG, playback=LogPlayback(log.path))
            with patch('host.classes.web_viewer.time.time', return_value=102.):
                live = viewer.snapshot(query=QUERY)
            for selection in (files, 'recorded'):
                query = dict(QUERY, filters=[json.dumps(selection)])
                for t in (2., 0., 2.):
                    state = replay.snapshot(t, query=query)
                    self.assertIsNone(state['observations'][0][5])
                    self.assertEqual(state['observations'][0][4], [PREVIOUS[0]])
                    self.assertEqual(state['observations'][1:], live['observations'][1:int(t)+1])
                    self.assertEqual(json.dumps(state['solver_observations']),
                                     json.dumps(live['solver_observations'][:int(t)+1]))
            viewer.set_filters([])
            self.assertNotIn('solver_observations', viewer.snapshot(query=QUERY))
