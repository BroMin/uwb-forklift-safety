"""CIR 매칭, 가중치와 실시간·BINLOG 경로 검증."""

from base64 import b64encode, b64decode
from contextlib import closing
from math import dist
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import CNT_M
from host.common.positioning import make_xy_solver, weighted_xy
from host.filters.base import match_cir
from host.filters.solver.cir_wls import confidence


CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)
ANCHORS = (CONFIG.master, *CONFIG.slaves)
POS = tuple(CONFIG.anchor_positions_m[k] for k in ANCHORS)


def cir(seq, wall, echo=False):
    """첫 경로 표본에 음수 I/Q를 넣고 선택적으로 더 강한 반사파를 넣는다."""
    iq = bytearray(64*6)
    iq[60:66] = (-90000).to_bytes(3, 'little', signed=True) + (3).to_bytes(3, 'little')
    if echo:
        iq[108:111] = (120000).to_bytes(3, 'little')
    return dict(blink_seq=seq, wall_s=wall, rsl_cdbm=-6000, fsl_cdbm=-7000 if echo else -6000,
                sample_start=700, fp_index_q6=708*64+42, iq48_base64=b64encode(iq).decode(), rx_ts40=123)


class CirTests(unittest.TestCase):
    def test_confidence(self):
        row = cir(0, 1.)
        self.assertAlmostEqual(confidence(row), 1.)
        self.assertAlmostEqual(confidence(dict(row, fsl_cdbm=-6600)), .5)
        self.assertLess(confidence(cir(0, 1., True)), .1)
        for missing in (None, {}, dict(row, fsl_cdbm=0), dict(row, sample_start=650),
                        dict(row, iq48_base64='!!'), dict(row, iq48_base64=b64encode(bytes(384)))):
            self.assertIsNone(confidence(missing))

    def test_match_wrap_future_and_mismatch(self):
        row = cir(255, 10.)
        self.assertEqual(match_cir([cir(0, 10.01), row], 10.02, 255, -60), row)
        for stamp, seq, rsl in [(9.99, 255, -60), (10.256, 255, -60), (10., 0, -60), (10., 255, -62)]:
            self.assertIsNone(match_cir([row], stamp, seq, rsl))

    def test_ill_conditioned(self):
        self.assertIsNone(weighted_xy([(i, 0) for i in range(4)], [1]*4, [.5]*4, (5., 0.)))

    def test_excessive_correction_keeps_input(self):
        viewer = WebViewer(CONFIG)
        viewer.set_filters(['cir_wls.py'])
        for k in ANCHORS:
            viewer.publish_binary_cir(2, k, cir(5, 1., k == 'RX4'))
        result = viewer.publish_fix(1.02, -.02, -.01, .34, [-60]*4, seq=5, dts=[0.]*3)
        self.assertEqual(result['result'], (-.02, -.01, .34))
        self.assertEqual(viewer.snapshot()['filters']['cir_wls']['fallback'], '보정량 초과')

    def test_live_and_replay(self):
        target = (-.2, -.18)
        ranges = np.array([dist(target, p) for p in POS])
        ranges[2] += .18
        dts = [(d - ranges[0])/CNT_M for d in ranges[1:]]
        ls = tuple(make_xy_solver(POS)(ranges))
        rsls = [-60.]*4
        viewer = WebViewer(CONFIG)
        viewer.set_filters(['cir_wls.py'])
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, CONFIG)) as log:
                for seq, echo in [(255, 'RX3'), (0, 'RX1'), (1, None), (2, 'missing')]:
                    wall = 100 + (seq+1)%256
                    for k in ANCHORS:
                        if echo == 'missing' and k == 'RX3':
                            continue
                        for mac, row in [(2, cir(seq, wall-.02, k == echo)),
                                         (3, cir(seq, wall-.01)), (2, cir((seq+1)%256, wall-.005))]:
                            record = dict(row, kind='cir', tag_mac=mac, anchor=k, samples=64)
                            log.save_sensor(record, b64decode(row['iq48_base64']))
                            if k == 'RX1':
                                viewer.publish_sensor(record)
                            else:
                                viewer.publish_binary_cir(mac, k, row)
                    log.record_fix(wall, seq, *ls, ranges[0], dts, rsls, 0., 0.)
                    viewer.publish_fix(wall, *ls, ranges[0], rsls, seq=seq, dts=dts)
            live = viewer.snapshot()
            self.assertIsNone(live['filters']['error'])
            self.assertEqual(len(live['filtered']), 4)
            first = live['filtered'][0]
            self.assertLess(dist(first[1:3], target), dist(ls, target)/2)
            self.assertEqual(first[3], ranges[0])
            for p in live['filtered'][1:]:
                self.assertEqual(tuple(p[1:3]), ls)
            replay = WebViewer(CONFIG, playback=LogPlayback(log.path))
            for t in (4., .1, 4.):
                state = replay.snapshot(t, query={'filters': ['["cir_wls.py"]'], 'tag': ['2']})
                self.assertIsNone(state['filters']['error'])
                self.assertEqual([p[:4] for p in state['filtered']],
                                 [p[:4] for p in live['filtered'][:1 if t < 1 else 4]])
                status = state['filters']['cir_wls']
                if t < 1:
                    self.assertIsNone(status['fallback'])
                    self.assertLess(status['scores']['RX3'], .1)
                else:
                    self.assertIsNone(status['scores']['RX3'])
