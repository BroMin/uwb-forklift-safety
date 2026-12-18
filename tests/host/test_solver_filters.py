"""두 필터 그룹, 시각 검증, 거리 EKF 및 신구 BINLOG 왕복 검증."""

from contextlib import closing
from dataclasses import replace
import json
from math import dist
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from host.classes.logger import Logger
from host.classes.log_library import LogPlayback
from host.classes.web_viewer import WebViewer
from host.common.binlog import fix_fields, fix_timing, read_log_header, read_records
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import CNT_M, WRAP
from host.common.positioning import BlinkTiming
from host.filters import FilterChain, load_filters
from host.filters.position import PositionFilter, PositionFrame
from host.filters.solver import SolverFilter, SolverFrame


CFG = parse_run_config(DEFAULT_RUN_CONFIG)
ANCHORS = (CFG.master, *CFG.slaves)
POS = tuple(CFG.anchor_positions_m[k] for k in ANCHORS)
POINT = (-.22, -.19)
RANGES = tuple(dist(p, POINT) for p in POS)
DTS = tuple((d-RANGES[0])/CNT_M for d in RANGES[1:])
LAYERS = ['signal_quality.py', 'range_ekf.py']


def observation(i):
    tx = WRAP - 1000 + 1000*i
    rx = tuple(tx+round((d+RANGES[0]-dist(p, POS[0]))/CNT_M) for p, d in zip(POS, RANGES))
    offsets = (tx-rx[0]+2*RANGES[0]/CNT_M, *(
        r-rx[0]+dist(p, POS[0])/CNT_M-dt for r, p, dt in zip(rx[1:], POS[1:], DTS)))
    return BlinkTiming(tx, rx, offsets, i, (-64.,)*4)


class SolverFilters(unittest.TestCase):
    def setUp(self):
        self.pipe = FilterChain(LAYERS, CFG, load_filters(LAYERS[::-1]))

    def send(self, i, raw, mac=2, rsl=(-62.,)*4, data=None):
        return self.pipe.run(mac, 100+i*.02, i%256, *POINT, RANGES[0], DTS, 0., rsl,
                             data, timing=raw, tag_k=0.)

    def test_signal_and_time_gates(self):
        self.assertEqual(self.pipe.selection, LAYERS)
        self.assertIsNotNone(self.send(0, observation(0)))
        self.assertIsNone(self.send(1, observation(0)))
        self.assertIsNotNone(self.send(1, observation(0), mac=3))
        raw = observation(2)
        self.assertIsNone(self.send(2, replace(raw, tx=raw.tx+5)))
        self.assertIsNone(self.send(2, raw, rsl=(-99.,-60.,-60.,-60.)))
        self.assertIsNone(self.send(2, replace(raw, fsl_dbm=(-65.,-105.,-105.,-65.))))
        rx = list(raw.rx)
        rx[2] += 200
        result = self.send(2, replace(raw, rx=tuple(rx)))
        self.assertEqual(self.pipe.status(2)['validity']['used'], ['RX1', 'RX2', 'RX4'])
        np.testing.assert_allclose(result[:2], POINT, atol=1e-6)
        self.assertIsNotNone(self.send(3, observation(3)))
        self.assertEqual(self.pipe.status(2)['validity']['used'], list(ANCHORS))
        self.assertFalse(self.pipe.errors)

    def test_order_and_layer_inputs(self):
        seen = []

        class Scale:
            solver_input = True
            def process(self, frame):
                seen.append(frame)
                return replace(frame, ranges_m=tuple(dist(p, (-.1, -.15)) for p in POS))

        class Observe:
            def process(self, frame):
                seen.append(frame)
                return frame

        modules = {'out': ('좌표', Observe), 'in': ('입력', Scale)}
        self.pipe = FilterChain(list(modules), CFG, modules)
        out = self.send(1, observation(1))
        self.assertEqual(seen[0].timing, observation(1))
        self.assertEqual(seen[0].tdoa_counts, DTS)
        np.testing.assert_allclose(seen[1].original_ranges_m, RANGES)
        np.testing.assert_allclose(out[:2], (-.1, -.15))
        self.assertAlmostEqual(out[2], dist(POS[0], (-.1, -.15)))

    def test_two_groups_and_distinct_frames(self):
        modules = load_filters(CFG.filters)
        chain = FilterChain(CFG.filters[::-1], CFG, modules)
        self.assertEqual(chain.solver_keys, ['range_ekf.py', 'nlos_wls.py', 'cir_wls.py',
                                             'range_imu_kalman.py', 'range_kalman.py', 'signal_quality.py'])
        self.assertEqual(chain.position_keys, ['imu_kalman.py', 'kalman.py'])
        seen = []

        class Ranges(SolverFilter):
            def process(self, frame):
                seen.append(frame)
                return replace(frame, ranges_m=tuple(dist(p, (-.1, -.15)) for p in POS))

        class Coordinates(PositionFilter):
            def process(self, frame):
                seen.append(frame)
                return replace(frame, xy_m=(.2, .3))

        modules = {'out': ('좌표', Coordinates), 'range_ekf.py': modules['range_ekf.py'], 'in': ('거리', Ranges)}
        self.pipe = FilterChain(list(modules), CFG, modules)
        self.assertEqual(self.pipe.selection, ['range_ekf.py', 'in', 'out'])
        self.assertEqual(self.send(1, observation(1))[:2], (.2, .3))
        self.assertIsInstance(seen[0], SolverFrame)
        self.assertIsInstance(seen[1], PositionFrame)
        self.assertFalse(hasattr(seen[1], 'ranges_m'))
        np.testing.assert_allclose(seen[1].xy_m, (-.1, -.15))
        self.assertEqual(self.pipe.status(2)['ekf'], '초기화')

    def test_solve_between_layers_and_preserve_rejections(self):
        class Mask(SolverFilter):
            def process(self, frame):
                return replace(frame, accepted=(True, True, False, True))

        class Shift(SolverFilter):
            needs_solution = True

            def process(self, frame):
                return replace(frame, xy_m=(-.1, -.15))

        modules = dict(mask=('제외', Mask), shift=('좌표', Shift), **load_filters(LAYERS))
        self.pipe = FilterChain(['mask', 'shift', 'signal_quality.py'], CFG, modules)
        from unittest.mock import Mock
        self.pipe.solve = Mock(wraps=self.pipe.solve)
        self.assertEqual(self.send(0, observation(0))[:2], (-.1, -.15))
        self.assertEqual(self.pipe.solve.call_count, 1)
        self.assertEqual(self.pipe.status(2)['validity']['used'], ['RX1', 'RX2', 'RX4'])

    def test_raw_clocks_and_twr_per_tag(self):
        viewer = WebViewer(CFG)
        for mac in (2, 3):
            raw = replace(observation(mac), tx=-mac, rx=tuple(WRAP + mac + i for i in range(4)))
            viewer.publish_fix(100., *POINT, mac / 10, [-62.]*4, tag_mac=mac, seq=mac, timing=raw)
        for mac in (2, 3):
            blink = viewer.snapshot(query={'tag': [str(mac)]})['blink']
            self.assertEqual(blink['tx'], WRAP - mac)
            self.assertEqual(blink['rx'], {key: mac + i for i, key in enumerate(ANCHORS)})
            self.assertEqual(blink['master'], CFG.master)
            self.assertEqual(blink['twr_m'], mac / 10)
            self.assertEqual(blink['seq'], mac)
        viewer.publish_fix(101., *POINT, .4, [-62.]*4, tag_mac=2)
        self.assertIsNone(viewer.snapshot(query={'tag': ['2']})['blink'])

    def test_all_modules_and_replay(self):
        viewer = WebViewer(CFG)
        from base64 import b64encode
        self.addCleanup(viewer.close)
        viewer.set_filters(CFG.filters[::-1])
        self.assertEqual(viewer.filters.selection[-2:], ['imu_kalman.py', 'kalman.py'])
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, CFG)) as log:
                for i in range(10):
                    raw = observation(i) if i >= 2 else None
                    comparison = (*POINT, RANGES[0]) if i%2 else None
                    args = (100+i*.02, i, *POINT, RANGES[0], DTS, [-62.]*4)
                    iq = bytearray(160*6)
                    iq[32*6] = 100
                    for j, anchor in enumerate(ANCHORS):
                        row = dict(wall_s=args[0], blink_seq=i, rx_ts40=raw.rx[j] % WRAP if raw else i,
                                   sample_start=0, fp_index_q6=32*64, rsl_cdbm=-6200, fsl_cdbm=-6400,
                                   iq48_base64=b64encode(iq).decode())
                        log.save_sensor(dict(row, kind='cir', tag_mac=2, anchor=anchor), iq)
                        viewer.publish_binary_cir(2, anchor, row)
                    log.record_fix(*args, 0, 0, timing=raw, comparison=comparison)
                    viewer.publish_fix(args[0], *POINT, RANGES[0], args[-1], seq=i, dts=DTS,
                                       timing=raw, tag_k=0., comparison=comparison)
            with log.path.open('rb') as stream:
                config, _ = read_log_header(stream)
                records = [r for _, r in read_records(stream) if r.kind == 'fix']
                self.assertEqual(len(records), 10)
                for i, r in enumerate(records):
                    self.assertEqual(fix_timing(r), observation(i) if i >= 2 else None)
                    self.assertEqual('x_no_prediction' in fix_fields(r, config), bool(i%2))
            live = viewer.snapshot()
            self.assertEqual(live['blink']['tx'], observation(9).tx % WRAP)
            self.assertEqual(len(live['filtered']), 10)
            replay = WebViewer(CFG, playback=LogPlayback(log.path))
            for t in (1., .025, 1.):
                state = replay.snapshot(t, query={'filters': [json.dumps(CFG.filters[::-1])]})
                self.assertIsNone(state['filters']['error'])
                n = 2 if t < .1 else 10
                self.assertEqual(state['blink'], None if n == 2 else live['blink'])
                self.assertEqual([p[:4] for p in state['filtered']], [p[:4] for p in live['filtered'][:n]])

    def test_ekf_motion_and_gap(self):
        self.pipe = FilterChain(['range_ekf.py'], CFG, load_filters(['range_ekf.py']))
        errors = []
        rng = np.random.default_rng(852)
        for i in range(200):
            target = (-.37+i*.001, -.14)
            ranges = np.array([dist(target, p) for p in POS])+rng.normal(0, .01, 4)
            if i == 100:
                ranges[3] += 1.5
            result = self.pipe.run(2, i*.02, i, *target, ranges[0],
                                   (ranges[1:]-ranges[0])/CNT_M, 0., [-60.]*4)
            if i == 100:
                self.assertIsNone(self.pipe.solver_ranges[2][3])
            errors.append(dist(target, result[:2]))
        self.assertLess(np.percentile(errors, 95), .02)
        self.assertIsNotNone(self.send(0, observation(0)))
        self.assertEqual(self.pipe.status(2)['ekf'], '초기화')
