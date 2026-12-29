"""신경망 WLS의 관측 식별, 앵커별 감쇠, 입력 보존 및 BINLOG 재생 검증."""

from base64 import b64encode, b64decode
from contextlib import closing
from dataclasses import replace
from math import dist
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from threading import Event, get_ident
from types import SimpleNamespace
import time

import numpy as np

from host.classes.blink_pipeline import BlinkPipeline
from host.classes.log_library import LogPlayback
from host.classes.realtime_session import RealtimeSession
from host.classes.tracker import Tracker
from host.common.sensors import SensorLog
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.constants import CNT_M
from host.common.positioning import make_xy_solver, BlinkTiming
from host.filters import FilterChain, load_filters
from host.filters.solver import SolverFrame
from host.filters.solver.nlos_wls import Filter, confidence
from host.networks import Observation, Result
from host.networks.cae_nlos import Model as CAE
from host.networks.cnn_nlos import Model as CNN


CFG = parse_run_config(DEFAULT_RUN_CONFIG)
NAMES = (CFG.master, *CFG.slaves)
POS = tuple(CFG.anchor_positions_m[k] for k in NAMES)
TARGET = (-.2, -.18)
RANGES = np.array([dist(TARGET, p) for p in POS])
RANGES[2] += .18
DTS = (RANGES[1:] - RANGES[0])/CNT_M
LS = tuple(make_xy_solver(POS)(RANGES))
KEY = 'nlos_wls.py'


def sample(name, peak=2):
    iq = bytearray(160*6)
    iq[(32+peak)*6] = 100
    return dict(blink_seq=255, rx_ts40=10+NAMES.index(name), wall_s=10., rsl_cdbm=-6200, fsl_cdbm=-6300,
                sample_start=568, fp_index_q6=600*64, iq48_base64=b64encode(iq).decode())


def inputs():
    rows = {k: sample(k, 10 if k == 'RX3' else 2) for k in NAMES}
    cnn, cae = {}, {}
    for name, row in rows.items():
        source = Observation.from_row(2, name, row)
        p = .99 if name == 'RX3' else .01
        cnn[name] = Result.checked('cnn_nlos', source, CNN.outputs, dict(nlos=p, los=1-p))
        values = dict(mae=.04 if name == 'RX3' else .01, threshold=.04, wave=np.zeros(150), anomaly=False)
        cae[name] = Result.checked('cae_nlos', source, CAE.outputs, values)
    return SolverFrame(2, 10.02, 255, NAMES, POS, tuple(RANGES), (-62.,)*4, LS, RANGES[0],
                       sensors={'blink_cir': rows}, inference=dict(cnn_nlos=cnn, cae_nlos=cae))


class NeuralWlsTests(unittest.TestCase):
    def test_same_cir_and_bounded_weights(self):
        frame = inputs()
        cnn, cae = frame.inference.values()
        self.assertAlmostEqual(confidence(cnn['RX3'], cae['RX3']), .005)
        self.assertIsNone(confidence(cnn['RX3'], cae['RX1']))
        out = Filter().process(frame)
        self.assertAlmostEqual(out.weights[2], .2)
        self.assertTrue(.9 < out.weights[0] <= 1.)
        self.assertEqual(replace(out, weights=()), frame)
        combined = Filter().process(replace(frame, weights=(.7,)*4))
        self.assertTrue(all(.2 <= w <= .7 for w in combined.weights))

    def test_missing_or_stale_rejects_only_required_anchors(self):
        layer = Filter()
        frame = replace(inputs(), weights=(.6,)*4)
        for f in [replace(frame, inference=None), replace(frame, blink_seq=0), replace(frame, tag_mac=3),
                  replace(frame, timing=BlinkTiming(15, (10, 11, 12, 99), (0,)*4))]:
            self.assertIsNone(layer.process(f))
            self.assertTrue(layer.status['rejected'])
        for f in [replace(frame, ranges_m=()), replace(frame, ranges_m=(1., 1., -1., -1.))]:
            self.assertIs(layer.process(f), f)
            self.assertTrue(layer.status['fallback'])
        cnn, cae = frame.inference.values()
        cnn['RX1'] = replace(cnn['RX1'], values=dict(nlos=.99))
        self.assertIs(layer.process(frame), frame)
        self.assertEqual(layer.status['fallback'], '마스터 신뢰도 낮음')
        cnn['RX1'] = replace(cnn['RX1'], values=dict(nlos=.01))
        del cae['RX4']
        self.assertIsNone(layer.process(frame))
        mask = (True, True, True, False)
        valid = layer.process(replace(frame, accepted=mask))
        self.assertEqual(valid.accepted, mask)
        self.assertIsNone(layer.status['fallback'])
        self.assertLess(valid.weights[2], valid.weights[0])

    def test_rejects_only_one_impossible_slave_and_preserves_master(self):
        layer = Filter()
        for d in (11.39, -2.74):
            f = replace(inputs(), ranges_m=(.14, d, .58, .69))
            frame = layer.process(f)
            self.assertEqual(frame.accepted, (True, False, True, True))
            self.assertEqual(layer.status['excluded'], ['RX2'])
            self.assertNotIn('RX2', layer.status['weights'])
            self.assertEqual(frame.ranges_m, f.ranges_m)
            self.assertEqual(frame.master_distance_m, f.master_distance_m)
            pipe = FilterChain([KEY], CFG, load_filters([KEY]))
            dts = [(r-.14)/CNT_M for r in f.ranges_m[1:]]
            value = pipe.run(2, 10.02, 255, -1e5, 1e5, .14, dts, 0., f.rsl_dbm,
                             f.sensors, inference=f.inference)
            self.assertLess(dist(value[:2], (.0, -.15)), .5)
            self.assertIsNone(pipe.solver_ranges[2][1])

    def test_model_evidence_changes_weights_with_identical_cir(self):
        f = replace(inputs(), quality=(.9,)*4)
        cnn, cae = f.inference.values()
        cnn['RX2'] = replace(cnn['RX2'], values=dict(nlos=.2))
        out = Filter().process(f)
        self.assertLess(out.weights[1], out.weights[0])
        cae['RX2'] = replace(cae['RX2'], values=dict(mae=.03, threshold=.04))
        self.assertLess(Filter().process(f).weights[1], out.weights[1])

    def test_solver_improves_synthetic_reflection_alone_and_combined(self):
        frame = inputs()
        modules = load_filters([KEY, 'cir_wls.py'])
        for selection in ([KEY], [KEY, 'cir_wls.py'], ['cir_wls.py', KEY]):
            chain = FilterChain(selection, CFG, modules)
            self.assertEqual(chain.solver_keys, selection)
            result = chain.run(2, 10.02, 255, *LS, RANGES[0], DTS, 0., frame.rsl_dbm,
                               frame.sensors, inference=frame.inference)
            self.assertLess(dist(result[:2], TARGET), dist(LS, TARGET))
            self.assertEqual(result[2], RANGES[0])
            self.assertIsNone(chain.status(2)['nlos_wls']['fallback'])

    def test_blink_status_separates_usb_age_from_unfinished_work(self):
        with closing(WebViewer(CFG)) as viewer, patch('host.classes.blink_pipeline.monotonic_ns') as now:
            pipe = BlinkPipeline(SimpleNamespace(config=CFG, viewer=viewer, tracker=SimpleNamespace(roles=NAMES)))
            viewer.blink_status = pipe.status
            self.assertIsNone(viewer.snapshot()['blink_timing']['last_ms'])
            now.return_value = 1_000_000_000
            for mac in (2, 3):
                pipe.begin(mac, 'RX1', 1, bytes((0, 0, 1)))
            pipe.current.solve = lambda wall: None
            pipe._release(next(reversed(pipe.groups)), expired=True)
            pipe.dispatch()
            now.return_value = 3_500_000_000
            pipe.begin(3, 'RX1', 2, bytes((0, 0, 2)))
            state = viewer.snapshot()
            self.assertEqual(state['blink_buffer'], (1, 1024))
            self.assertEqual(state['blink_timing']['tags'], {
                2: dict(rx_age_ms=2500, pending_ms=None),
                3: dict(rx_age_ms=0, pending_ms=2500)})
            pipe._run_blink(pipe.work[0])
            self.assertIsNone(pipe.status()['blink_timing']['tags'][3]['pending_ms'])

    def test_sync_completion_order_one_worker_and_buffer_units(self):
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0, span=None, trail=400, true_xy=None)
        session = RealtimeSession(args, CFG, Tracker(0., 0., CFG, make_xy_solver(POS)))
        session.sensors = SensorLog()
        viewer = session.viewer
        viewer.set_filters([KEY])
        pipe = BlinkPipeline(session, capacity=2)
        started, resume = Event(), Event()
        events = []
        for name, runner in viewer.networks.runners.items():
            def predict(inputs, name=name, predict=runner.model.predict):
                events.append((get_ident(), name))
                started.set()
                resume.wait(3)
                return predict(inputs)
            runner.model.predict = predict

        def begin(mac, seq, missing=False):
            for i, name in enumerate(NAMES):
                pipe.begin(mac, name, seq*10+i, bytes((0, 0, seq)))
                if not missing or i != 3:
                    pipe.wave(mac, name, dict(sample(name), rx_ts40=seq*10+i, blink_seq=seq, wall_s=time.time()))
            pipe.tag_imu(mac, NAMES[0], [dict(wall_s=time.time(), blink_seq=seq, xyz_mg=[0, 0, 1000])])

        def complete(mac, seq):
            timing = BlinkTiming(0, tuple(seq*10+i for i in range(4)), (0,)*4)
            def solve(wall):
                events.append((get_ident(), (mac, seq)))
                return (wall, seq, *LS, RANGES[0], DTS, [-62.]*4, timing), None
            pipe.prepared(mac, seq, timing, solve)
            pipe.dispatch()

        pipe.start()
        try:
            begin(2, 7)
            begin(3, 7)
            self.assertEqual(pipe.buffer(), (0, 2))
            complete(3, 7)
            self.assertTrue(started.wait(2))
            complete(2, 7)
            begin(3, 8)
            complete(3, 8)
            state = viewer.snapshot()
            self.assertEqual(state['blink_buffer'], (2, 2))
            self.assertIsNone(state['blink_timing']['last_ms'])
            self.assertTrue(all(tag['pending_ms'] is not None for tag in state['blink_timing']['tags'].values()))
            self.assertEqual(len(events), 1)
            resume.set()
            begin(2, 8, missing=True)
            complete(2, 8)
        finally:
            resume.set()
            pipe.close()
        self.assertEqual(pipe.buffer(), (0, 2))
        timing = viewer.snapshot()['blink_timing']
        self.assertGreaterEqual(timing['last_ms'], 0)
        self.assertTrue(all(tag['pending_ms'] is None for tag in timing['tags'].values()))
        self.assertEqual(pipe.rejected, 1)
        self.assertIn('CIR 누락 · RX4', pipe.last_reason)
        self.assertEqual({tid for tid, _ in events}, {pipe.compute.ident})
        modules = ['cnn_nlos', 'cae_nlos']
        self.assertEqual([name for _, name in events], modules*4+[(3, 7)]+modules*4+[(2, 7)]+
                         modules*4+[(3, 8)]+modules*3+[(2, 8)])
        self.assertEqual(len(viewer._tags[2]._tag_imu), 2)
        viewer.close()

    def test_viewer_and_replay_use_real_models(self):
        frame = inputs()
        with TemporaryDirectory() as directory, closing(WebViewer(CFG)) as live:
            live.set_filters([KEY])
            with closing(Logger(directory, CFG)) as log:
                for name, row in frame.sensors['blink_cir'].items():
                    log.save_sensor(dict(row, kind='cir', tag_mac=2, anchor=name), b64decode(row['iq48_base64']))
                    live.publish_binary_cir(2, name, row)
                log.record_fix(10.02, 255, *LS, RANGES[0], DTS, frame.rsl_dbm, 0., 0.)
            def publish():
                return live.publish_fix(10.02, *LS, RANGES[0], frame.rsl_dbm, seq=255, dts=DTS)['result']
            value = publish()
            self.assertNotEqual(value[:2], LS)
            with closing(WebViewer(CFG, playback=LogPlayback(log.path))) as viewer:
                state = viewer.snapshot(.02, query={'filters': ['["nlos_wls.py"]']})
                self.assertIsNone(state['filters']['error'])
                self.assertIsNone(state['filters']['nlos_wls']['fallback'])
                np.testing.assert_allclose(state['filtered'][0][1:4], value, atol=1e-6)
            live.set_networks(['cnn_nlos'])
            self.assertIsNone(publish())
            self.assertIn('CNN·CAE', live.snapshot()['filters']['rejected'])
            self.assertTrue(live.snapshot()['filters']['nlos_wls']['fallback'])
