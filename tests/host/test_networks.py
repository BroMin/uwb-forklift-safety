"""분류·생성 모델의 공통 인터페이스와 실시간 격리를 검증한다."""

from base64 import b64decode, b64encode
from contextlib import closing
from dataclasses import replace
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest

from host.classes.logger import Logger
from host.classes.log_library import LogPlayback
from host.classes.web_viewer import WebViewer, performance_record
from host.common.positioning import BlinkTiming
from host.filters.position import PositionFilter
from host.filters.solver import SolverFilter

import numpy as np

from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.networks import CirInput, Observation, Output
from host.networks.dummy_mlp import Model
from host.networks.runtime import Networks, Runner
from host.stages.defaults import ReportLatency


def sample(seq=7):
    return dict(wall_s=100., blink_seq=seq, rx_ts40=98, sample_start=2, fp_index_q6=34*64,
                iq48_base64=b64encode(bytes.fromhex('ffff03000002')*128).decode(), rsl_cdbm=-6200, fsl_cdbm=-6300)


class Generator:
    layers = ()
    outputs = {'wave': Output('cir_iq', (None, 2)), 'score': Output('probability', ())}

    def predict(self, frame):
        return {'wave': -frame.iq, 'score': .8}


class TestNetworks(unittest.TestCase):
    def test_fixed_weights_and_declaration(self):
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=['dummy_mlp.py']))
        net = Networks(config.neural_networks)
        model = net.runners['dummy_mlp'].model
        self.assertEqual(model.parameter_bytes, 10_004_256)
        self.assertIs(model.params, Model().params)
        np.testing.assert_allclose(model.predict(np.ones(256, np.float32))['embedding'][:3],
                                   [.6142398, .32703447, .04412985], atol=1e-5)
        with self.assertRaises(ValueError):
            parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=['../foo.py']))
        self.assertFalse(Networks([]).status())

    def test_multiple_outputs_and_exact_identity(self):
        row = sample()
        net = Networks(['dummy_mlp.py'])
        net.runners['gen'] = Runner('gen', Generator())
        results = net.match(3, {'RX2': row}, replay=True)
        self.assertEqual(results['dummy_mlp']['RX2'].values['embedding'].shape, (8,))
        wave = results['gen']['RX2'].values['wave']
        np.testing.assert_array_equal(wave[0], [1, 131072])
        with self.assertRaises(ValueError):
            wave[0] = 0
        self.assertEqual(CirInput.decode(results['gen']['RX2'].source, row).iq[0, 0], -1)
        for mac, anchor, modified in [(2, 'RX2', row), (3, 'RX1', row),
                                       (3, 'RX2', dict(row, rx_ts40=99)), (3, 'RX2', dict(row, wall_s=101))]:
            self.assertFalse(net.match(mac, {anchor: modified})['gen'])

    def test_slow_model_does_not_block_others(self):
        entered, release, fast = Event(), Event(), Event()

        class Slow(Generator):
            def predict(self, frame):
                entered.set()
                release.wait(3)
                return super().predict(frame)

        class Fast(Generator):
            def predict(self, frame):
                fast.set()
                return super().predict(frame)

        net = Networks([])
        perf = ReportLatency()
        net.runners = {'slow': Runner('slow', Slow(), perf), 'fast': Runner('fast', Fast(), perf)}
        try:
            net.submit(3, 'RX1', sample())
            self.assertTrue(entered.wait(2) and fast.wait(2))
            for i in range(8, 18):
                net.submit(3, 'RX1', sample(i))
            self.assertEqual(net.status()['slow']['pending'], 11)
            self.assertEqual(net.status()['slow']['dropped'], 0)
            self.assertFalse(net.match(3, {'RX1': sample()})['slow'])
            release.set()
            net.wait()
            for runner in net.runners.values():
                self.assertEqual([key.seq for key in runner.results], list(range(7, 18)))
        finally:
            release.set()
            net.close()
        self.assertIn('network.fast.predict', perf.snapshot()['durations'])
        self.assertTrue(all(not runner.thread.is_alive() for runner in net.runners.values()))

    def test_invalid_output_is_isolated(self):
        row = sample()
        key = Observation.from_row(3, 'RX1', row)
        instance = Generator()
        runner = Runner('bad', instance)
        instance.predict = lambda frame: {'score': np.nan, 'wave': frame.iq}
        self.assertIsNone(runner.run(key, row))
        self.assertEqual(runner.status()['failed'], 1)
        self.assertIsNone(runner.lookup(key))
        with self.assertRaises(ValueError):
            Output('cir_iq', (None,)).validate([1, 2, 3])

    def test_live_inference_is_shared_only_for_matching_sample(self):
        seen = []

        class Probe:
            needs_inference = True
            sensors = True

            def process(self, frame):
                seen.append(frame.inference['dummy_mlp'].pop('RX1', None))
                return frame

        class Before(Probe, SolverFilter):
            pass

        class After(Probe, PositionFilter):
            pass

        viewer = WebViewer(parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=['dummy_mlp.py'])),
                           filter_modules={'pre': ('pre', Before), 'post': ('post', After)})
        try:
            viewer.set_filters(['pre', 'post'])
            viewer.publish_binary_cir(2, 'RX1', sample())
            end = time.monotonic()+3
            while not viewer.networks.status()['dummy_mlp']['completed'] and time.monotonic() < end:
                time.sleep(.005)
            for stamp in (98, 99):
                timing = BlinkTiming(42, (stamp, 2, 3, 4), (0, 0, 0, 0))
                viewer.publish_fix(100.03, 1, 1, 1, [-62]*4, seq=7, dts=[1, 2, 3], timing=timing)
            self.assertIsNotNone(seen[0])
            self.assertIs(seen[0], seen[1])
            self.assertEqual(seen[2:], [None, None])
            with self.assertRaises(ValueError):
                viewer.set_networks(['unknown'])
            viewer.set_networks([])
            self.assertEqual(viewer.snapshot()['active_networks'], [])
            self.assertFalse(viewer.networks.match(2, {'RX1': sample()})['dummy_mlp'])
            viewer.set_networks(['dummy_mlp'])
            self.assertFalse(viewer.networks.match(2, {'RX1': sample()})['dummy_mlp'])
        finally:
            viewer.close()

    def test_replay_uses_local_model_and_recorded_cir(self):
        seen = []

        class Reader(PositionFilter):
            needs_inference = True

            def process(self, frame):
                seen.append(frame.inference['dummy_mlp']['RX1'].source)
                return frame

        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=['dummy_mlp.py']))
        with TemporaryDirectory() as directory:
            other = replace(cfg, neural_networks=['not_installed.py'])
            with closing(Logger(directory, other)) as log:
                row = dict(sample(), tag_mac=3, kind='cir', anchor='RX1')
                log.save_sensor(row, b64decode(row['iq48_base64']))
                log.record_fix(100.02, 7, 1., 1., 1., [0.]*3, [-62.]*4, 0, 0, tag_mac=3)
            viewer = WebViewer(cfg, playback=LogPlayback(log.path), filter_modules={'read': ('read', Reader)})
            state = viewer.snapshot(.02, query={'tag': ['3'], 'filters': ['["read"]']})
            self.assertIsNone(state['filters']['error'])
            self.assertEqual(seen, [Observation.from_row(3, 'RX1', row)])

    def test_runtime_tables_receive_disjoint_stages(self):
        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=['dummy_mlp.py']))
        perf = ReportLatency()
        with closing(WebViewer(cfg, performance=perf)) as v:
            v.set_filters(['range_kalman.py', 'kalman.py'])
            v.publish_tag_batch(2, 'RX1', [dict(wall_s=100., xyz_mg=[0, 0, 1000])])
            v.publish_anchor_batch('RX1', [dict(wall_s=100., xyz_mg=[0, 0, 1000])])
            v.publish_fix(100.01, 1, 1, 1, [-62]*4, seq=7, dts=[1, 2, 3])
            v.networks.match(2, {'RX1': sample()}, replay=True)
            snapshot = perf.snapshot()
            v.publish_performance(snapshot)
            record = performance_record(snapshot)
            for key in ('startup.networks', 'synchronization.sensors', 'imu.tag.filter', 'imu.anchor.speed',
                        'imu.tag.speed', 'imu.tag.zero', 'solver.range_kalman.py', 'positioning.filtered',
                        'post.kalman.py', 'positioning.chain', 'network.dummy_mlp.predict',
                        'network.dummy_mlp.layer.1.first_path', 'network.dummy_mlp.output'):
                self.assertEqual(record['durations'][key]['count'], 1, key)
            self.assertEqual(record['networks']['dummy_mlp']['completed'], 1)
