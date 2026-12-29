"""분류·생성 모델의 공통 인터페이스와 실시간 격리를 검증한다."""

from base64 import b64decode, b64encode
from contextlib import closing
from dataclasses import replace
from tempfile import TemporaryDirectory
from threading import get_ident
import unittest
from unittest.mock import patch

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

    def test_models_run_on_caller_in_registration_order(self):
        calls = []

        class Probe(Generator):
            def __init__(self, name):
                self.name = name

            def predict(self, frame):
                calls.append((get_ident(), frame.source.seq, self.name))
                return super().predict(frame)

        net = Networks([])
        perf = ReportLatency()
        names = ('first', 'second')
        net.runners = {k: Runner(k, Probe(k), perf) for k in names}
        for i in range(7, 18):
            net.submit(3, 'RX1', sample(i))
        self.assertEqual(calls, [(get_ident(), i, k) for i in range(7, 18) for k in names])
        self.assertEqual(net.status()['first']['completed'], 11)
        self.assertEqual(net.status()['second']['dropped'], 0)
        self.assertIn('network.second.predict', perf.snapshot()['durations'])

    def test_live_times_per_cir_without_monitor_and_reset_on_toggle(self):
        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=[]))
        with closing(WebViewer(cfg)) as viewer:
            viewer.networks.runners = {k: Runner(k, Generator()) for k in ('a', 'b')}
            def times():
                return viewer.snapshot()['network_mean_us']

            self.assertEqual(times(), {'a': None, 'b': None})
            # 두 모델의 입력 해석, 추론, 출력 검증, 결과 저장까지 각각 측정한다.
            with patch('host.networks.runtime.monotonic_ns', side_effect=[
                    0, 1000, 2000, 3000, 4150, 5000, 6000, 7000, 8000, 10350,
                    11000, 12000, 13000, 14000, 17150, 18000, 19000, 20000, 21000, 25350]):
                viewer.publish_binary_cir(2, 'RX1', sample())
                viewer.publish_binary_cir(3, 'RX2', sample(8))
            self.assertEqual(times(), {'a': 5.15, 'b': 6.35})
            viewer.set_networks(['b', 'a'])
            self.assertEqual(list(times().items()), [('b', 6.35), ('a', 5.15)])
            viewer.set_networks(['b'])
            self.assertEqual(times(), {'b': 6.35})
            viewer.set_networks(['a', 'b'])
            self.assertEqual(times(), {'a': None, 'b': 6.35})

    def test_invalid_output_is_isolated(self):
        row = sample()
        key = Observation.from_row(3, 'RX1', row)
        instance = Generator()
        runner = Runner('bad', instance)
        instance.predict = lambda frame: {'score': np.nan, 'wave': frame.iq}
        self.assertIsNone(runner.run(key, row))
        self.assertEqual(runner.status()['failed'], 1)
        self.assertIsNone(runner.mean_us())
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

    def test_late_blink_preserves_display_order_and_both_observations(self):
        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=[]))
        with closing(WebViewer(cfg)) as viewer:
            for seq in (8, 7):
                viewer.publish_binary_cir(2, 'RX1', dict(sample(seq), wall_s=seq))
                viewer.publish_tag_batch(2, 'RX1', [dict(wall_s=seq, xyz_mg=[0, 0, 1000])])
            tag = viewer._history(2)
            self.assertEqual(tag._cir['RX1']['blink_seq'], 8)
            self.assertEqual(len(tag._recent_cir['RX1']), 2)
            self.assertEqual([r['wall_s'] for r in tag._tag_imu], [7, 8])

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
