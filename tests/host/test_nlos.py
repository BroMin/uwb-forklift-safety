"""공개 CNN·CAE에 넣는 CIR 창과 Keras 기준 출력 확인."""

from base64 import b64decode, b64encode
from contextlib import closing
from tempfile import TemporaryDirectory
import time
from unittest.mock import patch
import unittest

import numpy as np

from host.classes.logger import Logger
from host.classes.log_library import LogPlayback
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.networks import CirInput
from host.networks._nlos import magnitude, normalize
from host.networks.cae_nlos import Model as CAE
from host.networks.cnn_nlos import Model as CNN
from host.networks.runtime import Networks


def sample(seq=2, before=32, after=128, peak=2):
    iq = bytearray(6*(before+after))
    iq[(before+peak)*6] = 100
    return dict(wall_s=10., blink_seq=seq, rx_ts40=seq+5, sample_start=600-before, fp_index_q6=600*64+42,
                iq48_base64=b64encode(iq).decode(), rsl_cdbm=-6200, fsl_cdbm=-6300)


class NlosTests(unittest.TestCase):
    def test_align_first_path_without_shifting_to_strongest_echo(self):
        for before in (0, 32, 50, 95):
            frame = CirInput.decode(None, sample(before=before, peak=13))
            x = normalize(magnitude(frame))
            self.assertEqual(x.shape, (150, 1))
            self.assertEqual(x.argmax(), 63)
        with self.assertRaises(ValueError):
            magnitude(CirInput.decode(None, sample(after=99)))
        with self.assertRaises(ValueError):
            normalize(np.zeros(150))

    def test_reference_outputs(self):
        cnn, cae = CNN(), CAE()
        for center, score, mae in [(52, .0040154, .02261545), (60, .01036671, .05159894)]:
            x = np.exp(-((np.arange(150, dtype=np.float32)[:, None]-center)**2)/8)
            c, a = cnn.predict(x), cae.predict(x)
            self.assertAlmostEqual(float(c['los'] + c['nlos']), 1., places=6)
            self.assertAlmostEqual(float(c['nlos']), score, delta=2e-5)
            self.assertAlmostEqual(float(a['mae']), mae, delta=2e-5)
            self.assertAlmostEqual(float(a['threshold']), .03588381, places=6)
            self.assertEqual(a['anomaly'], center == 60)

    def test_independent_outputs(self):
        networks = Networks(DEFAULT_RUN_CONFIG['neural_networks'])
        row = sample()
        results = networks.match(2, {'RX1': row}, replay=True)
        self.assertEqual(results['cae_nlos']['RX1'].values['wave'].shape, (150,))
        self.assertEqual(results['cnn_nlos']['RX1'].values['nlos'].shape, ())
        networks.select(['cae_nlos'])
        self.assertFalse(networks.match(2, {'RX1': row})['cnn_nlos'])

    def test_live_preview_is_bound_to_its_cir(self):
        cfg = parse_run_config(DEFAULT_RUN_CONFIG)
        with closing(WebViewer(cfg)) as v:
            query = dict(tag=['3'], inference=['1'])
            with patch.object(v.networks, 'submit'):
                original = sample()
                v.publish_binary_cir(3, 'RX1', original)
                v.publish_binary_cir(3, 'RX2', sample(after=64))
                v.networks.match(2, {'RX1': original}, replay=True)
                pending = v.snapshot(query=query)['cir']
                self.assertNotIn('probability', pending['RX1']['nlos'])
                self.assertIn('message', pending['RX2']['nlos'])
                v.networks.match(3, {'RX1': original}, replay=True)
                v.publish_binary_cir(3, 'RX1', dict(sample(), wall_s=10.02, rx_ts40=3))
                pair = v.snapshot(query=query)['cir']['RX1']
                self.assertEqual(pair['rx_ts40'], original['rx_ts40'])
                self.assertEqual(pair['nlos']['offset'], -18)
                self.assertEqual(len(pair['nlos']['wave']), 150)
                self.assertIn('probability', pair['nlos'])
                self.assertNotIn('nlos', original)
                v.publish_binary_cir(3, 'RX1', dict(sample(), wall_s=10.2))
                self.assertNotIn('wave', v.snapshot(query=query)['cir']['RX1']['nlos'])
            v.set_networks(['cae_nlos'])
            v.publish_binary_cir(3, 'RX1', sample(5))
            end = time.monotonic()+3
            while time.monotonic() < end:
                preview = v.snapshot(query=query)['cir']['RX1']['nlos']
                if 'mae' in preview:
                    break
                time.sleep(.005)
            self.assertIn('mae', preview)
            self.assertNotIn('probability', preview)
            self.assertNotIn('nlos', v.snapshot(query=dict(tag=['3']))['cir']['RX1'])
            v.set_networks([])
            self.assertNotIn('nlos', v.snapshot(query=query)['cir']['RX1'])

    def test_playback_preview_uses_local_models_and_caches_same_frame(self):
        cfg = parse_run_config(DEFAULT_RUN_CONFIG)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, cfg)) as log:
                for name in ('RX1', 'RX4'):
                    row = dict(sample(), anchor=name, tag_mac=3, kind='cir')
                    log.save_sensor(row, b64decode(row['iq48_base64']))
                log.record_fix(10.02, 2, 1., 1., 1., [0.]*3, [-62.]*4, 0, 0, tag_mac=3)
            with closing(WebViewer(cfg, playback=LogPlayback(log.path))) as v:
                for _ in range(2):
                    state = v.snapshot(.02, query=dict(tag=['3'], inference=['1']))
                    self.assertEqual(set(state['cir']), {'RX1', 'RX4'})
                    self.assertIn('probability', state['cir']['RX1']['nlos'])
                    self.assertIn('mae', state['cir']['RX4']['nlos'])
                self.assertEqual(v.networks.status()['cae_nlos']['completed'], 2)
