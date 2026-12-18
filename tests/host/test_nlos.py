"""공개 CNN·CAE에 넣는 CIR 창과 Keras 기준 출력 확인."""

from base64 import b64encode
import unittest

import numpy as np

from host.common.config import DEFAULT_RUN_CONFIG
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
