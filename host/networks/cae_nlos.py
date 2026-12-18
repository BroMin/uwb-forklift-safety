"""LOS 전용 1D CAE. 정규화한 진폭 복원 오차는 확률이 아니다."""

MODEL_NAME = 'CAE · LOS 파형 복원'

import numpy as np

from . import Output
from ._nlos import LENGTH, Weights, sigmoid


class Model(Weights):
    outputs = {'wave': Output('cir_magnitude', (LENGTH,)), 'mae': Output('mae', ()),
               'threshold': Output('threshold', ()), 'anomaly': Output('flag', ())}

    def predict(self, inputs):
        x = self.norm(self.conv(inputs, 'conv1d', stride=2), 0)
        x = self.norm(self.conv(x, 'conv1d_1', stride=2), 1)
        code = self.dense(x.ravel(), 'latent_code')
        x = self.dense(code, 'dense').reshape(38, 8)
        x = self.norm(self.upsample(x, 'conv1d_transpose'), 2)
        x = self.norm(self.upsample(x, 'conv1d_transpose_1'), 3)
        wave = sigmoid(self.conv(x, 'conv1d_2')[:LENGTH, 0])
        mae = np.mean(np.abs(inputs[:, 0]-wave))
        threshold = self.weights['threshold']
        return dict(wave=wave, mae=mae, threshold=threshold, anomaly=mae > threshold)
