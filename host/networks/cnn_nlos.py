"""공개 Fontaine 계열 CNN의 앵커별 LOS/NLOS 분류."""

MODEL_NAME = 'CNN · LOS/NLOS 분류'

import numpy as np

from . import Output
from ._nlos import Weights, sigmoid


class Model(Weights):
    outputs = {'nlos': Output('probability', ()), 'los': Output('probability', ())}

    def predict(self, inputs):
        x = np.maximum(self.conv(inputs, 'conv2d'), 0)
        x = np.maximum(x[::2], x[1::2])
        x = np.maximum(self.conv(x, 'conv2d_1', block=5), 0)
        x = self.norm(self.conv(x, 'conv2d_2'), 4)
        x = self.norm(self.dense(x.ravel(), 'dense_1'), 5)
        x = np.maximum(self.dense(x, 'dense_2'), 0)
        x = np.maximum(self.dense(x, 'dense_3'), 0)
        x = sigmoid(self.dense(x, 'dense_4'))
        logits = self.dense(x, 'dense_5')
        prob = np.exp(logits - logits.max())
        los, nlos = prob/prob.sum()
        return {'nlos': nlos, 'los': los}
