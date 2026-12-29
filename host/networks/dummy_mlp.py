"""CIR 처리 부하 측정용 미학습 MLP. 출력은 거리·LOS 판정에 사용하지 않는다."""

MODEL_NAME = '더미 MLP · 10 MB'

from functools import lru_cache
from pathlib import Path

import numpy as np

from . import CirInput, Output


def first_path(frame: CirInput):
    """첫 경로 앞 32개를 포함한 128개 복소 표본을 자르고 빈 구간은 0으로 채운다."""
    start = frame.fp_index_q6//64 - frame.sample_start - 32 if frame.fp_index_q6 is not None else 0
    block = np.zeros((128, 2), dtype=np.float32)
    lo, hi = max(0, start), min(len(frame.iq), start+128)
    if hi > lo:
        block[lo-start:hi-start] = frame.iq[lo:hi]
    return block


def normalize(block):
    return block.reshape(-1) / max(1., float(np.abs(block).max()))


@lru_cache(maxsize=1)
def load_parameters():
    """같은 프로세스의 모델들이 읽기 전용 파라미터를 공유한다."""
    widths = (256, 2048, 960, 8)
    params = []
    with np.load(Path(__file__).with_suffix('.npz'), allow_pickle=False) as data:
        for i, (inputs, outputs) in enumerate(zip(widths, widths[1:]), 1):
            weights, bias = data[f'w{i}'], data[f'b{i}']
            if (weights.shape != (outputs, inputs) or bias.shape != (outputs,)
                    or any(v.dtype != np.float32 or not np.isfinite(v).all() for v in (weights, bias))):
                raise ValueError(f'MLP {i}층 가중치 오류')
            weights.flags.writeable = bias.flags.writeable = False
            params.append((weights, bias))
    return tuple(params)


class Model:
    layers = (first_path, normalize)
    outputs = {'embedding': Output('embedding', (8,))}

    def __init__(self):
        self.params = load_parameters()
        self.parameter_bytes = sum(w.nbytes+b.nbytes for w, b in self.params)

    def predict(self, inputs):
        """단일 표본 행렬·벡터 곱은 BLAS 스레드 풀을 사용하지 않는다."""
        x = inputs
        for i, (weights, bias) in enumerate(self.params):
            x = np.einsum('ij,j->i', weights, x) + bias
            if i < len(self.params)-1:
                np.maximum(x, 0., out=x)
        return {'embedding': x}
