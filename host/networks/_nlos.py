"""Santamaria-Pedrón 등의 공개 Keras 체크포인트에 맞춘 단일 CIR 추론 연산."""

from functools import lru_cache
from pathlib import Path

import numpy as np


LENGTH = 150
FIRST = 50  # 공개 LOS 교정 파형의 주 피크는 대체로 51~53번에 있다.


def magnitude(frame):
    """첫 경로를 50번에 맞춘다. 반사 구간이 부족한 프레임은 판정하지 않는다."""
    if frame.fp_index_q6 is None:
        raise ValueError('첫 경로 정보 없음')
    first = frame.fp_index_q6//64 - frame.sample_start
    end = first + LENGTH - FIRST
    if first < 0 or end > len(frame.iq):
        raise ValueError('첫 경로 포함 뒤 100표본 필요')
    iq = frame.iq[max(0, first-FIRST):end].astype(np.float32)
    return np.hypot(iq[:, 0], iq[:, 1])


def normalize(values):
    """실측 구간의 진폭을 0~1로 변환한 뒤 부족한 첫 경로 앞부분만 0으로 채운다."""
    low = values.min()
    scale = values.max() - low
    if scale <= 0:
        raise ValueError('CIR 진폭 변화 없음')
    x = np.zeros((LENGTH, 1), np.float32)
    x[-len(values):, 0] = (values-low)/(scale+1e-9)
    return x


@lru_cache(maxsize=2)
def parameters(name):
    with np.load(Path(__file__).with_name(name+'.npz'), allow_pickle=False) as src:
        weights = dict(src)
    for param in weights.values():
        if not np.isfinite(param).all():
            raise ValueError(f'{name} 가중치 오류')
        param.flags.writeable = False
    return weights


def sigmoid(x):
    return 1/(1+np.exp(-np.clip(x, -80, 80)))


class Weights:
    """Keras channels_last 형식. 모델이 달라도 같은 전처리와 순전파 연산을 사용한다."""

    layers = (magnitude, normalize)
    share_preprocessing = True  # CNN과 CAE가 같은 CIR의 정규화 파형을 읽기 전용으로 사용한다.

    def __init__(self):
        self.weights = parameters(self.__module__.split('.')[-1])
        self.scales = {k[:-2]: v / np.sqrt(self.weights[k[:-2]+'_3'] + .001)
                       for k, v in self.weights.items() if k.startswith('batch_normalization') and k.endswith('_0')}
        self.parameter_bytes = sum(v.nbytes for k, v in self.weights.items() if k != 'threshold')

    def pair(self, key):
        return self.weights[key+'_0'], self.weights[key+'_1']

    def dense(self, x, key):
        w, b = self.pair(key)
        return np.einsum('i,ij->j', x, w) + b

    def norm(self, x, index):
        key = 'batch_normalization'+(f'_{index}' if index else '')
        mean, bias = self.weights[key+'_2'], self.weights[key+'_1']
        return (np.maximum(x, 0)-mean)*self.scales[key]+bias

    def conv(self, x, key, stride=1, block=None):
        """시간 축 SAME 패딩. 짝수 크기 커널은 오른쪽에 한 표본 더 채운다."""
        w, b = self.pair(key)
        width = len(w)
        pad = width - 1 - (len(x)-1) % stride
        data = np.zeros((len(x)+pad, x.shape[1]), np.float32)
        data[pad//2:pad//2+len(x)] = x
        # 연속 배열에서 커널 폭만큼의 행을 한 창으로 본다. 마지막 창까지 버퍼 경계를 검사한다.
        count = (len(data)-width)//stride + 1
        windows = np.ndarray((count, width*x.shape[1]), data.dtype, buffer=data,
                             strides=(stride*data.strides[0], data.itemsize))
        # 큰 커널은 시간 축을 나눠 작은 행렬 곱으로 처리한다. BLAS 스레드 경쟁을 줄인다.
        rows = block or len(windows)
        out = windows.reshape(len(windows)//rows, rows, -1) @ w.reshape(-1, len(b))
        return out.reshape(len(windows), len(b)) + b

    def upsample(self, x, key):
        """커널 5, 스트라이드 2인 전치 합성곱. 양쪽 패딩 1, 2를 제외한다."""
        w, b = self.pair(key)
        y = np.zeros((2*len(x)+3, len(b)), np.float32)
        for i, kernel in enumerate(w):
            y[i:i+2*len(x):2] += x @ kernel.T
        return y[1:-2]+b
