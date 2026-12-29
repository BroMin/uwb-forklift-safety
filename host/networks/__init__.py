"""CIR 모델의 입력, 전처리 및 이름이 있는 다중 출력 계약."""

from base64 import b64decode
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping, Protocol

import numpy as np


@dataclass(frozen=True, slots=True)
class Observation:
    """태그·앵커·Blink·수신 시각 [tick, s]으로 동일한 원본 CIR을 식별한다."""

    mac: int
    anchor: str
    seq: int
    rx_ts40: int
    wall_s: float

    @classmethod
    def from_row(cls, mac, anchor, row):
        return cls(mac, anchor, row['blink_seq'], row['rx_ts40'], row['wall_s'])


@dataclass(frozen=True, slots=True)
class CirInput:
    """단일 수신기의 I/Q [표본, 2], 창 시작 표본 번호, 첫 경로 [1/64 표본], 수신 세기 [0.01 dBm]."""

    source: Observation
    iq: np.ndarray
    sample_start: int
    fp_index_q6: int | None
    rsl_cdbm: int | None
    fsl_cdbm: int | None

    @classmethod
    def decode(cls, source, row):
        data = b64decode(row['iq48_base64'], validate=True)
        if not data or len(data) % 6 or len(data) > 1016*6:
            raise ValueError('CIR 표본 수 오류')
        packed = np.ndarray((len(data)//6, 2), '<i4', data + bytes(1), strides=(6, 3))
        iq = packed << 14 >> 14
        iq.flags.writeable = False
        return cls(source, iq, row.get('sample_start', 0), row.get('fp_index_q6'),
                   row.get('rsl_cdbm'), row.get('fsl_cdbm'))


@dataclass(frozen=True, slots=True)
class Output:
    """출력 의미, 축별 크기(None은 가변 길이), 단위. 스칼라는 (), 생성 CIR은 (N, 2)."""

    kind: str
    shape: tuple[int | None, ...]
    unit: str = ''

    def validate(self, value):
        data = np.asarray(value)
        if (data.dtype.kind not in 'biuf' or not data.size or data.nbytes > 1024*1024
                or data.ndim != len(self.shape)
                or any(d is not None and d != size for d, size in zip(self.shape, data.shape))
                or not np.isfinite(data).all()):
            raise ValueError(f'{self.kind} 출력 형식 오류')
        if self.kind == 'cir_iq' and (data.ndim != 2 or data.shape[1] != 2):
            raise ValueError('생성 CIR은 I/Q 두 열이어야 합니다.')
        # 모델이 다음 호출에서 버퍼를 재사용해도 기존 결과와 원본은 변하지 않는다.
        return np.frombuffer(data.tobytes(), dtype=data.dtype).reshape(data.shape)


class Network(Protocol):
    """로컬 Model 클래스의 계약. 필요한 텐서와 조건 입력은 모델별 전처리에서 만든다."""

    outputs: Mapping[str, Output]
    layers: tuple

    def predict(self, inputs) -> Mapping[str, np.ndarray]: ...


@dataclass(frozen=True, slots=True)
class Result:
    model_id: str
    source: Observation
    specs: Mapping[str, Output]
    values: Mapping[str, np.ndarray]

    @classmethod
    def checked(cls, model_id, source, specs, values):
        if not isinstance(values, Mapping) or values.keys() != specs.keys():
            raise ValueError('모델 출력 이름 불일치')
        tensors = {name: spec.validate(values[name]) for name, spec in specs.items()}
        return cls(model_id, source, specs, MappingProxyType(tensors))
