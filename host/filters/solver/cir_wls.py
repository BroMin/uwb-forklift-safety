"""같은 Blink의 첫 경로 주변 CIR로 거리 잔차의 상대 가중치를 정한다."""

from base64 import b64decode
from dataclasses import replace
from math import isfinite

import numpy as np

from ...common.constants import WRAP
from . import SolverFilter, SolverFrame

FILTER_NAME = 'CIR 신뢰도 · 가중 최소제곱 (WLS)'
WINDOW = 32
MIN_WEIGHT = .2
MIN_MASTER_SCORE = .25


def confidence(row):
    """첫 경로 창 CIR(dict)에서 상대 신뢰도 0~1을 구한다. 입력이 부족하면 None이다."""
    if not row or not all(k in row for k in ('sample_start', 'fp_index_q6', 'rsl_cdbm', 'fsl_cdbm', 'iq48_base64')):
        return None
    if not (-12000 < row['fsl_cdbm'] < 0 and -12000 < row['rsl_cdbm'] < 0):
        return None
    first = row['fp_index_q6'] // 64 - row['sample_start']
    try:
        iq = b64decode(row['iq48_base64'], validate=True)
    except (ValueError, TypeError):
        return None
    if first < 0 or len(iq) % 6 or first + WINDOW > len(iq) // 6:
        return None

    #[1]: 3바이트씩 저장한 I/Q의 하위 18비트를 부호 확장하고 제곱 전에 실수로 변환
    block = iq[first*6:(first+WINDOW)*6] + b'\0'
    raw = np.ndarray((WINDOW, 2), '<i4', block, strides=(6, 3))
    values = (raw << 14 >> 14).astype(float)
    power = np.einsum('ij,ij->i', values, values)
    peak = int(power.argmax())
    if not power[peak] > 0:
        return None

    #[2]: 초기 에너지 비율, 늦은 최대 피크와 전체·첫 경로 전력 차를 반영한 경험적 점수
    early = float(power[:4].sum() / power.sum())
    gap_db = max(0, row['rsl_cdbm'] - row['fsl_cdbm']) / 100
    return early / (1 + (max(0, peak-3)/4)**2 + (gap_db/6)**2)


class Filter(SolverFilter):
    """태그별 CIR 점수와 직전 적용 상태를 유지한다. TWR과 원래 거리 관측은 보존한다."""
    needs_cir = True
    status = None

    def process(self, frame: SolverFrame) -> SolverFrame:
        """마스터를 공유하는 TWR·TDoA 관측에서 기준 경로가 약하면 재계산을 보류한다."""
        rows = (frame.sensors or {}).get('blink_cir', {})
        scores = dict(zip(frame.anchors, frame.quality))
        if not scores:
            for i, k in enumerate(frame.anchors):
                row = rows.get(k)
                if row and frame.timing and row['rx_ts40'] != frame.timing.rx[i] % WRAP:
                    row = None
                scores[k] = confidence(row)
        reason = None
        if len(frame.ranges_m) != len(scores) or len(scores) < 3:
            reason = '거리 정보 부족'
        elif not all(isfinite(d) and d > 0 for i, d in enumerate(frame.ranges_m)
                     if not frame.accepted or frame.accepted[i]):
            reason = '거리 이상'
        elif None in scores.values():
            reason = 'CIR 부족'
        elif scores[frame.anchors[0]] < MIN_MASTER_SCORE:
            reason = '마스터 신뢰도 낮음'
        else:
            weights = [MIN_WEIGHT + (1-MIN_WEIGHT)*score for score in scores.values()]
            if max(weights) - min(weights) < 1e-6:
                reason = '동일 가중치'
            else:
                if frame.weights:
                    weights = [min(w, prev) for w, prev in zip(weights, frame.weights, strict=True)]
                frame = replace(frame, weights=tuple(weights))
        self.status = dict(scores=scores, fallback=reason, seq=frame.blink_seq)
        return frame
