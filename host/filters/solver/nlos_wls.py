"""같은 Blink의 CNN 분류 점수와 LOS 파형 복원 오차로 거리 관측의 상대 가중치를 정한다."""

FILTER_NAME = 'CNN + CAE 신뢰도 · 가중 최소제곱 (WLS)'

from dataclasses import replace
from math import dist, isfinite

from ...common.constants import WRAP
from ...networks import Observation
from . import SolverFilter, SolverFrame
from .cir_wls import MIN_MASTER_SCORE, MIN_WEIGHT, confidence as cir_confidence
from .signal_quality import MARGIN_M


def confidence(cnn, cae):
    """동일 CIR의 두 Result에서 상대 신뢰도 0~1을 계산한다. 교정된 확률은 아니다."""
    if cnn is None or cae is None or cnn.source != cae.source:
        return None
    p = float(cnn.values['nlos'])
    error = float(cae.values['mae'])
    threshold = float(cae.values['threshold'])
    if not (0 <= p <= 1 and isfinite(error) and error >= 0 and isfinite(threshold) and threshold > 0):
        return None
    # 복원 오차가 공개 LOS 기준과 같으면 CNN의 LOS 점수를 절반으로 낮춘다.
    return (1-p) / (1+(error/threshold)**2)


class Filter(SolverFilter):
    needs_inference = True
    needs_cir = True
    status = None

    def process(self, frame: SolverFrame) -> SolverFrame | None:
        """유효 앵커의 결과가 모두 있을 때만 적용한다. 기존 거리, 제외 마스크, 기준 시각은 유지한다."""
        rows = (frame.sensors or {}).get('blink_cir', {})
        models = frame.inference or {}
        scores = dict.fromkeys(frame.anchors)
        used = frame.accepted or (True,)*len(frame.anchors)
        neural = dict.fromkeys(frame.anchors)
        for i, name in enumerate(frame.anchors):
            row = rows.get(name)
            cnn = models.get('cnn_nlos', {}).get(name)
            cae = models.get('cae_nlos', {}).get(name)
            if not used[i] or not row or cnn is None or row['blink_seq'] != frame.blink_seq:
                continue
            if frame.timing and row['rx_ts40'] != frame.timing.rx[i] % WRAP:
                continue
            if cnn.source == Observation.from_row(frame.tag_mac, name, row):
                neural[name] = confidence(cnn, cae)
                if neural[name] is not None:
                    shape = frame.quality[i] if frame.quality else cir_confidence(row)
                    scores[name] = neural[name] * (shape if shape is not None else 1.)

        # 신호가 정상이어도 시각 오류로 거리차가 앵커 간격을 초과할 수 있다.
        # 마스터를 보존하고 한 슬레이브만 모순되며 세 관측 이상이 남을 때에만 재계산한다.
        reason = None
        reject = False
        excluded = []
        ranges = frame.ranges_m
        if len(ranges) != len(used) or sum(used) < 3 or not used[0]:
            reason = '거리 정보 부족'
        elif not isfinite(ranges[0]) or ranges[0] <= 0:
            reason = '마스터 거리 이상'
        elif any(ok and q is None for ok, q in zip(used, scores.values())):
            reject = True
            missing = [k for k, ok in zip(frame.anchors, used) if ok and not rows.get(k)]
            if missing:
                reason = 'CIR 누락 · ' + ', '.join(missing)
            else:
                gaps = [k for k, ok in zip(frame.anchors, used) if ok and scores[k] is None]
                reason = '동일 CIR의 CNN·CAE 결과 누락 또는 불일치 · ' + ', '.join(gaps)
        elif scores[frame.anchors[0]] < MIN_MASTER_SCORE:
            reason = '마스터 신뢰도 낮음'
        else:
            origin = frame.positions_m[0]
            suspect = [i for i, r in enumerate(ranges) if i and used[i] and
                       (not isfinite(r) or r <= 0 or abs(r-ranges[0]) > dist(origin, frame.positions_m[i])+MARGIN_M)]
            if len(suspect) == 1 and sum(used) >= 4:
                excluded = [frame.anchors[suspect[0]]]
                used = tuple(ok and i != suspect[0] for i, ok in enumerate(used))
                frame = replace(frame, accepted=used)
            elif suspect:
                reason = '일관된 거리 부족'

        if reason is None:
            # 최상위 관측을 1로 두고 낮은 신뢰도의 영향을 줄인다. 물리 신호 점수는 한 번만 반영한다.
            active = [q for ok, q in zip(used, scores.values()) if ok]
            best = max(active)
            if best-min(active) < 1e-6:
                reason = '동일 신뢰도'
            else:
                base = frame.weights or (1.,)*len(used)
                weights = tuple(min(w, max(MIN_WEIGHT, (q/best)**3)) if ok else w
                                for w, ok, q in zip(base, used, scores.values()))
                frame = replace(frame, weights=weights)
        self.status = dict(scores=scores, neural=neural, rejected=reject, fallback=reason, seq=frame.blink_seq, excluded=excluded,
                           weights={k: w for k, w, ok in zip(frame.anchors, frame.weights, used) if ok and not reason})
        return None if reject else frame
