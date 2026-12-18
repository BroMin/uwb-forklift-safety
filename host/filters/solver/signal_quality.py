"""태그의 공통 TX와 앵커별 RX 관측을 거리 필터보다 먼저 검사한다."""

FILTER_NAME = 'TX·RX 유효성 · CIR / FSL / RSL'

from dataclasses import replace
from itertools import combinations
from math import dist, isfinite

from ...common.constants import CNT_M, WRAP
from . import SolverFilter, SolverFrame
from .cir_wls import confidence

MIN_SCORE = .15
MIN_MASTER = .25
MARGIN_M = .15


def power_score(dbm, floor):
    """수신 전력 [dBm]을 실험용 하한부터 20 dB 구간에서 0~1로 환산한다."""
    if dbm is None or not isfinite(dbm) or not -120 < dbm < 0:
        return 0.
    return min(1., max(0., (dbm-floor)/20))


class Filter(SolverFilter):
    needs_cir = True
    status = None

    def __init__(self):
        self.last = None

    def process(self, frame: SolverFrame) -> SolverFrame | None:
        """거리차·시각·신호 품질이 일치하는 마스터 포함 최대 앵커 집합을 선택한다."""
        anchors, pos, ranges = frame.anchors, frame.positions_m, frame.original_ranges_m
        if not ranges:
            self.status = dict(tx='거리 정보 없음', scores={}, used=[], seq=frame.blink_seq)
            return frame
        raw = frame.timing
        rows = (frame.sensors or {}).get('blink_cir', {})
        tx = '원시 시각 없음'
        valid_tx = isfinite(ranges[0]) and .05 < ranges[0] < 60
        last = self.last if self.last and 0 <= frame.wall_s-self.last[0] < .5 else None
        if raw:
            # TX 자체에는 CIR이 없다. TWR 시간 관계가 맞고 이전 TX보다 나중인지 확인한다.
            measured = (raw.rx[0] - (raw.tx - raw.offsets[0])) * CNT_M
            valid_tx &= frame.tag_k_m is not None and abs(measured - (2*ranges[0]+frame.tag_k_m)) <= CNT_M
            if last and raw.tx <= last[1].tx:
                valid_tx = False
            tx = '시각 일치' if valid_tx else '시각 이상'

        scores, missing = [], []
        for i, name in enumerate(anchors):
            row = rows.get(name)
            fsl = raw.fsl_dbm[i] if raw else None
            if fsl is None and row:
                fsl = row['fsl_cdbm']/100
            score = power_score(frame.rsl_dbm[i], -100)
            # 구형 로그 또는 CIR 수집 중단 시 사용 가능한 신호만 보수적으로 반영한다.
            score *= power_score(fsl, -105) if fsl is not None else .6
            shape = confidence(row)
            if shape is None:
                missing.append(name)
                score *= .65
            else:
                score *= shape
            if not isfinite(ranges[i]) or ranges[i] <= 0:
                score = 0.
            if raw:
                if last and raw.rx[i] <= last[1].rx[i]:
                    score = 0.
                if row and row['rx_ts40'] != raw.rx[i] % WRAP:
                    score = 0.
                if i:
                    dt = (raw.rx[i]-raw.offsets[i]) - raw.rx[0] + dist(pos[i], pos[0])/CNT_M
                    if not abs(dt - frame.tdoa_counts[i-1]) <= 1:
                        score = 0.
            scores.append(float(score))

        # 삼각 부등식 두 방향을 확인한다. 마스터 오류는 모든 파생 거리에 영향을 준다.
        usable = [i for i, q in enumerate(scores) if i and q >= MIN_SCORE and (not frame.accepted or frame.accepted[i])]
        keep = ()
        if valid_tx and scores[0] >= MIN_MASTER and (not frame.accepted or frame.accepted[0]):
            for size in range(len(usable), 1, -1):
                choices = []
                for subset in combinations(usable, size):
                    group = (0, *subset)
                    if all(abs(ranges[i]-ranges[j])-MARGIN_M <= dist(pos[i], pos[j])
                           <= ranges[i]+ranges[j]+MARGIN_M for i, j in combinations(group, 2)):
                        choices.append(group)
                if choices:
                    keep = max(choices, key=lambda g: sum(scores[i] for i in g))
                    break
        self.status = dict(tx=tx, scores=dict(zip(anchors, scores)), used=[anchors[i] for i in keep],
                           missing=missing, seq=frame.blink_seq)
        if not keep:
            return None
        if raw:
            self.last = frame.wall_s, raw
        return replace(frame, quality=tuple(scores), accepted=tuple(i in keep for i in range(len(scores))))
