"""드리프트 보정 좌표에서 태그의 상대 위치와 속도를 추정한다."""

FILTER_NAME = '칼만 필터 · 2D 등속 모델'

from dataclasses import replace

from ...common.constants import POSITION_LIMIT_M
from .._kalman import Kalman
from . import PositionFilter, PositionFrame


class Filter(PositionFilter):
    estimator = Kalman

    def __init__(self):
        self.state = self.estimator()

    def process(self, frame: PositionFrame) -> PositionFrame | None:
        """호스트 시각 [s]과 좌표 [m]로 갱신한다. 제외한 관측은 지도에 점을 추가하지 않는다."""
        x, y = frame.xy_m
        if not (abs(x) < POSITION_LIMIT_M and abs(y) < POSITION_LIMIT_M):
            self.state.candidate = None
            return None
        point = self.state.update(frame, x, y)
        return replace(frame, xy_m=point) if point is not None else None
