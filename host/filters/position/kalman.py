"""드리프트 보정 좌표에서 태그의 상대 위치와 속도를 추정한다."""

FILTER_NAME = '칼만 필터 · 등속 모델'

from dataclasses import replace
from copy import copy

from ...common.constants import POSITION_LIMIT_M
from .._kalman import Kalman
from . import PositionFilter, PositionFrame


class Filter(PositionFilter):
    estimator = Kalman

    def __init__(self):
        self.state = self.estimator()

    def process(self, frame: PositionFrame) -> PositionFrame | None:
        """호스트 시각 [s]과 좌표 [m]로 갱신한다. 제외한 관측은 지도에 점을 추가하지 않는다."""
        x, y = frame.xy_m[:2]
        if len(frame.xy_m) == 3:
            if not all(abs(v) < POSITION_LIMIT_M for v in frame.xy_m):
                return None
            if not hasattr(self, "vertical"):
                self.vertical = self.estimator()
            horizontal, vertical = copy(self.state), copy(self.vertical)
            point = horizontal.update(frame, x, y)
            height = vertical.update(frame, frame.xy_m[2])
            if point is None or height is None:
                # 거부된 축도 연속된 새 위치 후보는 보존해야 재추적할 수 있다.
                self.state.candidate = horizontal.candidate
                self.vertical.candidate = vertical.candidate
                return None
            self.state, self.vertical = horizontal, vertical
            return replace(frame, xy_m=(*point, height[0]))
        if not (abs(x) < POSITION_LIMIT_M and abs(y) < POSITION_LIMIT_M):
            self.state.candidate = None
            return None
        point = self.state.update(frame, x, y)
        return replace(frame, xy_m=point) if point is not None else None
