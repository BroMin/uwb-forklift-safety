"""Solver 입력 단계에서 앵커마다 독립적인 거리·거리 변화율을 추정한다."""

FILTER_NAME = '거리 칼만 필터'

from dataclasses import replace
from math import isfinite

from . import SolverFilter, SolverFrame
from .._kalman import Kalman


class Filter(SolverFilter):
    estimator = Kalman

    def __init__(self):
        self.states = []

    def process(self, frame: SolverFrame) -> SolverFrame | None:
        """거리 [m]가 없는 CSV는 그대로 통과시킨다. 누락된 앵커를 과거 값으로 채우지 않는다."""
        if not frame.ranges_m:
            return frame
        used = frame.accepted or (True,)*len(frame.anchors)
        if len(frame.ranges_m) != len(frame.anchors) or any(
                ok and not (isfinite(d) and d > 0) for d, ok in zip(frame.ranges_m, used)):
            return None
        if not self.states:
            self.states = [self.estimator() for _ in frame.anchors]
        points = [state.update(frame, d) if ok else (d, 0.)
                  for state, d, ok in zip(self.states, frame.ranges_m, used)]
        if any(ok and (p is None or not isfinite(p[0]) or p[0] <= 0) for p, ok in zip(points, used)):
            return None
        ranges = tuple(p[0] for p in points)
        return replace(frame, ranges_m=ranges, master_distance_m=ranges[0])
