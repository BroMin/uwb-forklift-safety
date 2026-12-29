"""가장 최근의 표본 세 개에서 축별 중앙값을 구한다."""

FILTER_NAME = '중앙값 · 3표본'
DEFAULT_ENABLED = False

from collections import deque
from statistics import median


class Filter:
    def __init__(self):
        self.rows = deque(maxlen=3)

    def process(self, xyz_mg, dt_s):
        self.rows.append(xyz_mg)
        return tuple(median(axis) for axis in zip(*self.rows))
