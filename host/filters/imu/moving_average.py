"""가장 최근의 표본 다섯 개에서 축별 산술평균을 구한다."""

FILTER_NAME = '이동평균 · 5표본'
DEFAULT_ENABLED = False

from collections import deque


class Filter:
    def __init__(self):
        self.rows = deque(maxlen=5)

    def process(self, xyz_mg, dt_s):
        self.rows.append(xyz_mg)
        return tuple(sum(axis)/len(self.rows) for axis in zip(*self.rows))
