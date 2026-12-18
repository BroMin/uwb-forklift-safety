"""실제 표본 시간 간격으로 이득을 계산하는 1차 저역통과 필터."""

FILTER_NAME = '저역통과 · 5 Hz'

from math import exp, pi

CUTOFF_HZ = 5.


def low_pass(previous, raw, dt):
    """직전 출력과 3축 가속도 [mg], 표본 간격 [s]을 받아 평활화한다."""
    if previous is None:
        return tuple(raw)
    gain = 1 - exp(-2*pi*CUTOFF_HZ*dt)
    return tuple(p + gain*(v-p) for p, v in zip(previous, raw))


class Filter:
    def __init__(self):
        self.previous = None

    def set_zero(self, xyz_mg):
        self.previous = xyz_mg

    def process(self, xyz_mg, dt_s):
        self.previous = low_pass(self.previous, xyz_mg, dt_s)
        return self.previous
