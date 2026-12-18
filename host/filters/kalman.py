"""드리프트 보정 좌표에서 태그의 상대 위치와 속도를 추정한다."""

FILTER_NAME = '칼만 필터 · 2D 등속 모델'

from dataclasses import replace
from math import isfinite

from ..common.constants import POSITION_LIMIT_M
from .base import Frame


MEASUREMENT_STD_M = 0.09       # 축별 위치 측정 표준편차 [m]
ACCEL_PSD = 2.0                # 연속 백색 가속도 잡음의 세기 [m²/s³]
INITIAL_SPEED_STD_MPS = 2.0    # 초기 속도 표준편차 [m/s]
RESET_GAP_S = 0.5              # 마지막 유효 관측 이후 초기화 간격 [s]
GATE_SQUARED = 16.0            # 두 축을 합친 정규화 잔차 제곱 상한


class Filter:
    """X, Y축에 같은 잡음 모델을 적용해 두 축이 2×2 공분산 하나를 공유한다."""

    def __init__(self):
        self.last = None
        self.candidate = None

    def _start(self, t, x, y):
        self.last = t
        self.x, self.y = x, y
        self.vx = self.vy = 0.
        self.pp = MEASUREMENT_STD_M ** 2
        self.pv = 0.
        self.vv = INITIAL_SPEED_STD_MPS ** 2
        self.candidate = None

    def _accel_psd(self, frame):
        """등속 모델의 가속도 잡음 세기 [m²/s³]."""
        return ACCEL_PSD

    def process(self, frame: Frame) -> Frame | None:
        """호스트 시각 [s]과 좌표 [m]로 갱신한다. 제외한 관측은 지도에 점을 추가하지 않는다."""
        x, y = frame.xy_m
        if not (abs(x) < POSITION_LIMIT_M and abs(y) < POSITION_LIMIT_M):
            self.candidate = None
            return None
        point = self.update(frame, x, y)
        return replace(frame, xy_m=point) if point is not None else None

    def update(self, frame, x, y=0.):
        """독립 축의 등속 상태를 갱신한다. 단일 거리 [m]에는 두 번째 축의 잔차가 항상 0이다."""
        t = frame.wall_s
        if not isfinite(t):
            self.candidate = None
            return None
        if self.last is None or abs(t - self.last) >= RESET_GAP_S:
            self._start(t, x, y)
            return x, y
        dt = t - self.last
        if dt < 0:
            return None

        #[1]: 직전 유효 시각에서 현재까지의 등속 예측과 가속도 잡음 적분
        q = self._accel_psd(frame)
        px = self.x + dt * self.vx
        py = self.y + dt * self.vy
        pp = self.pp + 2 * dt * self.pv + dt * dt * self.vv + q * dt**3 / 3
        pv = self.pv + dt * self.vv + q * dt**2 / 2
        vv = self.vv + q * dt
        r = MEASUREMENT_STD_M ** 2
        s = pp + r
        dx, dy = x - px, y - py

        #[2]: 단발성 튐은 버리고 새 위치 근처에서 세 번 연속 관측되면 다시 추적한다.
        if dx * dx + dy * dy > GATE_SQUARED * s:
            count = 1
            if self.candidate is not None:
                ct, cx, cy, n = self.candidate
                if t > ct and (x - cx)**2 + (y - cy)**2 <= GATE_SQUARED * 2 * r:
                    count += n
            if count < 3:
                self.candidate = t, x, y, count
                return None
            self._start(t, x, y)
            return x, y

        #[3]: 양 축의 위치·속도를 갱신한다. TWR 및 원본 관측은 그대로 둔다.
        kp, kv = pp / s, pv / s
        self.x, self.y = px + kp * dx, py + kp * dy
        self.vx += kv * dx
        self.vy += kv * dy
        self.pp, self.pv, self.vv = r * kp, r * kv, vv - kv * pv
        self.last = t
        self.candidate = None
        return self.x, self.y
