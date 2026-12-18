"""태그와 앵커 보드의 가속도 변화로 UWB 좌표의 추종 속도를 조절한다."""

FILTER_NAME = 'IMU 적응형 칼만 필터'

from math import exp, hypot

from .kalman import ACCEL_PSD, Filter as Kalman


QUIET_PSD = .03        # 상대 위치가 안정된 구간 [m²/s³]
ACTIVE_PSD = 4.        # 가속·감속 구간 [m²/s³]
CHANGE_MG = 25.        # 약 100 ms 동안의 3축 변화량 [mg]


class Filter(Kalman):
    """가속도는 운동의 단서로만 쓰고 이동 방향은 UWB에서 추정한다."""

    needs_motion = True

    def _start(self, t, x, y):
        super()._start(t, x, y)
        self.center = x, y
        self.center_time = t
        self.active_until = self.moving_until = t

    def _accel_psd(self, frame):
        """IMU 급변 직후에는 빨리 추종하고 등속 이동 중에는 일반 칼만 설정을 유지한다."""
        tag, board = (frame.sensors or {}).get('motion_mg', (None, None))
        t = frame.wall_s
        # 직전까지 채택된 좌표만 사용해 단발성 UWB 이상치에 반응하지 않는다.
        cx, cy = self.center
        alpha = 1 - exp(-(self.last-self.center_time)/.18)
        self.center = cx+alpha*(self.x-cx), cy+alpha*(self.y-cy)
        self.center_time = self.last
        if hypot(self.x-cx, self.y-cy) > .10:
            self.moving_until = t + .25
        if tag is None or board is None:
            return ACCEL_PSD
        if max(tag, board) >= CHANGE_MG:
            if t >= self.active_until:
                # 장시간 정지 후 출발할 때 작은 속도 분산 때문에 추종이 늦어지는 것을 막는다.
                self.vv = max(self.vv, .64)
            self.active_until = t + .16
        if t < self.active_until:
            return ACTIVE_PSD
        return ACCEL_PSD if t < self.moving_until else QUIET_PSD
