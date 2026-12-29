"""거리와 좌표의 등속 추정에 공통으로 쓰는 칼만 상태와 잡음 모델."""

from collections import deque
from math import exp, hypot, isfinite

from ..common.imu_motion import MAX_GAP_S, motion_mg
from .imu.low_pass import low_pass


MEASUREMENT_STD_M = 0.09       # 축별 위치 측정 표준편차 [m]
ACCEL_PSD = 2.0                # 연속 백색 가속도 잡음의 세기 [m²/s³]
INITIAL_SPEED_STD_MPS = 2.0    # 초기 속도 표준편차 [m/s]
RESET_GAP_S = 0.5              # 마지막 유효 관측 이후 초기화 간격 [s]
GATE_SQUARED = 16.0            # 두 축을 합친 정규화 잔차 제곱 상한


class Kalman:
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


QUIET_PSD = .03        # 상대 위치가 안정된 구간 [m²/s³]
ACTIVE_PSD = 4.        # 가속·감속 구간 [m²/s³]
CHANGE_MG = 25.        # 약 100 ms 동안의 3축 변화량 [mg]


class MotionInput:
    """각 거리·좌표 필터가 원본 IMU로 자체 5 Hz 저역통과 이력을 유지한다."""

    needs_motion = True

    def __init__(self):
        super().__init__()
        self.history = {}

    def process(self, frame):
        data = frame.sensors
        if data is not None and 'imu' in data:
            for name, rows in [('tag', data['imu']), *data['anchor_imu'].items()]:
                history = self.history.setdefault(name, deque(maxlen=128))
                for row in rows:
                    t = row['wall_s']
                    dt = t-history[-1]['wall_s'] if history else 0.
                    if not 0 <= dt <= MAX_GAP_S:
                        history.clear()
                    previous = history[-1]['xyz_filtered_mg'] if history else None
                    history.append(dict(wall_s=t, xyz_filtered_mg=low_pass(previous, row['xyz_mg'], dt)))
            data['motion_mg'] = motion_mg(frame.wall_s, self.history['tag'],
                                         {k: self.history[k] for k in data['anchor_imu']})
        return super().process(frame)


class AdaptiveKalman(Kalman):
    """가속도는 운동의 단서로만 쓰고 이동 방향은 UWB에서 추정한다."""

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
