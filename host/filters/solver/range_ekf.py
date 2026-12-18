"""태그별 등속 예측을 앵커까지의 비선형 거리 관측으로 갱신한다."""

FILTER_NAME = '거리 EKF · 위치와 속도'

from dataclasses import replace

import numpy as np

from ...common.constants import POSITION_LIMIT_M
from ...common.positioning import solve_xy
from . import SolverFilter, SolverFrame
from .._kalman import ACCEL_PSD, INITIAL_SPEED_STD_MPS, MEASUREMENT_STD_M, RESET_GAP_S


class Filter(SolverFilter):
    needs_solution = True
    status = None

    def __init__(self):
        self.last = None
        self.identity = np.eye(4)

    def process(self, frame: SolverFrame) -> SolverFrame | None:
        """상태는 x, y [m], vx, vy [m/s]다. 첫 유효 관측과 긴 공백 이후에 다시 초기화한다."""
        if not frame.ranges_m:
            self.status = '거리 정보 없음'
            return frame
        t = frame.wall_s
        self.status = '관측 보류'
        take = np.asarray(frame.accepted or (True,)*len(frame.anchors))
        if not take[0] or take.sum() < 3:
            return None
        anchors = np.asarray(frame.positions_m)[take]
        ranges = np.asarray(frame.ranges_m)[take]
        if not np.isfinite(ranges).all() or (ranges <= 0).any():
            return None
        if self.last is None or t-self.last >= RESET_GAP_S:
            point = np.asarray(frame.xy_m)
            if not np.isfinite(point).all() or np.max(np.abs(point)) >= POSITION_LIMIT_M:
                point = solve_xy(anchors, ranges)
            if (not np.isfinite(point).all() or np.max(np.abs(point)) >= POSITION_LIMIT_M
                    or np.max(np.abs(np.linalg.norm(point-anchors, axis=1)-ranges)) > .5):
                return None
            self.state = np.array([*point, 0., 0.])
            self.cov = np.diag([MEASUREMENT_STD_M**2]*2 + [INITIAL_SPEED_STD_MPS**2]*2)
            self.last = t
            self.status = '초기화'
            return replace(frame, xy_m=tuple(point))
        dt = t - self.last
        if dt < 0:
            return None

        #[1]: 등속 예측과 연속 백색 가속도 잡음
        f = self.identity.copy()
        f[0, 2] = f[1, 3] = dt
        q = np.diag([dt**3/3]*2 + [dt]*2)
        q[0, 2] = q[1, 3] = q[2, 0] = q[3, 1] = dt**2/2
        state = f @ self.state
        p = f @ self.cov @ f.T + ACCEL_PSD*q

        #[2]: 거리 함수의 야코비안과 관측 공분산. 마스터 RX 오차는 슬레이브 거리에 반대 부호로 들어간다.
        diff = state[:2] - anchors
        predicted = np.linalg.norm(diff, axis=1)
        h = np.zeros((len(ranges), 4))
        h[:, :2] = diff / np.maximum(predicted[:, None], 1e-8)
        quality = np.asarray(frame.quality or frame.weights or (1.,)*len(take))[take]
        sigma2 = MEASUREMENT_STD_M**2 / np.maximum(quality, .1)
        shared = np.full(len(ranges), -1.)
        shared[0] = 1.
        r = np.diag(sigma2) + .25*sigma2[0]*np.outer(shared, shared)
        residual = ranges - predicted
        s = h @ p @ h.T + r
        good = residual**2 <= 16*np.diag(s)
        if not good[0] or good.sum() < 3:
            return None
        h, r, s = h[good], r[good][:, good], s[good][:, good]
        gain = np.linalg.solve(s, h @ p).T
        state = state + gain @ residual[good]
        if not np.isfinite(state).all() or np.max(np.abs(state[:2])) >= POSITION_LIMIT_M:
            return None
        # Joseph 형태로 공분산을 갱신한다.
        a = self.identity - gain @ h
        self.cov = a @ p @ a.T + gain @ r @ gain.T
        self.state, self.last = state, t
        self.status = f'{good.sum()}개 앵커 갱신'
        # 잔차 검사에서 제외된 앵커도 관측 그래프에 빈 표본으로 남긴다.
        take[take] = good
        return replace(frame, xy_m=tuple(state[:2]), accepted=tuple(take.tolist()))
