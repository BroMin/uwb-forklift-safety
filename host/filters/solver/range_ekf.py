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

    def process(self, frame: SolverFrame) -> SolverFrame | None:
        """평면은 XY, 3D는 XYZ 위치 [m]와 각 축 속도 [m/s]를 추정한다. 첫 유효 관측과 긴 공백 이후에 다시 초기화한다."""
        if not frame.ranges_m:
            self.status = '거리 정보 없음'
            return frame
        fixed = frame.positioning_mode == '2.5D'
        n = 3 if frame.positioning_mode == '3D' else 2
        dz = frame.xy_m[2] - frame.anchor_height_m if fixed else 0.
        t = frame.wall_s
        self.status = '관측 보류'
        take = np.asarray(frame.accepted or (True,)*len(frame.anchors))
        if not take[0] or take.sum() < 3:
            return None
        anchors = np.asarray(frame.positions_m)[take]
        if n == 3:
            anchors = np.column_stack((anchors[:, :2], np.full(len(anchors), frame.anchor_height_m)))
        ranges = np.asarray(frame.ranges_m)[take]
        if not np.isfinite(ranges).all() or (ranges <= 0).any():
            return None
        # 앵커 평면에서는 거리의 Z 미분이 0이다. 이때 새 높이 관측으로 다시 시작한다.
        plane = n == 3 and self.last is not None and abs(self.state[2]-frame.anchor_height_m) < 1e-7
        if self.last is None or t-self.last >= RESET_GAP_S or plane:
            point = np.asarray(frame.xy_m[:n])
            if not np.isfinite(point).all() or np.max(np.abs(point)) >= POSITION_LIMIT_M:
                if n == 3:
                    return None
                point = solve_xy(anchors, ranges)
            if (not np.isfinite(point).all() or np.max(np.abs(point)) >= POSITION_LIMIT_M
                    or np.max(np.abs(np.sqrt(np.sum((point-anchors)**2, axis=1) + dz**2)-ranges)) > .5):
                return None
            self.identity = np.eye(2*n)
            self.state = np.array([*point, *([0.]*n)])
            self.cov = np.diag([MEASUREMENT_STD_M**2]*n + [INITIAL_SPEED_STD_MPS**2]*n)
            self.last = t
            self.status = '초기화'
            return replace(frame, xy_m=(*point, *frame.xy_m[n:]))
        dt = t - self.last
        if dt < 0:
            return None

        #[1]: 등속 예측과 연속 백색 가속도 잡음
        f = self.identity.copy()
        f[:n, n:] = np.eye(n)*dt
        q = np.diag([dt**3/3]*n + [dt]*n)
        q[:n, n:] = q[n:, :n] = np.eye(n)*dt**2/2
        state = f @ self.state
        p = f @ self.cov @ f.T + ACCEL_PSD*q

        #[2]: 거리 함수의 야코비안과 관측 공분산. 마스터 RX 오차는 슬레이브 거리에 반대 부호로 들어간다.
        diff = state[:n] - anchors
        predicted = np.sqrt(np.sum(diff**2, axis=1) + dz**2)
        h = np.zeros((len(ranges), 2*n))
        h[:, :n] = diff / np.maximum(predicted[:, None], 1e-8)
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
        if n == 3:
            upper = frame.anchor_height_m if frame.height_side == "below" else float("inf")
            lower = 0. if frame.height_side == "below" else frame.anchor_height_m
            if not lower <= state[2] <= upper:
                state[2], state[n+2] = np.clip(state[2], lower, upper), 0.
        if not np.isfinite(state).all() or np.max(np.abs(state[:n])) >= POSITION_LIMIT_M:
            return None
        # Joseph 형태로 공분산을 갱신한다.
        a = self.identity - gain @ h
        self.cov = a @ p @ a.T + gain @ r @ gain.T
        self.state, self.last = state, t
        self.status = f'{good.sum()}개 앵커 갱신'
        # 잔차 검사에서 제외된 앵커도 관측 그래프에 빈 표본으로 남긴다.
        take[take] = good
        return replace(frame, xy_m=(*state[:n], *frame.xy_m[n:]), accepted=tuple(take.tolist()))
