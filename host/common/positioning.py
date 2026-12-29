"""실시간 측위와 로그 재계산이 공유하는 시각·좌표 계산.

#[1]: 실행 시작 시 앵커 좌표와 보정값을 읽고, 거리로부터 좌표를 구할 행렬과 앵커 간 전파 시간을 준비한다.
#[2]: Tracker가 동기 표본으로 시계 오프셋을 예측하고, 보정한 수신 시각을 앵커별 거리로 환산한다.
#[3]: 거리에서 선형 최소제곱으로 초기 좌표를 구한다. 실시간과 재계산은 거리 잔차를 반복 보정한다.
#[4]: 계산한 좌표의 중앙값과 P95 거리를 구해 산포를 요약한다.
"""

from bisect import bisect_right
from dataclasses import dataclass
from math import hypot
from operator import itemgetter

import numpy as np

from .constants import C, CLOCK_MAX_AGE_S, U


@dataclass(frozen=True, slots=True)
class BlinkTiming:
    """태그 TX, 마스터·슬레이브 RX의 래핑을 푼 시각과 태그·슬레이브 시계 보정값 [count]."""
    tx: int
    rx: tuple[int, ...]
    offsets: tuple[float, ...]
    sync_id: int | None = None
    fsl_dbm: tuple[float | None, ...] = (None,) * 4


def prepare_positioning(config, tag_k: float | None, delta: float | None, *, solver=None):
    """실행에 사용할 거리 보정값과 좌표 계산 함수를 준비한다.

    입력
        config (RunConfig)          — 앵커 순서·좌표와 기본 보정값
        tag_k, delta (float | None) — 태그 왕복 측정량과 슬레이브 거리차 보정값 [m]
        solver (Solver | None) — 선택한 좌표 계산 모듈
    """
    tag_k = config.tag_k_m if tag_k is None else tag_k
    delta = config.ant_delay_m if delta is None else delta
    if not (np.isfinite(tag_k) and np.isfinite(delta)):
        raise ValueError('--delta와 --k에는 유한한 값을 지정하세요.')
    if solver is not None:
        return tag_k, delta, solver.build(config)
    roles = (config.master, *config.slaves)
    anchors = [config.anchor_positions_m[name] for name in roles]
    estimate = make_xy_solver(anchors) if config.positioning_mode == "2D" else make_spatial_solver(anchors, config)
    return tag_k, delta, estimate


def tof_cnt(p, q) -> float:
    """앵커 좌표 p, q (각각 길이 2인 배열 [m]) 사이의 전파 시간을 UWB 카운트로 반환한다."""
    return float(np.hypot(p[0] - q[0], p[1] - q[1]) / C / U)


def fit_predict(xs, ys, x, *, min_samples: int = 2):
    """동기 표본에 선형 회귀를 적용해 x에서의 시계 오프셋을 예측한다.

    입력
        xs, ys (시퀀스) — 시각과 대응하는 오프셋 [count]
        x (int | float) — 예측할 시각 [count]
        min_samples (int) — 필요한 최소 표본 수
    """
    n = len(xs)
    if n < min_samples:
        return np.nan

    #[1]: 큰 시각값을 실수로 변환하기 전에 첫 표본을 빼서 정밀도를 보존
    x0, y0 = xs[0], ys[0]
    times   = np.fromiter((value - x0 for value in xs), float, n)
    offsets = np.fromiter((value - y0 for value in ys), float, n)
    time_sum = times.sum()
    denominator = n * (times @ times) - time_sum * time_sum
    if denominator == 0:
        return np.nan

    #[2]: 기울기와 절편으로 요청 시각의 오프셋 계산
    offset_sum = offsets.sum()
    slope = (n * (times @ offsets) - time_sum * offset_sum) / denominator
    return y0 + slope * (x - x0) + (offset_sum - slope * time_sum) / n


def latest_sync_offset(samples: list, timestamp: int) -> int | None:
    """시각순 Sync 표본 samples에서 timestamp 이하의 가장 최근 실측 오프셋 [count]을 구한다."""
    index = bisect_right(samples, timestamp, key=itemgetter(0)) - 1
    if index < 0:
        return None
    received, offset = samples[index]
    return offset if (timestamp - received) * U <= CLOCK_MAX_AGE_S else None


def _linear_geometry(positions: np.ndarray):
    """positions (앵커 좌표 배열 [m])에서 기준 앵커를 뺀 좌표와 제곱거리 항을 구한다."""
    position_sq = (positions ** 2).sum(axis=1)
    return 2.0 * (positions[1:] - positions[0]), position_sq[1:] - position_sq[0]


def _range_rhs(position_sq_diff: np.ndarray, ranges):
    """앵커 제곱거리 차와 ranges (측정 거리 [m])로 선형 방정식의 우변을 만든다."""
    return position_sq_diff - ranges[1:]**2 + ranges[0]**2


def solve_xy(positions, ranges):
    """positions (앵커 좌표 배열 [m])와 ranges (거리 배열 [m])로 선형 최소제곱 좌표를 계산한다."""
    matrix, position_sq_diff = _linear_geometry(np.asarray(positions, dtype=np.float64))
    rhs = _range_rhs(position_sq_diff, np.asarray(ranges, dtype=np.float64))
    return np.linalg.lstsq(matrix, rhs, rcond=None)[0]


def make_spatial_solver(positions, config, *, iterations=8):
    """동일 높이 앵커의 XY [m]와 경사 거리 [m]로 지면 기준 (x, y, z) [m]를 구한다."""
    anchors = np.asarray(positions, dtype=float)
    matrix, sq_diff = _linear_geometry(anchors)
    if np.linalg.matrix_rank(matrix) < 2:
        raise ValueError("측위에는 일직선상에 있지 않은 앵커가 3개 이상 필요합니다.")
    inverse = np.linalg.pinv(matrix)
    height = config.anchor_height_m
    fixed = config.positioning_mode == "2.5D"
    below = config.height_side == "below"
    ceiling = height**2 if below else np.inf

    def estimate(ranges, weights=None):
        """모든 앵커에 공통인 높이 차의 제곱을 미지수로 두어 높이 차 0에서도 갱신한다."""
        measured = np.asarray(ranges, dtype=float)
        w = np.ones(len(anchors)) if weights is None else np.asarray(weights, dtype=float)
        if (w.shape != measured.shape or np.any(w < 0) or not np.all(np.isfinite(w))
                or np.count_nonzero(w) < 3):
            raise ValueError("공간 측위에는 유효한 거리 가중치가 3개 이상 필요합니다.")
        root = np.sqrt(w)
        xy = inverse @ _range_rhs(sq_diff, measured)
        if fixed:
            dz2 = (config.tag_height_m - height)**2
        else:
            diff = measured**2 - np.sum((anchors - xy)**2, axis=1)
            dz2 = min(ceiling, max(0., float(w @ diff / w.sum())))

        for _ in range(iterations):
            diff = xy - anchors
            distances = np.sqrt(np.sum(diff**2, axis=1) + dz2)
            residual = (measured - distances) * root
            cost = residual @ residual
            if cost < 1e-18:
                break
            scale = root / np.maximum(distances, 1e-9)
            jac = diff * scale[:, None]
            if fixed:
                vertical = 0.
                step = np.linalg.lstsq(jac, residual, rcond=None)[0]
            else:
                full = np.column_stack((jac, .5 * scale))
                delta = np.linalg.lstsq(full, residual, rcond=None)[0]
                vertical = min(ceiling, max(0., dz2 + delta[2])) - dz2
                step = delta[:2]
                if abs(vertical - delta[2]) > 1e-10:
                    step = np.linalg.lstsq(jac, residual - .5 * scale * vertical, rcond=None)[0]
            for factor in (1., .5, .25, .125, .0625):
                candidate = xy + factor * step
                squared = max(0., dz2 + factor * vertical)
                error = measured - np.sqrt(np.sum((anchors - candidate)**2, axis=1) + squared)
                if w @ (error**2) < cost:
                    xy, dz2 = candidate, squared
                    break
            else:
                break
            if max(abs(step[0]), abs(step[1]), abs(vertical)) * factor < 1e-7:
                break
        z = config.tag_height_m if fixed else height + (-1 if below else 1) * dz2**.5
        return float(xy[0]), float(xy[1]), float(max(0., z))

    return estimate


def _refine_four(anchors, measured, point, iterations):
    """앵커 4개의 거리 잔차 [m]를 2차원으로 보정한다. 불안정한 경우 일반 해법에 맡긴다."""
    x, y = point.tolist()
    for _ in range(iterations):
        # 4×2 야코비 행렬을 만들지 않고 JᵀJ와 Jᵀr의 다섯 항만 누적한다.
        xx = xy = yy = bx = by = 0.0
        for (ax, ay), distance in zip(anchors, measured):
            dx, dy = x - ax, y - ay
            length = hypot(dx, dy)
            if length < 1e-8:
                return None
            u, v = dx / length, dy / length
            residual = length - distance
            xx += u*u
            xy += u*v
            yy += v*v
            bx += u*residual
            by += v*residual

        # 대각합이 4이므로 행렬식이 0.001 이하면 방향이 거의 평행하다.
        det = xx*yy - xy*xy
        if not det > 0.001:
            return None
        x -= (yy*bx - xy*by) / det
        y -= (xx*by - xy*bx) / det
    return np.array((x, y))


def make_xy_solver(positions, *, check_rank: bool = True):
    """positions (앵커 좌표 배열 [m])로 반복 측위에 쓸 함수를 만든다.

    check_rank가 참이면 앵커 배치로 2차원 좌표를 구할 수 있는지 먼저 검사한다.
    """
    #[1]: 고정된 앵커 배치에서 초기 좌표를 구하는 항을 한 번만 계산
    positions = np.asarray(positions, dtype=np.float64)
    matrix, position_sq_diff = _linear_geometry(positions)
    if check_rank and np.linalg.matrix_rank(matrix) != 2:
        raise ValueError('앵커 배치로 2차원 좌표를 계산할 수 없습니다.')
    projection = np.linalg.inv(matrix.T @ matrix) @ matrix.T

    anchors = positions.tolist()

    def estimate_xy(ranges, iterations: int = 6):
        """ranges (앵커별 거리 배열 [m])로 초기 좌표를 구하고 iterations회 반복 보정한다."""
        point = projection @ _range_rhs(position_sq_diff, ranges)
        if len(anchors) == 4 and ranges.shape == (4,) and ranges.dtype == np.float64:
            result = _refine_four(anchors, ranges.tolist(), point, iterations)
            if result is not None:
                return result

        #[1-1]: 다른 앵커 수와 수치적으로 불안정한 입력은 초기점부터 일반 최소제곱으로 보정
        for _ in range(iterations):
            offsets = point - positions
            distances = np.linalg.norm(offsets, axis=1)
            try:
                correction = np.linalg.lstsq(offsets / distances[:, None], distances - ranges, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
            point = point - correction
        return point

    return estimate_xy


def weighted_xy(positions, ranges, weights, point):
    """초기 좌표 point에서 가중 거리 잔차 제곱합을 줄인다. 거리·좌표는 m, 불안정하면 None이다."""
    x, y = point
    observations = tuple(zip(positions, ranges, weights))
    for _ in range(6):
        xx = xy = yy = bx = by = cost = 0.
        for (ax, ay), distance, w in observations:
            dx, dy = x - ax, y - ay
            length = hypot(dx, dy)
            if length < 1e-8:
                return None
            u, v = dx/length, dy/length
            error = length - distance
            xx += w*u*u
            xy += w*u*v
            yy += w*v*v
            bx += w*u*error
            by += w*v*error
            cost += w*error*error
        det = xx*yy - xy*xy
        if not det > 1e-4 * (xx+yy)**2:
            return None
        dx, dy = (yy*bx - xy*by)/det, (xx*by - xy*bx)/det
        if hypot(dx, dy) < 1e-6:
            break
        for _ in range(6):
            nx, ny = x-dx, y-dy
            if sum(w*(hypot(nx-ax, ny-ay)-d)**2 for (ax, ay), d, w in observations) < cost:
                x, y = nx, ny
                break
            dx *= .5
            dy *= .5
        else:
            break
    return x, y


def position_spread(points):
    """좌표 중앙값과 중앙값으로부터의 평균 거리(P95 미만), P95 거리를 미터 단위로 반환한다.

    입력
        points (array-like) — 한 개 이상의 (x, y) 좌표 [m], 형태 (N, 2)
    """
    xy = np.asarray(points, dtype=float)
    if not len(xy):
        raise ValueError('좌표 데이터가 한 행도 없습니다.')
    median_xy = np.median(xy, axis=0)
    offsets_m = np.hypot(xy[:, 0] - median_xy[0], xy[:, 1] - median_xy[1])
    p95_m = np.percentile(offsets_m, 95)
    inliers = offsets_m[offsets_m < p95_m]
    mean_m = inliers.mean() if inliers.size else p95_m
    return median_xy, mean_m, p95_m
