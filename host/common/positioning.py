"""실시간 측위와 로그 분석이 공유하는 시각 및 좌표 계산."""

import numpy as np

from .constants import C, SEQ_WRAP, U, WRAP


# 시각과 패킷 번호

def read_timestamp(data):
    """상위 바이트부터 읽어 프레임의 시각 [count]을 복원한다."""
    value = 0
    for byte in data:
        value = (value << 8) | byte
    return value


def unwrapper():
    """40비트 카운터를 연속 시각 [count]으로 바꾸는 함수를 만든다."""
    st = {'prev': None, 'acc': 0}

    def f(value):
        if st['prev'] is None:
            st['acc'] = value
        else:
            # 반주기보다 큰 차이는 순서가 뒤바뀐 표본의 음수 차이로 해석한다.
            diff = (value - st['prev']) % WRAP
            if diff > WRAP // 2:
                diff -= WRAP
            st['acc'] += diff
        st['prev'] = value
        return st['acc']

    return f


def unwrap_packet_sequence(sequences):
    """8비트 패킷 번호의 순환을 풀어 각 표본의 확장 번호를 돌려준다."""
    out, offset, previous = [], 0, None
    for seq in sequences:
        if previous is not None:
            if seq < previous - SEQ_WRAP // 2:
                offset += SEQ_WRAP
            elif seq > previous + SEQ_WRAP // 2:
                offset -= SEQ_WRAP
        out.append(offset + seq)
        previous = seq
    return out


def tof_cnt(p, q):
    """두 좌표 [m] 사이의 전파 시간을 UWB 카운트 단위로 환산한다."""
    return float(np.hypot(p[0] - q[0], p[1] - q[1]) / C / U)


def fit_predict(xs, ys, x, *, min_samples=2):
    """첫 표본을 원점으로 옮겨 선형회귀를 풀고 x에서의 값을 예측한다."""
    n = len(xs)
    if n < min_samples:
        return np.nan
    x0, y0 = xs[0], ys[0]
    a = np.fromiter((value - x0 for value in xs), float, n)
    b = np.fromiter((value - y0 for value in ys), float, n)
    sa = a.sum()
    d = n * (a @ a) - sa * sa
    if d == 0:
        return np.nan
    k = (n * (a @ b) - sa * b.sum()) / d
    return y0 + k * (x - x0) + (b.sum() - k * sa) / n


# 거리에서 좌표로

def _linear_terms(positions):
    return 2.0 * (positions[1:] - positions[0]), (positions ** 2).sum(1)


def _range_rhs(position_sq, ranges):
    # 첫 앵커의 제곱거리 식을 나머지에서 빼 공통 이차항을 없앤다.
    return position_sq[1:] - position_sq[0] - ranges[1:]**2 + ranges[0]**2


def solve_xy(positions, ranges):
    """주어진 앵커 좌표와 거리 [m]로 선형 최소제곱 해를 구한다."""
    matrix, position_sq = _linear_terms(np.asarray(positions, dtype=np.float64))
    rhs = _range_rhs(position_sq, np.asarray(ranges, dtype=np.float64))
    return np.linalg.lstsq(matrix, rhs, rcond=None)[0]


def make_xy_solver(positions, *, check_rank=True):
    """앵커 배치로 행렬을 한 번 계산하고, 거리 배열을 받는 좌표 함수를 만든다."""
    positions = np.asarray(positions, dtype=np.float64)
    matrix, position_sq = _linear_terms(positions)
    if check_rank and np.linalg.matrix_rank(matrix) != 2:
        raise ValueError('앵커 배치로 2차원 좌표를 계산할 수 없습니다.')
    projection = np.linalg.inv(matrix.T @ matrix) @ matrix.T

    def estimate_xy(ranges, iterations=6):
        # 선형 초기해에서 시작해 각 앵커까지의 거리 잔차를 줄인다.
        point = projection @ _range_rhs(position_sq, ranges)
        for _ in range(iterations):
            offsets = point - positions
            distances = np.linalg.norm(offsets, axis=1)
            try:
                point = point - np.linalg.lstsq(offsets / distances[:, None], distances - ranges, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
        return point

    return estimate_xy
