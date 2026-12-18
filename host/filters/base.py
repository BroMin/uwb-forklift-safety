"""측위 필터 모듈이 주고받는 관측."""

from .solver import SolverFrame as Frame  # 기존 사용자 필터의 import 경로


CIR_HISTORY = 32
CIR_MAX_AGE_S = .1


def match_cir(rows, wall, seq, rsl):
    """태그·앵커별 최신순 CIR에서 같은 Blink의 선행 표본만 고른다. wall은 초, rsl은 dBm이다."""
    for row in rows:
        if row['blink_seq'] != seq or not 0 <= wall - row['wall_s'] <= CIR_MAX_AGE_S:
            continue
        if rsl is not None and 'rsl_cdbm' in row and abs(row['rsl_cdbm'] / 100 - rsl) <= .005:
            return row.copy()
        return None
    return None
