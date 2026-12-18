"""측위 필터 모듈이 주고받는 관측."""

from .solver import SolverFrame as Frame  # 기존 사용자 필터의 import 경로


CIR_HISTORY = 32
CIR_MAX_AGE_S = .1
CIR_EXACT_AGE_S = 2.2  # 최장 Sync 두 주기와 USB 조립 여유. RX 40비트가 일치할 때만 허용


def match_cir(rows, wall, seq, rsl, rx=None):
    """태그·앵커별 최신순 CIR에서 같은 Blink의 선행 표본만 고른다. wall은 초, rsl은 dBm이다."""
    age = CIR_EXACT_AGE_S if rx is not None else CIR_MAX_AGE_S
    for row in rows:
        if seq is None or row.get('blink_seq') != seq or not 0 <= wall - row['wall_s'] <= age:
            continue
        if rx is not None:
            if row['rx_ts40'] == rx % (1 << 40):
                return row.copy()
            continue
        if rsl is not None and 'rsl_cdbm' in row and abs(row['rsl_cdbm'] / 100 - rsl) <= .005:
            return row.copy()
        return None
    return None
