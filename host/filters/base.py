"""측위 필터 모듈이 주고받는 관측."""

from dataclasses import dataclass

from ..common.positioning import BlinkTiming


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


@dataclass(frozen=True, slots=True)
class Frame:
    """한 Blink의 보정 결과. 앵커 순서는 마스터, 슬레이브 순이며 모든 거리는 m 단위다.

    process(frame)은 변경할 필드만 dataclasses.replace로 교체하거나 해당 관측을 버릴 때 None을 반환한다.
    solver_input=True인 필터는 ranges_m과 weights를 갱신한다. original_ranges_m은 원본이다.
    timing에는 TX/RX와 시계 보정값 [count], Sync ID, 앵커별 FSL [dBm]이 있다. 구형 로그에서는 None이다.
    sensors=True인 모듈에는 해당 시각까지 수집한 IMU와 CIR 사본을 제공한다.
    needs_cir=True이면 sensors['blink_cir']에 같은 Blink의 앵커별 CIR 사본 또는 None을 담는다.
    imu·anchor_imu 표본은 xyz_mg(원본), xyz_filtered_mg(저역통과), speed_mps(추정 속력)를 담는다.
    board_speed_mps는 앵커 보드의 추정 속력이다. 추정할 수 없는 속력은 None이다.
    """
    tag_mac: int
    wall_s: float
    blink_seq: int | None
    anchors: tuple[str, ...]
    positions_m: tuple[tuple[float, ...], ...]
    ranges_m: tuple[float, ...]
    rsl_dbm: tuple[float, ...]
    xy_m: tuple[float, float]
    master_distance_m: float | None
    sensors: dict | None = None
    weights: tuple[float, ...] = ()
    quality: tuple[float, ...] = ()
    accepted: tuple[bool, ...] = ()
    original_ranges_m: tuple[float, ...] = ()
    tdoa_counts: tuple[float, ...] = ()
    timing: BlinkTiming | None = None
    tag_k_m: float | None = None
    ant_delay_m: float | None = None
    comparison: tuple[float, float, float] | None = None
