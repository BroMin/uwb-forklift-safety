"""측위 필터 모듈이 주고받는 관측."""

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Frame:
    """한 Blink의 보정 결과. 앵커 순서는 마스터, 슬레이브 순이며 모든 거리는 m 단위다.

    process(frame)은 변경할 필드만 dataclasses.replace로 교체하거나 해당 관측을 버릴 때 None을 반환한다.
    sensors=True인 모듈에는 해당 시각까지 수집한 IMU와 CIR 사본을 제공한다.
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
