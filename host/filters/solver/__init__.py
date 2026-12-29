"""앵커 관측을 처리해 위치를 계산하는 Solver 필터링."""

from dataclasses import dataclass

from ...common.positioning import BlinkTiming


class SolverFilter:
    """시각·거리·신뢰도를 처리한다. 거리 EKF처럼 초기 좌표가 필요하면 needs_solution을 켠다."""

    needs_solution = False


@dataclass(frozen=True, slots=True)
class SolverFrame:
    """한 Blink의 보정 결과. 앵커 순서는 마스터, 슬레이브 순이며 모든 거리는 m 단위다.

    process(frame)은 변경할 필드만 dataclasses.replace로 교체하거나 해당 관측을 버릴 때 None을 반환한다.
    ranges_m과 weights는 갱신할 수 있다. original_ranges_m은 원본이다.
    timing에는 TX/RX와 시계 보정값 [count], Sync ID, 앵커별 FSL [dBm]이 있다. 구형 로그에서는 None이다.
    sensors=True인 모듈에는 해당 시각까지 수집한 IMU와 CIR 사본을 제공한다.
    needs_cir=True이면 sensors['blink_cir']에 같은 Blink의 앵커별 CIR 사본 또는 None을 담는다.
    imu·anchor_imu에는 xyz_mg 원본만 제공한다. 필요한 전처리는 필터 내부에서 수행한다.
    """
    tag_mac: int
    wall_s: float
    blink_seq: int | None
    anchors: tuple[str, ...]
    positions_m: tuple[tuple[float, ...], ...]
    ranges_m: tuple[float, ...]
    rsl_dbm: tuple[float, ...]
    xy_m: tuple[float, ...]  # 2D는 (x, y), 공간 모드는 (x, y, z)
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
    comparison: tuple[float, ...] | None = None
    # needs_inference=True인 레이어에만 모델 ID → 앵커 → Result를 전달한다.
    inference: dict | None = None

    positioning_mode: str = "2D"
    anchor_height_m: float = 0.
    height_side: str = "below"
