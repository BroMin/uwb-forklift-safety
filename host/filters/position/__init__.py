"""Solver가 산출한 좌표를 다듬는 측위 결과 필터링."""

from dataclasses import dataclass


class PositionFilter:
    """PositionFrame을 받아 좌표를 갱신하거나 해당 관측을 제외한다."""


@dataclass(frozen=True, slots=True)
class PositionFrame:
    """한 Blink의 위치 [m], 마스터 거리 [m], 호스트 시각 [s]과 선택한 센서 정보."""

    tag_mac: int
    wall_s: float
    blink_seq: int | None
    xy_m: tuple[float, ...]  # 2D는 (x, y), 공간 모드는 (x, y, z)
    master_distance_m: float | None
    sensors: dict | None = None
    # needs_inference=True인 레이어에만 모델 ID → 앵커 → Result를 전달한다.
    inference: dict | None = None
