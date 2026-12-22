"""실시간 UWB 실행 단계와 교체용 구현 사이의 계약."""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field, replace
from math import dist, isfinite
from pathlib import Path
from typing import Callable

import numpy as np

from ..common.config import RunConfig
from ..common.positioning import weighted_xy


@dataclass(frozen=True)
class Devices:
    """역할별 J20 포트와 등록 일련번호, 선택적으로 연결된 태그 포트."""

    anchors: dict[str, str]
    registered: dict[str, str]
    tag: str | None = None
    numbered_tags: dict[str, str] = field(default_factory=dict)

    @property
    def tags(self) -> dict[str, str]:
        """기존 TAG와 번호별 연결 포트를 같은 역할 사전으로 제공한다."""
        return {'TAG': self.tag, **self.numbered_tags} if self.tag else self.numbered_tags


class ModeSetup(ABC):
    """측위 시작 전에 필요한 모드 설정을 담당한다."""

    @abstractmethod
    def configure(self, serial, config: RunConfig, devices: Devices) -> None:
        """연결 목록과 설정을 받아 필요한 장치 모드를 준비한다."""


class ModeCheck(ABC):
    """연결된 장치의 실제 모드를 확인한다."""

    @abstractmethod
    def verify(self, serial, config: RunConfig, devices: Devices) -> dict:
        """역할별로 확인한 상태를 반환한다. 각 상태는 JSON으로 기록할 수 있어야 한다."""


class AnchorLayout(ABC):
    """측위에 사용할 앵커 배치를 제공한다."""

    @abstractmethod
    def resolve(self, config: RunConfig, devices: Devices, modes: dict) -> dict[str, tuple[float, float]]:
        """앵커별 실제 또는 지정된 X·Y 좌표 [m]를 반환한다."""


class Synchronizer(ABC):
    """마스터 송신 보고와 수신 보고를 맞추고 장치 시계 차를 예측한다."""

    @abstractmethod
    def match(self, tx, pending, model):
        """tx와 pending을 매칭해 (수신 시각, 오프셋) 표본을 시각순으로 갱신하고 보류 보고를 돌려준다."""

    @abstractmethod
    def predict(self, samples, timestamp: int) -> float:
        """samples의 (장치 시각 [count], 오프셋 [count])로 timestamp의 오프셋 [count]을 구한다."""


class Solver(ABC):
    """앵커 순서에 맞춘 거리 배열을 태그 좌표로 계산한다."""
    max_correction_m = .15

    @abstractmethod
    def build(self, config: RunConfig) -> Callable:
        """config의 앵커 지오메트리로 거리 배열 [m]을 XY 또는 XYZ 좌표 [m]로 바꾸는 함수를 반환한다."""

    def build_filtered(self, config: RunConfig) -> Callable:
        """거리 필터 출력을 한 번에 풀고, 변경 없는 관측은 비교용 기본 해를 재사용한다."""
        estimates, weighted = {}, {}
        spatial = getattr(config, "positioning_mode", "2D") != "2D"

        def solve(frame):
            if not frame.ranges_m:
                return frame, None
            used = frame.accepted or (True,)*len(frame.anchors)
            if len(used) != len(frame.anchors) or not used[0] or sum(used) < 3:
                raise ValueError('유효 앵커 부족')
            keys = tuple(i for i, ok in enumerate(used) if ok)
            ranges = tuple(frame.ranges_m[i] for i in keys)
            if not all(used) or ranges != frame.original_ranges_m:
                if keys not in estimates:
                    subset = replace(config, slaves=tuple(frame.anchors[i] for i in keys[1:]))
                    estimates[keys] = self.build(subset)
                point = tuple(estimates[keys](np.asarray(ranges, dtype=float)))
                frame = replace(frame, xy_m=point, master_distance_m=ranges[0])
            if not frame.weights:
                return frame, None
            if len(frame.weights) != len(used) or not all(isfinite(w) and w > 0 for w in frame.weights):
                raise ValueError('앵커별 가중치 오류')
            positions = tuple(frame.positions_m[i] for i in keys)
            weights = tuple(frame.weights[i] for i in keys)
            if spatial:
                from ..common.positioning import make_spatial_solver
                if keys not in weighted:
                    weighted[keys] = make_spatial_solver(positions, config)
                point = weighted[keys](ranges, weights)
            else:
                point = weighted_xy(positions, ranges, weights, frame.xy_m)
            if point is None:
                return frame, '불안정한 해'
            if dist(point, frame.xy_m) > self.max_correction_m:
                return frame, '보정량 초과'
            return replace(frame, xy_m=point), None

        return solve


# 기존 사용자 정의 Solver의 상속 경로를 유지한다.
Positioner = Solver


class PostProcessor(ABC):
    """계산한 좌표를 받아 뷰어에 표시할 상태나 보조 위치를 만든다."""

    @abstractmethod
    def process(self, position: dict, config: RunConfig) -> dict | None:
        """position의 wall_s, blink_seq, x, y, master_distance_m로 status 또는 marker를 반환한다.

        status는 짧은 표시 문구이고 marker는 현재 설정 좌표계의 [x, y] 또는 [x, y, z] [m]이다.
        """


class Performance(ABC):
    """호스트 처리 지연과 건수를 관측한다."""

    @abstractmethod
    def observe(self, stage: str, started_ns: int, finished_ns: int) -> None:
        """이름이 stage인 작업의 시작·끝 단조 시각 [ns]을 받는다."""

    @abstractmethod
    def checkpoint(self, name: str, timestamp_ns: int) -> None:
        """이름이 name인 첫 이벤트의 단조 시각 [ns]을 기록한다."""

    @abstractmethod
    def snapshot(self) -> dict:
        """로그에 남길 누적 성능 지표를 JSON 객체로 반환한다."""


class Recording(ABC):
    """실시간 데이터와 실행 메타데이터를 저장하는 기록기를 만든다."""

    @abstractmethod
    def open(self, directory: Path, config: RunConfig, *, on_sensor: Callable, metadata: dict,
             performance: Performance | None):
        """Logger와 같은 기록·센서 표시·종료 인터페이스를 제공하는 세션 기록기를 반환한다."""
