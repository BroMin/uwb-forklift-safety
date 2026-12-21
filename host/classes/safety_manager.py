"""동일 Blink의 결과를 받아 6구역 출력을 구성한다. 위험 판정 정책은 아직 미구현이다."""

from dataclasses import dataclass
from math import isfinite

from .zone import zone_state
from ..networks import Result


@dataclass(frozen=True, slots=True)
class SafetyInput:
    """태그 한 건의 위치 [m], 모델별·앵커별 추론, 속력 [m/s]과 호스트 시각 [s]."""
    tag_mac: int
    blink_seq: int
    wall_s: float
    position_m: tuple[float, float] | None
    inference: dict[str, dict[str, Result]]
    tag_speed_mps: float | None
    board_speed_mps: float | None
    board_valid_until: float | None


class SafetyManager:
    """검증·구역·위험도·방향·통합 단계를 순서대로 실행한다. LED 장치에는 접근하지 않는다."""

    def validate(self, frame: SafetyInput) -> bool:
        """입력 형식만 확인한다. 신호 품질과 경보 유효 시간 기준은 미정이다."""
        return (frame.position_m is not None and isfinite(frame.wall_s)
                and all(map(isfinite, frame.position_m)))

    def zones(self, frame: SafetyInput) -> dict:
        """웹 지도와 동일한 장·단반경 [m]을 참고용으로 제공한다."""
        return zone_state(frame.board_speed_mps, frame.board_valid_until)

    def assess_risk(self, frame: SafetyInput, zones: dict) -> str | None:
        """위험도 정책을 구현할 위치. 미판정은 안전과 구분한다."""
        return None

    def sector(self, frame: SafetyInput) -> int | None:
        """차량 좌표계를 0~5번 구역으로 변환할 위치. 전방 좌·중·우, 후방 좌·중·우 순이다."""
        return None

    def aggregate(self, frame: SafetyInput, sector: int | None, risk: str | None) -> tuple[str, ...]:
        """태그별 결과 통합 위치. 정책이 없는 동안 6구역 모두 미판정으로 둔다."""
        return ('unknown',) * 6

    def evaluate(self, frame: SafetyInput) -> tuple[str, ...]:
        """측위 누락도 통합 단계에 전달한다. 이전 태그나 Blink의 결과로 대체하지 않는다."""
        risk = sector = None
        if self.validate(frame):
            risk = self.assess_risk(frame, self.zones(frame))
            sector = self.sector(frame)
        return self.aggregate(frame, sector, risk)
