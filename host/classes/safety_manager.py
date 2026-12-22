"""태그별 최종 측위 좌표를 차량 기준으로 변환하고 8방향 탐지 표시를 합친다."""

from dataclasses import dataclass
from math import hypot, isfinite

from display.base import SECTOR_COUNT, sector_index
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
    """계산 측에서 좌표를 변환하고 출력 측에서 모든 태그에 동일한 탐지 경계를 적용한다."""

    STALE_S = 2.
    COLORS = ('off', 'green', 'yellow', 'red')

    def __init__(self, anchors):
        """앵커 좌표 [m]의 중심과 RX1·RX2 변의 중점으로 향하는 전방 단위 벡터."""
        self.cx = sum(p[0] for p in anchors.values()) / len(anchors)
        self.cy = sum(p[1] for p in anchors.values()) / len(anchors)
        dx = (anchors['RX1'][0] + anchors['RX2'][0]) / 2 - self.cx
        dy = (anchors['RX1'][1] + anchors['RX2'][1]) / 2 - self.cy
        length = hypot(dx, dy)
        self.forward = (dx / length, dy / length) if length else (1., 0.)
        self.positions = {}
        self.indications = {}

    def locate(self, frame: SafetyInput):
        """동일 Blink의 결과에서 전방·좌측 상대 위치 [m]만 추려 출력 측으로 보낸다."""
        point = frame.position_m
        local = None
        if point is not None and all(map(isfinite, point)):
            x, y = point[0] - self.cx, point[1] - self.cy
            c, s = self.forward
            local = (c*x + s*y, -s*x + c*y)
        return frame.tag_mac, frame.wall_s, local

    def observe(self, observation):
        """누락·역순 데이터로 태그의 마지막 유효 위치와 수신 시각을 덮어쓰지 않는다."""
        mac, wall, point = observation
        if not isfinite(wall) or point is None:
            return
        if mac not in self.positions or wall >= self.positions[mac][0]:
            self.positions[mac] = (wall, point)

    @staticmethod
    def assess_risk(forward, left, axes_m):
        """외곽부터 주어진 타원의 장·단반경 [m] 중 가장 안쪽의 포함 단계를 반환한다."""
        for level in range(len(axes_m), 0, -1):
            major, minor = axes_m[level - 1]
            if hypot(forward / major, left / minor) <= 1.:
                return level
        return 0

    def evaluate(self, now_s, axes_m):
        """태그별 미확인 시 마지막 표시를 유지하고 같은 방향에서는 가장 높은 단계를 쓴다."""
        stale = []
        levels = [0] * SECTOR_COUNT
        for mac, (wall, point) in self.positions.items():
            if now_s - wall >= self.STALE_S:
                stale.append(mac)
            else:
                self.indications[mac] = (sector_index(*point), self.assess_risk(*point, axes_m))
            if mac in self.indications:
                sector, level = self.indications[mac]
                levels[sector] = max(levels[sector], level)
        colors = tuple(self.COLORS[level] for level in levels) if self.indications else ('unknown',) * SECTOR_COUNT
        return colors, tuple(sorted(stale))
