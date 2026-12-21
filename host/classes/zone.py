"""앵커 보드 속력에 따라 지도와 LED 방향 판정에 공통 적용하는 탐지 경계."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True, slots=True)
class Zone:
    """한 단계의 정지 반경과 시속 10 km에서의 긴 반지름 [m]을 정의한다."""

    level: int
    name: str
    stopped_m: float
    maximum_m: float

    def axes_m(self, speed_mps: float | None) -> tuple[float, float]:
        """속력 [m/s]에 따른 장·단반경 [m]. 정지·미확인 시에는 기본 원을 사용한다."""
        if speed_mps is None or not isfinite(speed_mps) or speed_mps < 0:
            return self.stopped_m, self.stopped_m
        ratio = min(speed_mps * 3.6 / 10, 1.)
        return self.stopped_m + (self.maximum_m - self.stopped_m) * ratio, self.stopped_m + ratio


DEFAULT_RADII_M = (6., 4.5, 3.)


def make_zones(radii_m):
    """바깥쪽부터 세 정지 반경 [m]을 검증하고 구역을 생성한다."""
    message = "detection_radii_m에는 주의 > 경고 > 위험 > 0인 유한한 숫자 세 개를 지정하세요."
    if not isinstance(radii_m, (list, tuple)) or len(radii_m) != 3:
        raise ValueError(message)
    try:
        if any(type(r) not in (int, float) for r in radii_m):
            raise ValueError(message)
        radii = tuple(float(r) for r in radii_m)
        if not all(isfinite(r) and r > 0 and isfinite(r + 4.) and r + 4. > r
                   and r + 1. > r for r in radii):
            raise ValueError(message)
        for expansion in (0., 1., 4.):
            if not radii[0] + expansion > radii[1] + expansion > radii[2] + expansion:
                raise ValueError(message)
    except (OverflowError, TypeError) as error:
        raise ValueError(message) from error
    return tuple(Zone(i, name, r, r + 4.)
                 for i, name, r in zip((1, 2, 3), ('주의', '경고', '위험'), radii))


ZONES = make_zones(DEFAULT_RADII_M)


def zone_state(speed_mps, valid_until, zones=ZONES):
    """시각화에 쓰는 보드 속력, 유효 시각과 바깥쪽부터 세 경계의 장·단반경 [m]을 반환한다."""
    if speed_mps is None or not isfinite(speed_mps) or speed_mps < 0:
        speed_mps = valid_until = None
    return dict(speed_mps=speed_mps, valid_until=valid_until,
                axes_m=[z.axes_m(speed_mps) for z in zones],
                radii_m=[z.stopped_m for z in zones])
