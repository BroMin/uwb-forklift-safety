"""앵커 보드 속력에 따른 위치 지도용 경계. 충돌 경보 판정과 분리한다."""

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


# 계획서 7쪽의 위험 반경 예시와 3쪽의 최대 10 m를 기준으로 주의·경고 간격을 정했다.
ZONES = (Zone(1, '주의', 6., 10.), Zone(2, '경고', 4.5, 8.5), Zone(3, '위험', 3., 7.))


def zone_state(speed_mps, valid_until):
    """시각화에 쓰는 보드 속력, 유효 시각과 바깥쪽부터 세 경계의 장·단반경 [m]을 반환한다."""
    if speed_mps is None or not isfinite(speed_mps) or speed_mps < 0:
        speed_mps = valid_until = None
    return dict(speed_mps=speed_mps, valid_until=valid_until,
                axes_m=[z.axes_m(speed_mps) for z in ZONES])
