"""태그와 보드의 가속도 변화로 앵커별 거리 추종 속도를 조절한다."""

FILTER_NAME = 'IMU 적응형 거리 칼만 필터'

from .imu_kalman import Filter as AdaptiveKalman
from .range_kalman import Filter as RangeKalman


class Filter(RangeKalman):
    needs_motion = True
    estimator = AdaptiveKalman
