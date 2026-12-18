"""태그와 앵커 보드의 가속도 변화로 UWB 좌표의 추종 속도를 조절한다."""

FILTER_NAME = 'IMU 적응형 칼만 필터'

from .._kalman import AdaptiveKalman, MotionInput
from .kalman import Filter as PositionKalman


class Filter(MotionInput, PositionKalman):
    estimator = AdaptiveKalman
