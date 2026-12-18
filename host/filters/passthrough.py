"""측위 필터의 입출력과 호출 시간을 확인하는 예제."""

FILTER_NAME = '연결 확인 · 그대로 통과'

from .base import Frame


class Filter:
    def process(self, frame: Frame) -> Frame:
        """입력 관측을 그대로 전달한다."""
        return frame
