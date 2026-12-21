"""실시간 출력 프로세스가 물리 패널과 웹 미리보기에 같은 구역 상태를 전달한다."""

import sys

from . import open_display
from .base import WIDTH, HEIGHT, X_EDGE, Y_EDGE, COLORS, FIXED_PATTERN, validate_sectors


# 패널 배선의 G/B 교환을 화면용 RGB로 되돌린다.
LAYOUT = dict(width=WIDTH, height=HEIGHT, x=X_EDGE, y=Y_EDGE, example=FIXED_PATTERN,
              colors={k: (r, g, b) for k, (r, b, g) in COLORS.items()})
UNKNOWN = ('unknown',) * 6


class MatrixOutput:
    def __init__(self):
        self.driver = None
        self.state = dict(sectors=UNKNOWN, device='패널 미사용', status='판정 대기', error='')

    def start(self, group: str):
        """출력 요청 시에만 장치를 열고 이전 실행에서 남은 픽셀을 지운다."""
        try:
            self.driver = open_display(group)
            self.driver.update(UNKNOWN)
            self.state = dict(self.state, device=f'{group} 출력 활성')
        except Exception as error:
            self._failed(error)

    def update(self, sectors: tuple[str, ...]):
        """6구역 색상이 바뀐 경우에만 출력한다. 웹에는 요청값과 출력 오류를 구분해 전달한다."""
        if sectors == self.state['sectors']:
            return
        validate_sectors(sectors)
        status = '판정 대기' if sectors == UNKNOWN else '6구역 표시'
        self.state = dict(self.state, sectors=sectors, status=status)
        if self.driver is not None:
            try:
                self.driver.update(sectors)
            except Exception as error:
                self._failed(error)

    def _failed(self, error):
        self.close()
        self.state = dict(self.state, device='패널 출력 불가', error=str(error) or type(error).__name__)
        print(f"LED 매트릭스 출력 불가 · {self.state['error']}", file=sys.stderr)

    def close(self):
        """장치 오류나 종료 시 소등을 시도한다. 기록·USB 정리는 계속 진행한다."""
        driver, self.driver = self.driver, None
        if driver is not None:
            try:
                driver.close()
            except Exception as error:
                print(f'LED 매트릭스 소등 실패 · {error}', file=sys.stderr)
