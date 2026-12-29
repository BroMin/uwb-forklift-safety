"""실시간 출력 프로세스가 물리 패널과 웹 미리보기에 같은 구역 상태를 전달한다."""

import sys
from threading import Lock

from . import open_display
from .base import DIRECTIONS, SECTOR_COUNT, WIDTH, HEIGHT, PIXEL_MAP, COLORS, validate_sectors


# 패널 배선의 G/B 교환을 화면용 RGB로 되돌린다.
LAYOUT = dict(width=WIDTH, height=HEIGHT, pixels=list(PIXEL_MAP),
              directions=DIRECTIONS,
              colors={k: (r, g, b) for k, (r, b, g) in COLORS.items()})
UNKNOWN = ('unknown',) * SECTOR_COUNT
OFF = ('off',) * SECTOR_COUNT


class MatrixOutput:
    def __init__(self):
        self.driver = None
        self._lock = Lock()
        self._automatic = UNKNOWN
        self.state = dict(sectors=UNKNOWN, auto=True, revision=0, connected=False,
                          device='패널 미사용', status='판정 대기', error='')

    def start(self):
        """웹 서버 시작 전에 장치를 열고 이전 실행에서 남은 픽셀을 지운다."""
        try:
            self.driver = open_display()
            self.driver.update(UNKNOWN)
            self.state = dict(self.state, connected=True, device=f'{self.driver.model} 출력 활성')
        except Exception as error:
            self.state = dict(self.state, **self._failed(error))

    def update(self, sectors: tuple[str, ...]) -> bool:
        """수동 조작 중에도 자동 복귀에 필요한 최신 판정만 기억한다."""
        with self._lock:
            if sectors == self._automatic:
                return False
            validate_sectors(sectors)
            self._automatic = sectors
            return self.state['auto'] and self._apply(sectors, True)

    def control(self, body: dict) -> dict:
        """자동 모드를 전환하거나 전방 좌측부터 0~7번 구역 중 하나를 수동 변경한다."""
        if not isinstance(body, dict):
            raise ValueError('LED 제어 요청 형식이 잘못됐습니다.')
        with self._lock:
            if body.keys() == {'auto'} and type(body['auto']) is bool:
                auto = body['auto']
                if auto != self.state['auto']:
                    self._apply(self._automatic if auto else OFF, auto)
                return self.state
            if body.keys() == {'clear'} and body['clear'] is True:
                sectors = OFF
            elif (body.keys() == {'sector', 'color'} and type(body['sector']) is int
                  and 0 <= body['sector'] < SECTOR_COUNT and body['color'] in ('off', 'green', 'yellow', 'red')):
                colors = list(self.state['sectors'])
                colors[body['sector']] = body['color']
                sectors = tuple(colors)
            else:
                raise ValueError('LED 구역과 색상 또는 자동 출력 설정을 확인하세요.')
            if self.state['auto']:
                raise RuntimeError('자동 출력을 끈 후 수동으로 조작하세요.')
            self._apply(sectors, False)
            return self.state

    def _apply(self, sectors, auto):
        """드라이버 쓰기와 상태 교체를 직렬화하고, 변경이 있을 때만 화면을 갱신한다."""
        if sectors == self.state['sectors'] and auto == self.state['auto']:
            return False
        status = ('판정 대기' if sectors == UNKNOWN else '자동 출력') if auto else '수동 조작'
        state = dict(self.state, sectors=sectors, auto=auto, status=status,
                     revision=self.state['revision'] + 1)
        if self.driver is not None and sectors != self.state['sectors']:
            try:
                self.driver.update(sectors)
            except Exception as error:
                state.update(self._failed(error))
        self.state = state
        return True

    def _failed(self, error):
        self._blank()
        message = str(error) or type(error).__name__
        print(f'LED 매트릭스 출력 불가 · {message}', file=sys.stderr)
        return dict(connected=False, device='패널 출력 불가', error=message)

    def _blank(self):
        driver, self.driver = self.driver, None
        if driver is not None:
            try:
                driver.close()
            except Exception as error:
                print(f'LED 매트릭스 소등 실패 · {error}', file=sys.stderr)

    def close(self):
        """진행 중인 출력이 끝나면 소등한다."""
        with self._lock:
            self._blank()
