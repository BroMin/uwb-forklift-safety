"""8방향 LED 패널의 구역 배치와 G/B 배선 보정값."""
import math

WIDTH = 64
HEIGHT = 32
DIRECTIONS = ("전방 좌", "정면", "전방 우", "후방 좌", "정후방", "후방 우", "좌측", "우측")
SECTOR_COUNT = len(DIRECTIONS)
# 정면부터 반시계 방향으로 순회한다. 기존 수동 제어의 0~5번에 좌우 두 방향을 추가했다.
SECTOR_ORDER = (1, 0, 6, 3, 4, 5, 7, 2)
FIXED_PATTERN = ("green", "yellow", "red", "red", "yellow", "green", "green", "red")
COLORS = {
    "unknown": (0, 0, 0),
    "off": (0, 0, 0),
    "green": (0, 0, 40),
    "yellow": (56, 0, 56),  # G/B 교환 후 빨강과 초록을 같은 세기로 출력한다.
    "red": (100, 0, 0),
}


def validate_sectors(sectors):
    """출력하기 전에 전체 8구역의 색상 키를 확인한다."""
    if not isinstance(sectors, tuple) or len(sectors) != SECTOR_COUNT:
        raise ValueError("8방향의 색상을 튜플로 지정하세요.")
    if any(not isinstance(value, str) or value not in COLORS for value in sectors):
        raise ValueError("지원하지 않는 구역 색상입니다.")


def sector_index(forward, left):
    """전방·좌측 좌표를 45도 반개구간의 구역 번호로 변환한다. 원점은 전방이다."""
    if forward == left == 0:
        return 1
    angle = math.degrees(math.atan2(left, forward))
    position = (angle + 22.5) / 45
    # atan2의 경계 반올림 오차를 정수 경계에 맞춘다.
    nearest = round(position)
    if math.isclose(position, nearest, rel_tol=0, abs_tol=1e-14):
        position = nearest
    return SECTOR_ORDER[math.floor(position) % SECTOR_COUNT]


def _pixel_sector(x, y):
    forward, left = (HEIGHT - 1) / 2 - y, (WIDTH - 1) / 2 - x
    return sector_index(forward, left)


PIXEL_MAP = tuple(_pixel_sector(x, y) for y in range(HEIGHT) for x in range(WIDTH))
