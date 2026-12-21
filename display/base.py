"""전방 좌·중·우, 후방 좌·중·우 순서의 6구역 패널과 G/B 배선 보정값."""
import math

WIDTH = 64
HEIGHT = 32
FIXED_PATTERN = ("green", "yellow", "red", "red", "yellow", "green")
COLORS = {
    "unknown": (0, 0, 0),
    "off": (0, 0, 0),
    "green": (0, 0, 40),
    "yellow": (56, 0, 56),  # G/B 교환 후 빨강과 초록을 같은 세기로 출력한다.
    "red": (100, 0, 0),
}


def validate_sectors(sectors):
    """출력하기 전에 전체 6구역의 색상 키를 확인한다."""
    if not isinstance(sectors, tuple) or len(sectors) != 6:
        raise ValueError("전방과 후방 6구역의 색상을 튜플로 지정하세요.")
    if any(not isinstance(value, str) or value not in COLORS for value in sectors):
        raise ValueError("지원하지 않는 구역 색상입니다.")


def sector_index(forward, left):
    """전방·좌측 좌표를 60도 반개구간의 구역 번호로 변환한다. 원점은 전방이다."""
    if forward == left == 0:
        return 1
    angle = math.degrees(math.atan2(left, forward))
    return (1, 0, 3, 4, 5, 2)[int(math.floor((angle + 30) / 60)) % 6]


def _pixel_sector(x, y):
    forward, left = (HEIGHT - 1) / 2 - y, (WIDTH - 1) / 2 - x
    # 여섯 반직선은 서로 마주 보는 세 직선이다. 수평 경계는 가운데 두 행을 대칭으로 끈다.
    if abs(forward) <= .5 or abs(abs(forward) - math.sqrt(3) * abs(left)) <= 1.:
        return -1
    return sector_index(forward, left)


PIXEL_MAP = tuple(_pixel_sector(x, y) for y in range(HEIGHT) for x in range(WIDTH))
