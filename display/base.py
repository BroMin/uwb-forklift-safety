"""전방 좌·중·우, 후방 좌·중·우 순서의 6구역 패널과 G/B 배선 보정값."""
WIDTH = 64
HEIGHT = 32
X_EDGE = (0, 21, 43, 64)
Y_EDGE = (0, 16, 32)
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


def sector_rectangles(sectors):
    """6구역의 (시작 x, 시작 y, 끝 x, 끝 y, RGB)를 반환한다. 끝 좌표와 검은 경계선은 제외한다."""
    validate_sectors(sectors)
    rectangles = []
    for index, color in enumerate(sectors):
        row, col = divmod(index, 3)
        x0 = X_EDGE[col] + int(col > 0)
        y0 = Y_EDGE[row] + int(row > 0)
        rectangles.append((x0, y0, X_EDGE[col + 1], Y_EDGE[row + 1], COLORS[color]))
    return rectangles
