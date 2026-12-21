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
    "yellow": (100, 0, 18),
    "red": (100, 0, 0),
}


def validate_sectors(sectors):
    """출력하기 전에 전체 6구역의 색상 키를 확인한다."""
    if not isinstance(sectors, tuple) or len(sectors) != 6:
        raise ValueError("전방과 후방 6구역의 색상을 튜플로 지정하세요.")
    if any(not isinstance(value, str) or value not in COLORS for value in sectors):
        raise ValueError("지원하지 않는 구역 색상입니다.")
