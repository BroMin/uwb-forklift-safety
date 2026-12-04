"""Pi 5 LED 매트릭스의 여섯 구역을 고정 색상으로 점등한다."""

import argparse
import time
import numpy as np
import adafruit_blinka_raspberry_pi5_piomatter as piomatter

#[1]: 패널 해상도와 하드웨어 설정
WIDTH = 64
HEIGHT = 32

geometry = piomatter.Geometry(
    width=WIDTH,
    height=HEIGHT,
    n_addr_lines=4,
    n_planes=6,
    n_temporal_planes=0,
    rotation=piomatter.Orientation.Normal
)

framebuffer = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)

matrix = piomatter.PioMatter(
    colorspace=piomatter.Colorspace.RGB888Packed,
    pinout=piomatter.Pinout.AdafruitMatrixBonnet,
    framebuffer=framebuffer,
    geometry=geometry
)

#[2]: 패널 보정 색상과 구역 경계
OFF = (0, 0, 0)
GREEN = (0, 0, 40)
YELLOW = (100, 0, 18)
RED = (100, 0, 0)

X_EDGE = [0, 21, 43, 64]
Y_EDGE = [0, 16, 32]

ZONE_COLORS = [
    [GREEN, YELLOW, RED],
    [RED, YELLOW, GREEN],
]

def draw_zones():
    """전방과 후방의 여섯 구역에 지정한 색을 표시한다."""
    framebuffer[:] = OFF

    for row in range(2):
        for col in range(3):
            y0, y1 = Y_EDGE[row], Y_EDGE[row + 1]
            x0, x1 = X_EDGE[col], X_EDGE[col + 1]
            framebuffer[y0:y1, x0:x1] = ZONE_COLORS[row][col]

    #[1]: 구역 사이 1픽셀 소등
    framebuffer[16, :, :] = OFF
    framebuffer[:, 21, :] = OFF
    framebuffer[:, 43, :] = OFF

    matrix.show()

def main():
    """--seconds에 지정한 양의 정수 시간만큼 점등한다. 생략하면 Ctrl+C까지 유지한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, help="점등 시간 [초]")
    args = parser.parse_args()
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds는 양의 정수여야 합니다.")
    try:
        draw_zones()
        print("Fixed 6-zone display running")
        print("Ctrl+C to exit")
        if args.seconds is None:
            while True:
                time.sleep(1)
        else:
            time.sleep(args.seconds)
    finally:
        framebuffer[:] = OFF
        matrix.show()
        print("Display OFF")


if __name__ == "__main__":
    main()
