"""Pi 5 LED 매트릭스의 여섯 구역 색상을 1초마다 바꾼다."""

import argparse
import time
import random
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

COLORS = {
    "GREEN": (0, 0, 40),
    "YELLOW": (100, 0, 18),
    "RED": (100, 0, 0),
}

X_EDGE = [0, 21, 43, 64]
Y_EDGE = [0, 16, 32]

ZONE_NAMES = [
    ["LEFT FRONT", "FRONT", "RIGHT FRONT"],
    ["LEFT REAR", "REAR", "RIGHT REAR"],
]

INTERVAL = 1.0  # seconds

previous_colors = [[None] * 3 for _ in range(2)]


def update_random_zones():
    """각 구역의 직전 색을 제외한 후보 중에서 새 색을 골라 표시한다."""
    framebuffer[:] = OFF

    for row in range(2):
        for col in range(3):

            available = [
                name for name in COLORS
                if name != previous_colors[row][col]
            ]

            color_name = random.choice(available)
            previous_colors[row][col] = color_name

            x0, x1 = X_EDGE[col], X_EDGE[col + 1]
            y0, y1 = Y_EDGE[row], Y_EDGE[row + 1]

            framebuffer[y0:y1, x0:x1] = COLORS[color_name]

            print(
                f"{ZONE_NAMES[row][col]}: {color_name}",
                end=" | "
            )

    print()

    #[1]: 구역 사이 1픽셀 소등
    framebuffer[16, :, :] = OFF
    framebuffer[:, 21, :] = OFF
    framebuffer[:, 43, :] = OFF

    matrix.show()


def main():
    """--seconds에 지정한 양의 정수 시간만큼 색을 갱신한다. 생략하면 Ctrl+C까지 유지한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, help="점등 시간 [초]")
    args = parser.parse_args()
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds는 양의 정수여야 합니다.")
    deadline = time.monotonic() + args.seconds if args.seconds is not None else float("inf")
    try:
        print("Random 6-zone display running")
        print("Ctrl+C to exit")
        while (remaining := deadline - time.monotonic()) > 0:
            update_random_zones()
            time.sleep(min(INTERVAL, remaining))
    finally:
        framebuffer[:] = OFF
        matrix.show()
        print("Display OFF")


if __name__ == "__main__":
    main()
