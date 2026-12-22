"""Pi 4·5 LED 매트릭스의 여덟 구역 색상을 1초마다 바꾼다."""

import argparse
import time
import random
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from display import open_display

COLORS = ("GREEN", "YELLOW", "RED")
ZONE_NAMES = ("LEFT FRONT", "FRONT", "RIGHT FRONT", "LEFT REAR", "REAR", "RIGHT REAR", "LEFT", "RIGHT")
INTERVAL = 1.0
previous_colors = [None] * 8


def update_random_zones(driver):
    """각 구역의 직전 색을 제외한 후보 중에서 새 색을 골라 표시한다."""
    for index, zone in enumerate(ZONE_NAMES):
        available = [name for name in COLORS if name != previous_colors[index]]
        color_name = random.choice(available)
        previous_colors[index] = color_name
        print(f"{zone}: {color_name}", end=" | ")
    print()
    driver.update(tuple(name.lower() for name in previous_colors))


def main():
    """--seconds에 지정한 양의 정수 시간만큼 색을 갱신한다. 생략하면 Ctrl+C까지 유지한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, help="점등 시간 [초]")
    args = parser.parse_args()
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds는 양의 정수여야 합니다.")
    driver = open_display()
    deadline = time.monotonic() + args.seconds if args.seconds is not None else float("inf")
    try:
        print("Random 8-zone display running")
        print("Ctrl+C to exit")
        while (remaining := deadline - time.monotonic()) > 0:
            update_random_zones(driver)
            time.sleep(min(INTERVAL, remaining))
    finally:
        driver.close()
        print("Display OFF")


if __name__ == "__main__":
    main()
