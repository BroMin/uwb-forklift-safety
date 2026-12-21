"""Pi 5 LED 매트릭스의 여섯 구역을 고정 색상으로 점등한다."""

import argparse
import time
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from display import open_display
from display.base import FIXED_PATTERN


def draw_zones(driver):
    """전방과 후방의 여섯 구역에 지정한 색을 표시한다."""
    driver.update(FIXED_PATTERN)


def main():
    """--seconds에 지정한 양의 정수 시간만큼 점등한다. 생략하면 Ctrl+C까지 유지한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, help="점등 시간 [초]")
    args = parser.parse_args()
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds는 양의 정수여야 합니다.")
    driver = open_display("PI5")
    try:
        draw_zones(driver)
        print("Fixed 6-zone display running")
        print("Ctrl+C to exit")
        if args.seconds is None:
            while True:
                time.sleep(1)
        else:
            time.sleep(args.seconds)
    finally:
        driver.close()
        print("Display OFF")


if __name__ == "__main__":
    main()
