import time
import random
import numpy as np
import adafruit_blinka_raspberry_pi5_piomatter as piomatter

# Panel configuration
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

# RBG color correction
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
    framebuffer[:] = OFF

    for row in range(2):
        for col in range(3):

            # Choose a different color from previous state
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

    # 1-pixel black boundaries
    framebuffer[16, :, :] = OFF
    framebuffer[:, 21, :] = OFF
    framebuffer[:, 43, :] = OFF

    matrix.show()


try:
    print("Random 6-zone display running")
    print("Ctrl+C to exit")

    while True:
        update_random_zones()
        time.sleep(INTERVAL)

finally:
    framebuffer[:] = OFF
    matrix.show()
    print("Display OFF")
