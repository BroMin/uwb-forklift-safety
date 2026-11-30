import time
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
GREEN = (0, 0, 40)
YELLOW = (100, 0, 18)
RED = (100, 0, 0)

X_EDGE = [0, 21, 43, 64]
Y_EDGE = [0, 16, 32]

# Front: left, center, right
# Rear:  left, center, right
ZONE_COLORS = [
    [GREEN, YELLOW, RED],
    [RED, YELLOW, GREEN],
]

def draw_zones():
    framebuffer[:] = OFF

    for row in range(2):
        for col in range(3):
            y0, y1 = Y_EDGE[row], Y_EDGE[row + 1]
            x0, x1 = X_EDGE[col], X_EDGE[col + 1]
            framebuffer[y0:y1, x0:x1] = ZONE_COLORS[row][col]

    # 1-pixel black boundaries
    framebuffer[16, :, :] = OFF
    framebuffer[:, 21, :] = OFF
    framebuffer[:, 43, :] = OFF

    matrix.show()

try:
    draw_zones()
    print("Fixed 6-zone display running")
    print("Ctrl+C to exit")

    while True:
        time.sleep(1)

finally:
    framebuffer[:] = OFF
    matrix.show()
    print("Display OFF")
