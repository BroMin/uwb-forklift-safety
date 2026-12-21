"""Pi 5 전용 Piomatter 드라이버. 실제 점등을 요청한 경우에만 라이브러리를 불러온다."""
from .base import WIDTH, HEIGHT, X_EDGE, Y_EDGE, COLORS, validate_sectors


class Pi5Display:
    def __init__(self):
        import numpy as np
        import adafruit_blinka_raspberry_pi5_piomatter as piomatter

        geometry = piomatter.Geometry(
            width=WIDTH, height=HEIGHT, n_addr_lines=4, n_planes=6,
            n_temporal_planes=0, rotation=piomatter.Orientation.Normal,
        )
        self.framebuffer = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        self.matrix = piomatter.PioMatter(
            colorspace=piomatter.Colorspace.RGB888Packed,
            pinout=piomatter.Pinout.AdafruitMatrixBonnet,
            framebuffer=self.framebuffer, geometry=geometry,
        )

    def update(self, sectors):
        """전방 좌·중·우, 후방 좌·중·우의 6개 색상 키를 패널 한 프레임에 반영한다."""
        validate_sectors(sectors)
        for index, color in enumerate(sectors):
            row, col = divmod(index, 3)
            self.framebuffer[Y_EDGE[row]:Y_EDGE[row + 1],
                             X_EDGE[col]:X_EDGE[col + 1]] = COLORS[color]
        self.framebuffer[Y_EDGE[1], :, :] = COLORS["off"]
        for edge in X_EDGE[1:-1]:
            self.framebuffer[:, edge, :] = COLORS["off"]
        self.matrix.show()

    def close(self):
        """종료할 때 패널을 소등한다."""
        self.framebuffer[:] = COLORS["off"]
        self.matrix.show()
