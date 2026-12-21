"""Pi 4 Adafruit Matrix Bonnet output using hzeller's rgbmatrix binding."""
import os

from .base import WIDTH, HEIGHT, COLORS, PIXEL_MAP, validate_sectors


class Pi4Display:
    model = "PI4"

    def __init__(self):
        from rgbmatrix import RGBMatrix, RGBMatrixOptions

        # 네이티브 드라이버를 열기 전에 GPIO 접근 권한을 확인한다.
        if not any(os.access(path, os.R_OK | os.W_OK) for path in ("/dev/gpiomem", "/dev/mem")):
            raise PermissionError("Pi 4 LED 매트릭스 · GPIO 장치 접근 권한을 확인하세요.")
        options = RGBMatrixOptions()
        options.rows = HEIGHT
        options.cols = WIDTH
        options.chain_length = 1
        options.parallel = 1
        options.hardware_mapping = "adafruit-hat"
        options.gpio_slowdown = 2
        self.matrix = RGBMatrix(options=options)
        self.matrix.luminanceCorrect = False  # Pi 5와 같은 RGB 세기 값을 사용한다.
        self.canvas = self.matrix.CreateFrameCanvas()

    def update(self, sectors):
        """6구역을 모두 그린 후 수직 동기 시점에 한 프레임으로 표시한다."""
        validate_sectors(sectors)
        self.canvas.Clear()
        for offset, index in enumerate(PIXEL_MAP):
            if index >= 0:
                self.canvas.SetPixel(offset % WIDTH, offset // WIDTH, *COLORS[sectors[index]])
        self.canvas = self.matrix.SwapOnVSync(self.canvas)

    def close(self):
        """표시 중인 프레임과 대기 버퍼를 모두 지운다."""
        self.canvas.Clear()
        self.canvas = self.matrix.SwapOnVSync(self.canvas)
        self.canvas.Clear()
