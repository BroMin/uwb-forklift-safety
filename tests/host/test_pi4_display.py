"""실제 GPIO 없이 Pi 4 드라이버의 8구역과 프레임 교체를 확인한다."""
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from display.base import COLORS, FIXED_PATTERN, PIXEL_MAP
from display.pi4 import Pi4Display


class Pi4DisplayTests(unittest.TestCase):
    def setUp(self):
        self.front, self.back = Mock(), Mock()
        self.matrix = Mock()
        self.matrix.CreateFrameCanvas.return_value = self.back
        self.matrix.SwapOnVSync.return_value = self.front
        self.factory = Mock(return_value=self.matrix)
        modules = patch.dict(sys.modules, {"rgbmatrix": SimpleNamespace(
            RGBMatrix=self.factory, RGBMatrixOptions=SimpleNamespace,
        )})
        modules.start()
        self.addCleanup(modules.stop)
        with patch('display.pi4.os.access', return_value=True):
            self.driver = Pi4Display()

    def test_configuration(self):
        options = self.factory.call_args.kwargs["options"]
        self.assertEqual((options.cols, options.rows, options.chain_length, options.parallel), (64, 32, 1, 1))
        self.assertEqual(options.hardware_mapping, "adafruit-hat")
        self.assertIs(self.matrix.luminanceCorrect, False)
        self.assertEqual(self.driver.model, "PI4")

    def test_missing_gpio_does_not_open_native_driver(self):
        with patch('display.pi4.os.access', return_value=False), self.assertRaises(PermissionError):
            Pi4Display()
        self.factory.assert_called_once()

    def test_frame_pixels_and_swap(self):
        self.driver.update(FIXED_PATTERN)
        expected = {
            (offset % 64, offset // 64): COLORS[FIXED_PATTERN[index]]
            for offset, index in enumerate(PIXEL_MAP)
        }
        actual = {call.args[:2]: call.args[2:] for call in self.back.SetPixel.call_args_list}
        self.assertEqual(actual, expected)
        self.back.Clear.assert_called_once_with()
        self.matrix.SwapOnVSync.assert_called_once_with(self.back)
        self.assertIs(self.driver.canvas, self.front)

    def test_solid_yellow_fills_panel(self):
        self.driver.update(("yellow",) * 8)
        calls = self.back.SetPixel.call_args_list
        self.assertEqual(len(calls), 2048)
        self.assertTrue(all(call.args[2:] == COLORS["yellow"] for call in calls))

    def test_invalid_frame_does_not_clear_or_swap(self):
        with self.assertRaises(ValueError):
            self.driver.update(("red",))
        self.back.Clear.assert_not_called()
        self.matrix.SwapOnVSync.assert_not_called()

    def test_close_blanks_both_buffers(self):
        self.driver.close()
        self.back.Clear.assert_called_once_with()
        self.matrix.SwapOnVSync.assert_called_once_with(self.back)
        self.front.Clear.assert_called_once_with()
