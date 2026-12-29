"""Hardware-free checks for the eight-sector display and diagnostic scripts."""
import contextlib
import importlib.util
import io
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from display import detect_pi_model, open_display
from display.base import COLORS, PIXEL_MAP, sector_index


class MatrixDriverTests(unittest.TestCase):
    def test_sector_geometry(self):
        import math
        self.assertEqual(sector_index(0, 0), 1)
        for angle, expected in ((-157.5, 5), (-112.5, 7), (-67.5, 2), (-22.5, 1), (22.5, 0), (67.5, 6), (112.5, 3), (157.5, 4)):
            radians = math.radians(angle)
            self.assertEqual(sector_index(math.cos(radians), math.sin(radians)), expected)
        self.assertEqual(len(PIXEL_MAP), 2048)
        self.assertEqual(set(PIXEL_MAP), set(range(8)))
        self.assertEqual(PIXEL_MAP[31], 1)
        self.assertEqual(PIXEL_MAP[-32], 4)
        self.assertEqual(PIXEL_MAP[16 * 64], 6)
        self.assertEqual(PIXEL_MAP[16 * 64 + 63], 7)

    def test_backend(self):
        geometry = Mock()
        matrix = Mock()
        backend = SimpleNamespace(
            Geometry=geometry, PioMatter=Mock(return_value=matrix),
            Orientation=SimpleNamespace(Normal=0),
            Colorspace=SimpleNamespace(RGB888Packed=1),
            Pinout=SimpleNamespace(AdafruitMatrixBonnet=2),
        )
        with patch.dict(sys.modules, {'adafruit_blinka_raspberry_pi5_piomatter': backend}):
            with patch.object(Path, 'read_bytes', return_value=b'Raspberry Pi 5 Model B Rev 1.0\0'):
                driver = open_display()
        self.assertEqual(driver.model, 'PI5')
        geometry.assert_called_once_with(width=64, height=32, n_addr_lines=4,
                                        n_planes=6, n_temporal_planes=0, rotation=0)
        self.assertIs(backend.PioMatter.call_args.kwargs['framebuffer'], driver.framebuffer)
        states = ('green', 'yellow', 'red', 'unknown', 'off', 'green', 'yellow', 'red')
        driver.update(states)
        for offset, index in enumerate(PIXEL_MAP):
            expected = COLORS[states[index]]
            self.assertEqual(tuple(driver.framebuffer[offset // 64, offset % 64]), expected)
        self.assertEqual(COLORS['green'], (0, 0, 40))
        self.assertEqual(COLORS['yellow'], (56, 0, 56))
        self.assertEqual(COLORS['red'], (100, 0, 0))
        driver.update(('yellow',) * 8)
        self.assertTrue(np.all(driver.framebuffer == COLORS['yellow']))
        saved = driver.framebuffer.copy()
        for bad in [states[:5], list(states), ('RED',) * 8, (None,) * 8]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                driver.update(bad)
            self.assertTrue(np.array_equal(saved, driver.framebuffer))
        driver.close()
        self.assertFalse(driver.framebuffer.any())
        self.assertEqual(matrix.show.call_count, 3)

    def test_pi4_secondary_device_tree(self):
        with patch.object(Path, 'read_bytes', side_effect=[
            FileNotFoundError(), b'Raspberry Pi 4 Model B Rev 1.5\0'
        ]) as read, patch('display.pi4.Pi4Display') as pi4, patch('display.pi5.Pi5Display') as pi5:
            self.assertIs(open_display(), pi4.return_value)
            self.assertEqual(read.call_count, 2)
            pi5.assert_not_called()

    def test_unknown_host_does_not_guess_a_driver(self):
        for name in (b'Raspberry Pi 400 Rev 1.0', b'Raspberry Pi 500', b'Raspberry Pi 3 Model B', b'PC', b''):
            with self.subTest(name=name), patch.object(Path, 'read_bytes', return_value=name):
                with self.assertRaises(RuntimeError):
                    detect_pi_model()
        with patch.object(Path, 'read_bytes', side_effect=PermissionError()), self.assertRaises(RuntimeError):
            open_display()

    def test_scripts(self):
        for name in ['01_eight_zone', '02_random_zone']:
            with self.subTest(name=name):
                path = Path(__file__).resolve().parents[2] / 'display' / 'tests' / (name + '.py')
                spec = importlib.util.spec_from_file_location(name, path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                driver = Mock()
                output = io.StringIO()
                with patch.object(module, 'open_display', return_value=driver) as factory, \
                     patch.object(sys, 'argv', [str(path), '--seconds', '1']), \
                     patch.object(module.time, 'sleep'), contextlib.redirect_stdout(output):
                    if name.startswith('02'):
                        with patch.object(module.time, 'monotonic', side_effect=[0, 0, 2]):
                            module.main()
                    else:
                        module.main()
                factory.assert_called_once_with()
                driver.update.assert_called_once()
                self.assertEqual(len(driver.update.call_args.args[0]), 8)
                driver.close.assert_called_once()
                self.assertIn('Display OFF', output.getvalue())


if __name__ == '__main__':
    unittest.main()
