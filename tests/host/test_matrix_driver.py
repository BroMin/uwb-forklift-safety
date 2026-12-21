"""Hardware-free checks for the six-sector display and diagnostic scripts."""
import contextlib
import importlib.util
import io
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from display import open_display
from display.base import COLORS


class MatrixDriverTests(unittest.TestCase):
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
            driver = open_display('PI5')
        geometry.assert_called_once_with(width=64, height=32, n_addr_lines=4,
                                        n_planes=6, n_temporal_planes=0, rotation=0)
        self.assertIs(backend.PioMatter.call_args.kwargs['framebuffer'], driver.framebuffer)
        states = ('green', 'yellow', 'red', 'unknown', 'off', 'green')
        driver.update(states)
        for i, state in enumerate(states):
            row, col = divmod(i, 3)
            self.assertEqual(tuple(driver.framebuffer[row * 16 + 1, (1, 22, 44)[col]]), COLORS[state])
        self.assertFalse(driver.framebuffer[16].any())
        self.assertFalse(driver.framebuffer[:, (21, 43)].any())
        self.assertEqual(COLORS['green'], (0, 0, 40))
        self.assertEqual(COLORS['yellow'], (100, 0, 18))
        self.assertEqual(COLORS['red'], (100, 0, 0))
        saved = driver.framebuffer.copy()
        for bad in [states[:5], list(states), ('RED',) * 6, (None,) * 6]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                driver.update(bad)
            self.assertTrue(np.array_equal(saved, driver.framebuffer))
        driver.close()
        self.assertFalse(driver.framebuffer.any())
        self.assertEqual(matrix.show.call_count, 2)

    def test_groups(self):
        with self.assertRaises(NotImplementedError):
            open_display('PI4')
        with self.assertRaises(ValueError):
            open_display('other')

    def test_scripts(self):
        for name in ['01_six_zone', '02_random_zone']:
            with self.subTest(name=name):
                path = Path(__file__).resolve().parents[2] / 'display' / 'tests' / (name + '.py')
                spec = importlib.util.spec_from_file_location(name, path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                driver = Mock()
                output = io.StringIO()
                with patch.object(module, 'open_display', return_value=driver), \
                     patch.object(sys, 'argv', [str(path), '--seconds', '1']), \
                     patch.object(module.time, 'sleep'), contextlib.redirect_stdout(output):
                    if name.startswith('02'):
                        with patch.object(module.time, 'monotonic', side_effect=[0, 0, 2]):
                            module.main()
                    else:
                        module.main()
                driver.update.assert_called_once()
                self.assertEqual(len(driver.update.call_args.args[0]), 6)
                driver.close.assert_called_once()
                self.assertIn('Display OFF', output.getvalue())


if __name__ == '__main__':
    unittest.main()
