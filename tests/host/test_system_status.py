import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import mock_open, patch
from urllib.error import HTTPError
from urllib.request import urlopen

from host.classes import system_status as status
from host.classes.web_viewer import WebViewer


class SystemStatusTests(unittest.TestCase):
    def test_linux_cpu_excludes_guest_and_counts_iowait_as_idle(self):
        with patch.object(Path, 'open', mock_open(read_data='cpu  50 10 20 100 10 3 5 2 20 5\n')):
            self.assertEqual(status.linux_cpu(), (200, 110))
        with patch.object(Path, 'read_text', return_value='MemTotal: 100 kB\nMemAvailable: 30 kB\n'):
            self.assertEqual(status.linux_memory(), (102400, 30720))
        with patch.object(Path, 'read_text', return_value='MemFree: 10 kB\n'):
            self.assertIsNone(status.linux_memory())

    def test_only_cpu_temperature(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for i, kind in enumerate(('gpu-thermal', 'cpu-thermal')):
                zone = root / f'thermal_zone{i}'
                zone.mkdir()
                (zone / 'type').write_text(kind)
                (zone / 'temp').write_text(str(70000 - i * 12500))
            with patch.object(status, 'Path', return_value=root):
                self.assertEqual(status.cpu_temperature(), 57.5)
                (zone / 'temp').write_text('unavailable')
                self.assertIsNone(status.cpu_temperature())

    def test_cached_cpu_deltas_and_resume(self):
        monitor = status.SystemStatus()
        with (patch.object(status, 'sys', SimpleNamespace(platform='linux')),
              patch.object(status.time, 'monotonic', side_effect=[1, 1.5, 2, 10]),
              patch.object(status.time, 'process_time', side_effect=[1, 2.5, 4]),
              patch.object(status, 'linux_cpu', side_effect=[(100, 40), (200, 115), (900, 220)]),
              patch.object(status, 'linux_memory', return_value=(1024, 256)),
              patch.object(status, 'cpu_temperature', return_value=61.5),
              patch('host.classes.performance_monitor.rss_bytes', return_value=128)):
            first = monitor.snapshot()
            self.assertIsNone(first['cpu_pct'])
            self.assertIs(monitor.snapshot(), first)
            self.assertEqual(monitor.snapshot(), dict(cpu_pct=25, cpu_temp_c=61.5, ram_total=1024,
                                                      ram_used=768, process_cpu_pct=150, process_rss=128))
            self.assertIsNone(monitor.snapshot()['process_cpu_pct'])

    def test_live_endpoint_independent_of_performance_and_absent_on_replay(self):
        config = SimpleNamespace(anchor_positions_m={'RX1': [0, 0]}, master='RX1', host_performance_monitor=False)
        for live in (True, False):
            viewer = WebViewer(config, port=0, live=live)
            viewer.start()
            try:
                url = f'http://127.0.0.1:{viewer.port}/system'
                if live:
                    with urlopen(url, timeout=3) as response:
                        self.assertEqual(response.headers['Cache-Control'], 'no-store')
                        data = json.load(response)
                    self.assertIn('cpu_temp_c', data)
                    self.assertIn('ram_total', data)
                    self.assertNotIn('system', viewer.snapshot())
                else:
                    with self.assertRaises(HTTPError) as error:
                        urlopen(url, timeout=3)
                    self.assertEqual(error.exception.code, 404)
                    error.exception.close()
            finally:
                viewer.close()
