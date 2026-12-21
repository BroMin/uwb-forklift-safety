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
            self.assertEqual(status.linux_cpu(), ((200, 110), []))
        with patch.object(Path, 'read_text', return_value='MemTotal: 100 kB\nMemAvailable: 30 kB\n'):
            self.assertEqual(status.linux_memory(), (102400, 30720))
        with patch.object(Path, 'read_text', return_value='MemFree: 10 kB\n'):
            self.assertIsNone(status.linux_memory())

    def test_linux_core_order_and_missing_index(self):
        data = 'cpu 1 2 3 4\ncpu2 50 10 20 100 10 3 5 2 20 5\ncpu0 1 2 3 4\n'
        with patch.object(Path, 'open', mock_open(read_data=data)):
            self.assertEqual(status.linux_cpu(), ((10, 4), [(10, 4), None, (200, 110)]))

    def test_core_reset_unavailable_and_resume(self):
        monitor = status.SystemStatus()
        with (patch.object(status, 'sys', SimpleNamespace(platform='linux')),
              patch.object(status.time, 'monotonic', side_effect=[1, 2, 3, 4, 8]),
              patch.object(status, 'linux_cpu', side_effect=[
                  (None, [(100, 40)]), (None, [(90, 30)]), (None, []),
                  (None, [(200, 50)]), (None, [(300, 100)])]),
              patch.object(status, 'linux_memory', return_value=None),
              patch.object(status, 'cpu_temperature', return_value=None),
              patch('host.classes.performance_monitor.rss_bytes', return_value=None)):
            for expected in ([None], [None], [], [None], [None]):
                self.assertEqual(monitor.snapshot()['cpu_cores_pct'], expected)

    @unittest.skipUnless(status.sys.platform == 'win32', 'Windows native counters')
    def test_windows_cpu_counters_return_per_processor_totals(self):
        rows = status.windows_cpu_cores()
        self.assertGreater(len(rows), 0)
        self.assertTrue(all(total >= idle >= 0 for total, idle in rows))

    def test_four_cpus_only_recent_workers_visible_and_resources_combined(self):
        monitor = status.SystemStatus()
        with (patch.object(status, 'sys', SimpleNamespace(platform='linux')),
              patch.object(status.time, 'monotonic', side_effect=[1, 2]),
              patch.object(status.time, 'process_time', side_effect=[2., 2.25]),
              patch.object(status.activity, 'recent', side_effect=[[], [1, 3]]),
              patch.object(status, 'linux_cpu', side_effect=[
                  ((400, 200), [(100, 50)]*4),
                  ((800, 400), [(200, 130), (200, 120), (200, 80), (200, 70)])]),
              patch.object(status, 'linux_memory', return_value=None),
              patch.object(status, 'cpu_temperature', return_value=None),
              patch('host.classes.performance_monitor.rss_bytes', return_value=100)):
            monitor.worker_rss = 50
            monitor.worker_samples = dict(usb=(.9, .4), compute=(.8, .6))
            self.assertEqual(monitor.snapshot()['active_cpu_ids'], [])
            monitor.worker_rss = 70
            monitor.worker_samples = dict(usb=(1.9, .65), compute=(1.8, 1.1))
            snapshot = monitor.snapshot()
            self.assertEqual(snapshot['active_cpu_ids'], [1, 3])
            self.assertEqual([snapshot['cpu_cores_pct'][i] for i in snapshot['active_cpu_ids']], [30., 80.])
            self.assertEqual(snapshot['process_cpu_by_role'], dict(usb=25., compute=50., output=25.))
            self.assertEqual(snapshot['process_cpu_pct'], 100.)
            self.assertEqual(snapshot['process_rss'], 170)

    def test_role_samples_missing_stale_reset_and_recovery(self):
        monitor = status.SystemStatus()
        monitor.worker_samples = dict(usb=None, compute=None)
        with (patch.object(status, 'sys', SimpleNamespace(platform='unsupported')),
              patch.object(status.time, 'monotonic', side_effect=[1, 2, 3, 4, 5, 6]),
              patch.object(status.time, 'process_time', side_effect=[1, 1.2, 1.4, 1.6, 1.8, 2])):
            self.assertEqual(monitor.snapshot()['process_cpu_by_role'], dict(usb=None, compute=None, output=None))
            monitor.worker_samples = dict(usb=(2, 100), compute=(2, 200))
            self.assertIsNone(monitor.snapshot()['process_cpu_pct'])
            monitor.worker_samples = dict(usb=(3, 100.5), compute=(3, 200.25))
            sample = monitor.snapshot()
            self.assertEqual(sample['process_cpu_by_role'], dict(usb=50, compute=25, output=20))
            self.assertEqual(sample['process_cpu_pct'], 95)
            self.assertIsNone(monitor.snapshot()['process_cpu_by_role']['usb'])
            monitor.worker_samples = dict(usb=(5, 1), compute=(5, 201))
            self.assertIsNone(monitor.snapshot()['process_cpu_by_role']['usb'])
            monitor.worker_samples = dict(usb=(6, 1.5), compute=(6, 201.5))
            self.assertEqual(monitor.snapshot()['process_cpu_by_role']['usb'], 50)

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
              patch.object(status.activity, 'recent', return_value=[0, 4]),
              patch.object(status.time, 'monotonic', side_effect=[1, 1.5, 2, 10]),
              patch.object(status.time, 'process_time', side_effect=[1, 2.5, 4]),
              patch.object(status, 'linux_cpu', side_effect=[
                  ((100, 40), [(100, 50)]), ((200, 115), [(200, 75)]), ((900, 220), [(900, 220)])]),
              patch.object(status, 'linux_memory', return_value=(1024, 256)),
              patch.object(status, 'cpu_temperature', return_value=61.5),
              patch('host.classes.performance_monitor.rss_bytes', return_value=128)):
            first = monitor.snapshot()
            self.assertIsNone(first['cpu_pct'])
            self.assertIs(monitor.snapshot(), first)
            self.assertEqual(monitor.snapshot(), dict(cpu_pct=25, cpu_cores_pct=[75], active_cpu_ids=[0], cpu_temp_c=61.5, ram_total=1024,
                                                      ram_used=768, process_cpu_pct=150, process_cpu_by_role={'host': 150}, process_rss=128))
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
                    self.assertIsInstance(data['cpu_cores_pct'], list)
                    self.assertIsInstance(data['active_cpu_ids'], list)
                    self.assertNotIn('system', viewer.snapshot())
                else:
                    with self.assertRaises(HTTPError) as error:
                        urlopen(url, timeout=3)
                    self.assertEqual(error.exception.code, 404)
                    error.exception.close()
            finally:
                viewer.close()
