import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from host.classes import cpu_activity as activity


class CpuActivityTests(unittest.TestCase):
    def test_window_order_and_refresh(self):
        with (patch.object(activity, '_cpu_sampler', return_value=iter([3, 1, 3]).__next__),
              patch.object(activity.time, 'perf_counter', side_effect=[1, 1.5, 2, 2.25, 2.76, 3.26])):
            tracker = activity.CpuActivity()
            tracker.mark()
            tracker.mark()
            tracker.mark()
            self.assertEqual(tracker.recent(), [1, 3])
            self.assertEqual(tracker.recent(), [3])
            self.assertEqual(tracker.recent(), [])

    def test_unavailable_and_failed_sample(self):
        for sample in (None, lambda: -1):
            with patch.object(activity, '_cpu_sampler', return_value=sample):
                tracker = activity.CpuActivity()
                tracker.mark()
                self.assertEqual(tracker.recent(), [])
        with patch.object(activity, '_cpu_sampler', return_value=lambda: (_ for _ in ()).throw(OSError())):
            tracker = activity.CpuActivity()
            tracker.mark()
            self.assertEqual(tracker.recent(), [])

    def test_shared_between_threads(self):
        with (patch.object(activity, '_cpu_sampler', return_value=lambda: 2),
              patch.object(activity.time, 'perf_counter', return_value=1)):
            tracker = activity.CpuActivity()
            with ThreadPoolExecutor(max_workers=4) as pool:
                list(pool.map(lambda _: tracker.mark(), range(100)))
            self.assertEqual(tracker.recent(), [2])

    def test_merge_preserves_latest_and_expires_delayed_samples(self):
        tracker = activity.CpuActivity()
        tracker.merge({1: 6., 5: 7.})
        tracker.merge({1: 1., 3: 2.})
        with patch.object(activity.time, 'perf_counter', return_value=7.):
            self.assertEqual(tracker.recent(), [1, 5])

    def test_unsupported_platform(self):
        with patch.object(activity.sys, 'platform', 'unsupported'):
            self.assertIsNone(activity._cpu_sampler())
