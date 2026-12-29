"""Adaptive Blink skipping keeps sensor processing and display independent."""
import json
import unittest
from contextlib import closing
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from host.classes.blink_pipeline import Blink, BlinkPipeline, BlinkSkip
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


class BlinkSkipTests(unittest.TestCase):
    def test_default_and_configuration_validation(self):
        policy = BlinkSkip()
        self.assertEqual(policy.snapshot(), dict(enabled=True, skip_count=0, period=0, skipped=0, revision=0))
        policy.configure({"enabled": False})
        self.assertFalse(policy.decide(2, 20, 0))
        response = policy.configure({"enabled": True})
        self.assertEqual(response, {"blink_skip": policy.snapshot()})
        self.assertTrue(policy.snapshot()["enabled"])
        for payload in (None, [], {}, {"enabled": 1}, {"enabled": "true"}, {"enabled": None},
                        {"enabled": True, "unknown": 1}):
            with self.subTest(payload=payload), self.assertRaises((ValueError, TypeError)):
                policy.configure(payload)

    def test_small_backlog_and_recovery(self):
        policy = BlinkSkip()
        policy.decide(2, 2, 0)
        policy.decide(2, 2, 99_999_999)
        self.assertEqual(policy.snapshot()["skip_count"], 0)
        for step, ratio in enumerate(((1, 4), (1, 3), (1, 2), (2, 3), (3, 4), (4, 5)), 1):
            policy.decide(2, 2, step * 100_000_000)
            state = policy.snapshot()
            self.assertEqual((state["skip_count"], state["period"]), ratio)
        for step in range(7):
            policy.decide(2, step % 2, 700_000_000 + step * 200_000_000)
        self.assertEqual(policy.snapshot()["skip_count"], 0)

    def test_drain_until_near_empty_then_release_boost(self):
        policy = BlinkSkip()
        for step, (pending, period) in enumerate(((8, 8), (16, 32), (273, 64), (272, 64),
                                                  (40, 64), (2, 64), (1, 4), (0, 0))):
            policy.decide(2, pending, step * 200_000_000)
            self.assertEqual(policy.snapshot()["period"], period)

    def test_stalled_drain_keeps_increasing_even_below_next_threshold(self):
        policy = BlinkSkip()
        for step, period in enumerate((8, 16, 32, 64, 64)):
            policy.decide(2, 8, step * 100_000_000)
            self.assertEqual(policy.snapshot()["period"], period)
        policy.decide(2, 0, 500_000_000)
        self.assertEqual(policy.snapshot()["period"], 4)

    def test_heavy_load_drains_without_starving_either_tag(self):
        # 초당 100건 유입, 스킵 시 1ms, 전부 계산하면 40ms.
        policy = BlinkSkip(tag_count=2)
        now = 0
        solved = [0, 0]
        depths = []
        for index in range(1273):
            now = max(now, (index - 273) * 10)
            pending = 273 + now // 10 - index
            if index >= 500:
                depths.append(pending)
            if policy.decide(2 + index % 2, pending, now * 1_000_000):
                now += 1
            else:
                solved[index % 2] += 1
                now += 40
        self.assertLessEqual(max(depths), 12)
        self.assertLessEqual(min(depths), 1)
        self.assertGreater(min(solved), 70)
        self.assertLess(abs(solved[0] - solved[1]), 10)

    def test_threshold_tag_counters_and_disable(self):
        policy = BlinkSkip()
        policy.configure({"enabled": True})
        policy.decide(2, 4, 0)
        self.assertEqual([policy.decide(2, 4, 500_000_000) for _ in range(4)], [False, False, False, True])
        self.assertEqual([policy.decide(3, 4, 500_000_000) for _ in range(4)], [False, False, False, True])
        skipped = policy.snapshot()["skipped"]
        self.assertEqual(skipped, 2)
        policy.configure({"enabled": False})
        self.assertFalse(policy.decide(2, 100, 1_000_000_000))
        self.assertEqual(policy.snapshot()["skipped"], skipped)


class BlinkSkipIntegrationTests(unittest.TestCase):
    def test_control_and_live_cadence(self):
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=[], dynamic_delay_control=False))
        with closing(WebViewer(config, port=0, controls=SimpleNamespace(access_code='test'))) as viewer:
            pipeline = BlinkPipeline(SimpleNamespace(config=config, viewer=viewer, sensors=SimpleNamespace(),
                                                     tracker=SimpleNamespace(by_mac={})))
            pipeline.bind()
            self.assertFalse(viewer.blink_status()['blink_skip']['enabled'])
            viewer.start()
            url = f'http://127.0.0.1:{viewer.port}'
            command = Request(url + '/blink-skip', b'{"enabled":true}',
                              headers={'Origin': url, 'Content-Type': 'application/json'})
            with urlopen(command, timeout=3) as response:
                self.assertTrue(json.load(response)['blink_skip']['enabled'])
            self.assertFalse(config.dynamic_delay_control)  # 웹 변경은 이번 실행에만 적용한다.
            pipeline.skip.decide(3, 3, 0)
            for i in range(4):
                pipeline.skip.decide(3, 4, 100_000_000+i)
            with urlopen(url + '/data?after=-1', timeout=3) as response:
                state = json.load(response)['blink_skip']
            self.assertEqual((state['period'], state['skip_count'], state['skipped']), (4, 1, 1))
            command.add_header('Origin', 'http://other')
            with self.assertRaises(HTTPError) as caught:
                urlopen(command, timeout=3)
            caught.exception.close()
            self.assertEqual(caught.exception.code, 403)

    def test_skipped_blink_keeps_imu_and_cir_without_solving(self):
        viewer = Mock()
        session = SimpleNamespace(config=parse_run_config(DEFAULT_RUN_CONFIG), viewer=viewer,
                                  performance=None, quiet=False, safety=Mock(),
                                  tracker=Mock(), publish_one=Mock())
        pipeline = BlinkPipeline(session)
        self.assertTrue(pipeline.skip.snapshot()['enabled'])
        pipeline.pending = 10
        pipeline.skip = Mock()
        pipeline.skip.decide.return_value = True
        samples = [{"x": 1}]
        imu = Mock(return_value=[{"speed_mps": 1.0}])
        solve = Mock()
        row = object()
        group = Blink(2, 1, 1, cir=[("RX1", row)], events=[(imu, (samples,))],
                      tag_samples=samples, solve=solve, wall=1., ready_ns=2)
        pipeline.outstanding[2] = deque([2])
        pipeline._run_blink(group)
        solve.assert_not_called()
        session.tracker.for_mac.assert_not_called()
        session.publish_one.assert_not_called()
        viewer.networks.match.assert_not_called()
        imu.assert_called_once_with(samples)
        viewer.publish_binary_cir.assert_called_once_with(2, "RX1", row, infer=False)
        self.assertFalse(pipeline.outstanding[2])
        self.assertEqual(pipeline.unpaired, 0)
        self.assertEqual(pipeline.busy_since, 0)
        pipeline.skip.decide.assert_called_once()
