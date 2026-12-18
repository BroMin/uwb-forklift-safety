from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from host.classes.realtime_session import RealtimeSession
from host.classes.tracker import Tracker
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.stages.base import Devices
from host.stages.defaults import LeastSquaresSolver, LinearSolver, ReportLatency
from host.stages.loading import load_stage, load_stages
from host.stages.pipeline import start_realtime


class PipelineStageTests(unittest.TestCase):
    def test_legacy_solver_settings(self):
        old = {'positioning': 'host.stages.defaults:LinearPositioner'}
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, stages=old))
        self.assertEqual(config.stages, {'solver': 'host.stages.defaults:LinearSolver'})
        self.assertIn('positioning', old)
        previous = ['kalman.py', 'imu_kalman.py', 'cir_wls.py']
        self.assertEqual(parse_run_config(dict(DEFAULT_RUN_CONFIG, stages=old, filters=previous)).filters,
                         DEFAULT_RUN_CONFIG['filters'])
        self.assertEqual(parse_run_config(dict(DEFAULT_RUN_CONFIG, filters=previous)).filters, previous)
        self.assertEqual(parse_run_config(dict(DEFAULT_RUN_CONFIG, stages=old, filters=[])).filters, [])
        both = dict(old, solver='host.stages.defaults:LeastSquaresSolver')
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, stages=both))
        self.assertEqual(config.stages, {'solver': both['solver']})

    def test_loader_supports_alternative_solver_and_validates_parent(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        self.assertIsInstance(load_stage(config.stages, 'solver'), LeastSquaresSolver)
        settings = {'solver': 'host.stages.defaults:LinearSolver'}
        self.assertIsInstance(load_stage(settings, 'solver'), LinearSolver)
        with self.assertRaisesRegex(ValueError, 'Solver'):
            load_stage({'solver': 'host.stages.defaults:ReportLatency'}, 'solver')
        with self.assertRaisesRegex(ValueError, '알 수 없는 실행 단계'):
            load_stages({'pos': 'host.stages.defaults:LinearSolver'})
        self.assertNotIn('performance', load_stages(config.stages, host_performance_monitor=False))

    def test_startup_uses_discovered_devices_and_calls_stages_in_order(self):
        config = replace(parse_run_config(DEFAULT_RUN_CONFIG), host_performance_monitor=False)
        devices = Devices({'RX1': 'COM1'}, {}, None)
        args = SimpleNamespace(mode=None, k=None, delta=None)
        order = []
        stages = {
            'mode_setup': SimpleNamespace(configure=lambda *args: order.append('setup')),
            'mode_check': SimpleNamespace(verify=lambda *args: order.append('verify') or {}),
            'anchor_layout': SimpleNamespace(resolve=lambda *args: order.append('layout') or config.anchor_positions_m),
            'solver': SimpleNamespace(build=lambda cfg: order.append('solver') or (lambda _: [1.0, 2.0])),
            'synchronization': Mock(), 'logging': Mock(),
        }
        modules = {'serial': SimpleNamespace(), 'serial.tools': SimpleNamespace(list_ports=Mock())}
        with (patch.dict('sys.modules', modules),
              patch('host.stages.pipeline.load_stages', return_value=stages),
              patch('host.stages.pipeline.discover_anchors', side_effect=lambda *args: order.append('discover') or devices),
              patch('host.stages.pipeline.RealtimeSession') as runtime):
            runtime.return_value.run.side_effect = lambda *_: order.append('runtime')
            start_realtime(args, config, 100)
        self.assertEqual(order, ['discover', 'setup', 'verify', 'layout', 'solver', 'runtime'])
        runtime.return_value.run.assert_called_once_with(devices)
        self.assertIsNone(runtime.call_args.kwargs['performance'])

    def test_full_blink_latency_uses_first_anchor_arrival(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        tracker = Tracker(0., 0., config, lambda _: np.array([0.3, 0.4]), performance=ReportLatency())
        blink = 17
        for index, name in enumerate(tracker.roles):
            tracker.arrivals[name][blink] = 100 + index
        tracker.shift = dict.fromkeys(tracker.slaves, 0)
        tracker.measure_fix(blink, 160, 170, 200)
        timing = tracker.performance.snapshot()
        self.assertEqual(timing['checkpoints_ns']['first_fix'], 200)
        self.assertEqual(timing['durations']['positioning.solve']['mean_ns'], 30)
        self.assertEqual(timing['durations']['blink.first_receive_to_fix']['mean_ns'], 100)

    def test_realtime_publishes_performance_without_log_recording(self):
        config = replace(parse_run_config(DEFAULT_RUN_CONFIG), save_logs=False)
        args = SimpleNamespace(mode=None, quiet=True, port=0, span=None, trail=400, true_xy=None)
        performance = ReportLatency()
        started = 10**16 + 1
        performance.checkpoint('program_start', started)
        performance.checkpoint('first_report', started + 1_250_000)
        performance.checkpoint('first_fix', started + 3_500_000)
        performance.observe('positioning.solve', started, started + 800_000)
        tracker = Tracker(0., 0., config, lambda _: np.array([0.3, 0.4]))
        session = RealtimeSession(args, config, tracker, performance=performance)

        query = {'performance': ['1']}
        self.assertIsNone(session.viewer.snapshot(query=query)['performance'])
        session.save_counters()
        self.assertNotIn('performance', session.viewer.snapshot())
        data = session.viewer.snapshot(query=query)['performance']
        self.assertEqual(data['elapsed_ms'], {'first_report': 1.25, 'first_fix': 3.5})
        self.assertEqual(data['durations']['positioning.solve'],
                         {'count': 1, 'mean_ms': 0.8, 'max_ms': 0.8, 'min_ms': 0.8, 'last_ms': 0.8})

    def test_terminal_once_per_second_preserves_all_fixes_and_flushes(self):
        config = replace(parse_run_config(DEFAULT_RUN_CONFIG), save_logs=False)
        args = SimpleNamespace(mode=None, quiet=False, port=0, span=None, trail=400, true_xy=None)
        tracker = Tracker(0., 0., config, lambda _: np.array([0.3, 0.4]))
        session = RealtimeSession(args, config, tracker)
        session.logger = session.sensors = Mock()
        session.sensors.status.return_value = ({}, None, {})
        session.metrics = Mock()
        session.metrics.tick.return_value = '[PERF] summary'
        session.viewer.system_status.snapshot = Mock(return_value=dict(
            cpu_pct=20., ram_used=50, ram_total=100, cpu_temp_c=55.))
        tracker.drain_tagged = Mock(side_effect=[
            [(mac, (100., i, x, 0., 1., [0.]*3, [-72.]*4), None) for mac, x in batch]
            for i, batch in enumerate([[(2, 1.), (3, 2.)], [(2, 3.)], [], [], []])
        ])
        with (patch('host.classes.realtime_session.threading.Thread'),
              patch('host.classes.realtime_session.time.sleep', side_effect=[None]*5 + [KeyboardInterrupt]),
              patch('host.classes.realtime_session.time.monotonic', side_effect=[0., .31, .65, 1., 1.99, 2.]),
              patch.object(session.viewer, 'publish_fix') as publish, patch('builtins.print') as output):
            with self.assertRaises(KeyboardInterrupt):
                session.receive(None, {'RX1': 'COM1'})
        self.assertEqual(output.call_count, 2)
        first, second = [call.args[0] for call in output.call_args_list]
        self.assertIn('TAG 2 ( +3.000', first)
        self.assertIn('TAG 3 ( +2.000', first)
        self.assertNotIn('TAG 2 ( +1.000', first)
        self.assertNotIn('TWR', second)
        self.assertIn('CPU 20.0%  RAM 50.0%  온도 55.0°C', first)
        self.assertIn('[PERF] summary', second)
        self.assertEqual(session.metrics.tick.call_count, 2)
        session.metrics.tick.assert_called_with(emit=False)
        self.assertEqual(publish.call_count, 3)
        self.assertEqual(session.logger.record_fix.call_count, 3)
        self.assertEqual(session.logger.flush.call_count, 4)

    def test_realtime_checks_metrics_every_10_ms_and_records_at_status_interval(self):
        config = replace(parse_run_config(DEFAULT_RUN_CONFIG), save_logs=False)
        args = SimpleNamespace(mode=None, quiet=True, port=0, span=None, trail=400, true_xy=None)
        performance = ReportLatency()
        tracker = Tracker(0., 0., config, lambda _: np.array([0.3, 0.4]))
        session = RealtimeSession(args, config, tracker, performance=performance)
        session.logger = Mock()
        session.sensors = Mock()
        session.sensors.status.return_value = ({}, {}, None)
        ticks = iter(range(1, 4))

        def receive_data(seconds):
            self.assertEqual(seconds, 0.01)
            tick = next(ticks)
            session.communication.ports['RX1'].received(64, 64 * tick)
            performance.observe('report.RX1', 0, tick * 1_000)

        with (patch('host.classes.realtime_session.threading.Thread'),
              patch('host.classes.realtime_session.time.sleep', side_effect=receive_data),
              patch('host.classes.realtime_session.time.monotonic', side_effect=[10., 10.01, 10.02, 10.31]),
              patch.object(session, 'publish_fixes'),
              patch.object(session, 'print_status'),
              patch.object(session.viewer, 'publish_performance', wraps=session.viewer.publish_performance) as publish):
            with self.assertRaises(StopIteration):
                session.receive(None, {'RX1': 'COM1'})

        snapshots = [call.args[0] for call in publish.call_args_list]
        self.assertEqual([s['durations']['report.RX1']['count'] for s in snapshots], [1, 2, 3])
        self.assertEqual([s['communication']['ports']['RX1']['buffers'][0] for s in snapshots], [64, 128, 192])
        self.assertTrue(all(s['communication']['window_s'] == 5 for s in snapshots))
        session.logger.record_counters.assert_called_once()
        self.assertEqual(session.logger.record_counters.call_args.args[0]['performance'], snapshots[-1])
        session.logger.flush.assert_called_once_with()


if __name__ == '__main__':
    unittest.main()
