"""호스트에서만 수행하는 J20 구간 계측과 저장 검증."""

from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from host.classes import realtime_session as runtime
from host.classes.communication import CommunicationMonitor, communication_record
from host.classes.tracker import Tracker
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.stages.defaults import ReportLatency


class ReceiveTimingTests(unittest.TestCase):
    def test_read_gaps_cross_windows_and_idle_does_not_repeat_counts(self):
        m = CommunicationMonitor(['RX1'], started_ns=0)
        port = m.ports['RX1']
        port.received(0, 0, 0, 50)
        port.received(4095, 4095, 500_000_000, 501_000_000)
        port.received(64, 64, 900_000_000, 903_000_000)
        self.assertNotIn('timing', m.snapshot(now_ns=999_000_000))
        first = m.snapshot(now_ns=1_000_000_000)['timing']
        self.assertEqual(first['stages']['RX1']['read'], (2, 2000., 3000.))
        self.assertEqual(first['stages']['RX1']['interval'], (1, 400000., 400000.))
        self.assertEqual(first['buffers']['RX1'], (64, 1, 97.))
        idle = m.snapshot(now_ns=2_000_000_000)['timing']
        self.assertEqual(idle['stages']['RX1'], {})
        self.assertEqual(idle['buffers']['RX1'], (64, 0, 1097.))
        port.received(50, 50, 2_100_000_000, 2_100_001_000)
        after = m.snapshot(now_ns=3_000_000_000)['timing']
        self.assertEqual(after['stages']['RX1']['interval'][1], 1200000.)
        self.assertEqual(first['stages']['RX1']['read'][0], 2)

    def test_recent_costs_are_not_lifetime_averages(self):
        m = CommunicationMonitor(['RX1'], started_ns=0)
        perf = ReportLatency()
        for i, cost in enumerate((1000, 9000), 1):
            perf.observe('synchronization.match', 0, cost)
            m.ports['RX1'].observe('lock_wait', 0, cost)
            result = m.snapshot(now_ns=i*10**9, durations=perf.snapshot()['durations'])
            frame = communication_record(json.loads(json.dumps(result)))['timing']
            self.assertEqual(frame['stages']['host']['synchronization.match'], [1, cost/1000, None])
            self.assertEqual(frame['stages']['RX1']['lock_wait'], [1, cost/1000, cost/1000])
        self.assertNotIn('timing', communication_record({'ports': {}}))
        result['timing']['stages']['RX1']['read'] = (2, float('nan'), 8)
        self.assertNotIn('read', communication_record(result)['timing']['stages']['RX1'])

    def test_sensor_lock_timing_on_early_return(self):
        mon = CommunicationMonitor(['RX1'], started_ns=0)
        with redirect_stdout(io.StringIO()), patch.object(runtime.time, 'monotonic_ns', side_effect=[10, 5010, 9010]):
            runtime.handle_anchor_report('RX1', 'CIR: 1', None, runtime.SensorLog(), monitor=mon.ports['RX1'])
        row = mon.snapshot(now_ns=10**9)['timing']['stages']['RX1']
        self.assertEqual(row['lock_wait'], (1, 5., 5.))
        self.assertEqual(row['lock_hold'], (1, 4., 4.))

    def test_host_log_without_firmware_or_raw_recording(self):
        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, save_logs=False, save_performance_logs=True,
                                   uwb_performance_monitor=False, neural_networks=[]))
        perf = ReportLatency()
        tr = Tracker(0., 0., cfg, lambda _: (0., 0.), performance=perf)
        args = SimpleNamespace(mode=None, quiet=True, port=0, span=None, trail=80, true_xy=None)
        session = runtime.RealtimeSession(args, cfg, tr, performance=perf)
        devices = SimpleNamespace(anchors={'RX1': 'dummy'}, registered={}, tag=None)

        def run(serial, ports, tag):
            session.communication = CommunicationMonitor(ports, started_ns=0)
            tr.psync['RX2'].append((123, 500))
            tr.sync_peak = 8
            with patch.object(runtime.time, 'monotonic_ns', return_value=10**9):
                session.publish_performance()
                session.publish_performance()
            self.assertEqual(tr.sync_peak, 0)
            self.assertIn('RX1 0회', session.communication.summary())
            self.assertIsNone(session.metrics)

        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), \
                patch.object(runtime, 'LOG_DIR', Path(tmp)/'logs'), patch.object(session.viewer, 'start'), \
                patch.object(session, 'receive', side_effect=run), patch.object(session, 'finish'):
            session.run(devices)
            path, = Path(tmp).glob('performance/*/j20_timing.csv')
            with path.open(encoding='utf8') as stream:
                row, = csv.DictReader(stream)
            self.assertEqual((row['source'], row['stage'], row['count']), ('RX1', 'read', '0'))
            self.assertEqual((row['sync_pending'], row['sync_peak']), ('1', '8'))
            self.assertFalse((Path(tmp)/'logs').exists())
