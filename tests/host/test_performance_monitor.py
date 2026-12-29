"""PM1 가상 J20 스트림과 성능 원본·종료 보고서 회귀 시험."""

from binascii import crc_hqx
from collections import deque
from contextlib import closing, redirect_stderr, redirect_stdout
import csv
from dataclasses import replace
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from host.classes import realtime_session as runtime
from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.classes.performance_monitor import (
    FIELDS, HEADER, HOST, MAGIC, NA, SAMPLE, MonitorCommand, PerformanceMonitor, decode_batch, export_metrics,
)
from host.common.binlog import MAGIC as BINLOG_MAGIC, SIZE, read_header, write_header
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.sensors import SensorLog, serial_report_lines


def record(**params):
    fields = dict(id=1, start_us=125, seq=10, flags=1, queue_fail=0, drops=0, rx_overflow=0,
                  ready_us=518, queued_us=740, done_us=998, cir_samples=160)
    fields.update(params)
    return SAMPLE.pack(*(fields.get(name, NA) for name in FIELDS))


def encode(*samples):
    data = b''.join(samples)
    data += crc_hqx(data, 0xffff).to_bytes(2, 'little')
    return b'\x00PM2' + data.replace(b'}', b'}]').replace(b'\n', b'}*')


class Port:
    def __init__(self, stop, *chunks):
        self.stop = stop
        self.chunks = deque(chunks)
        self.commands = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size):
        if not self.chunks:
            self.stop.set()
            return b''
        return self.chunks.popleft()

    def write(self, cmd):
        self.commands.append(cmd)
        return len(cmd)

    def close(self):
        self.closed = True


class PerformanceTests(unittest.TestCase):
    def test_monitor_flags_and_legacy_binlog(self):
        old = DEFAULT_RUN_CONFIG.copy()
        del old['host_performance_monitor'], old['uwb_performance_monitor'], old['save_performance_logs']
        self.assertEqual(parse_run_config(old), parse_run_config(DEFAULT_RUN_CONFIG))
        old.update(analyze_performance=False, performance_monitor=True)
        raw = json.dumps(old).encode()
        cfg = read_header(io.BytesIO(BINLOG_MAGIC + SIZE.pack(len(raw)) + raw))
        self.assertFalse(cfg.host_performance_monitor)
        self.assertTrue(cfg.uwb_performance_monitor)
        self.assertFalse(cfg.save_performance_logs)
        stream = io.BytesIO()
        write_header(stream, cfg)
        self.assertIn(b'"host_performance_monitor": false', stream.getvalue())
        self.assertIn(b'"uwb_performance_monitor": true', stream.getvalue())
        self.assertNotIn(b'"analyze_performance"', stream.getvalue())
        self.assertNotIn(b'"performance_monitor"', stream.getvalue())
        for host in (False, True):
            for uwb in (False, True):
                config = dict(old, host_performance_monitor=host, uwb_performance_monitor=uwb, save_logs=False)
                current = parse_run_config(config)
                self.assertIs(current.host_performance_monitor, host)
                self.assertIs(current.uwb_performance_monitor, uwb)
        for key in ('host_performance_monitor', 'uwb_performance_monitor', 'analyze_performance',
                    'performance_monitor', 'save_performance_logs'):
            for invalid in (1, 'false', None):
                with self.assertRaises(ValueError):
                    parse_run_config({**old, key: invalid})

    def test_crc_escape_length_and_mixed_fragmented_input(self):
        packet = encode(record(), record(seq=125), record(seq=255))
        self.assertEqual(decode_batch(packet), record() + record(seq=125) + record(seq=255))
        for line in (packet[:-1], packet + b'}', encode(), encode(*[record()]*4), packet[:6]+b'\x09'+packet[7:]):
            with self.assertRaises(ValueError):
                decode_batch(line)
        stop = Event()
        stream = b'TXTS: 01 0x0000000000\r\n\n' + packet + b'\nCIR: 1\r\n'
        port = Port(stop, *(bytes([v]) for v in stream))
        sink = Mock()
        self.assertEqual(list(serial_report_lines(port, stop, metrics=sink, role='RX2')),
                         ['TXTS: 01 0x0000000000', 'CIR: 1'])
        sink.batch.assert_called_once_with('RX2', packet)

    def test_numbered_tag_ports_send_only_tag_commands_and_keep_separate_counters(self):
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, save_logs=False, uwb_performance_monitor=True))
        args = SimpleNamespace(mode=None, quiet=True, port=0, span=None, trail=80, true_xy=None)
        session = runtime.RealtimeSession(args, config, Mock(master='RX1', roles=('RX1',)))
        session.sensors = SensorLog()
        session.metrics = sink = PerformanceMonitor()
        ports = {'RX1': Port(session.stop, b'PERF: 1 PM2\n', b'')}
        for i in (1, 2):
            ports[f'TAG{i}'] = Port(session.stop, b'PERF: 1 PM2\n',
                f'TAGID: {i+1}\n'.encode() + encode(record(flags=16 | (256 if i == 2 else 0))) + b'\n')
        with patch.object(runtime, 'open_serial_port', side_effect=lambda _, key, **kw: ports[key]):
            session.read_ports(SimpleNamespace(SerialException=OSError), {'RX1':'RX1'}, {'TAG1':'TAG1','TAG2':'TAG2'})
        self.assertIsNone(session.reader_error)
        for name in ('TAG1', 'TAG2'):
            self.assertEqual(ports[name].commands, [b'PERF 1\r', b'TAGID\r', b'PERF 0\r'])
            self.assertTrue(ports[name].closed)
            self.assertEqual(sink.acks[name], 'enabled')
        sink.tick(emit=False)
        from host.classes.web_viewer import performance_record
        modules = performance_record(session.publish_performance())['modules']
        self.assertEqual(modules['TAG1']['tx_failed'], 0)
        self.assertEqual(modules['TAG2']['tx_failed'], 1)
        session.viewer.close()

    def test_numbered_tags_keep_distinct_performance_log_names(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            with closing(PerformanceMonitor(tmp, {}, {'devices': {'TAG1': {}, 'TAG10': {}}})) as sink:
                for name in ['TAG1', 'TAG10']:
                    sink.batch(name, encode(record(flags=16)))
                    sink.value('read', 3, name)
            for filename in ('anchor_metrics.csv', 'host_metrics.csv'):
                with (sink.path/filename).open(encoding='utf8') as stream:
                    self.assertEqual({row['role'] for row in csv.DictReader(stream)}, {'TAG1', 'TAG10'})

    def test_ack_timeout_and_shutdown(self):
        send = Mock(return_value=True)
        sink = SimpleNamespace(acks={})
        with redirect_stderr(io.StringIO()), MonitorCommand('TAG', send, sink) as ack:
            ack.deadline = -1
            ack.check()
            self.assertEqual(sink.acks['TAG'], 'unconfirmed')
            ack.observe('PERF: 0 PM1')
            self.assertEqual(sink.acks['TAG'], 'rejected')
        self.assertEqual([c.args[0] for c in send.call_args_list], [b'PERF 1\r', b'PERF 0\r'])

    def test_reader_logs_without_binlog_and_does_not_pass_metrics_to_tracker(self):
        stop = Event()
        frame = '41,88,0A,26,00,FF,FF,02,00,01,02'
        lstn = f'JS0000{{"LSTN":[{frame}],"TS40":"0x0102030405","O":0,"rsl":-75.0,"fsl":-76.0}}\r\n'
        port = Port(stop, b'PERF 1\rPERF: 1 PM1\r\n\n' + encode(record()) + b'\n' + lstn.encode(),
                    b'CIR: 1\r\n', b'CIRWIN: 32 128\r\n')
        tracker = Mock(master='RX1')
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            sink = PerformanceMonitor(tmp, {}, {})
            with patch.object(runtime, 'open_serial_port', return_value=port):
                runtime.reader(SimpleNamespace(SerialException=OSError), 'COM1', 'RX1', tracker, stop,
                               SensorLog(), metrics=sink)
            sink.close()
            self.assertTrue(port.closed)
            self.assertEqual(port.commands, [b'PERF 1\r', b'CIR 1\r', b'CIRWIN\r', b'STAT\r', b'CIR 0\r', b'PERF 0\r'])
            self.assertEqual(sink.acks, {'RX1': 'enabled'})
            tracker.on_lstn.assert_called_once()
            self.assertEqual(sink.stats['RX1']['blinks'], 1)
            self.assertEqual((sink.path/'firmware_metrics.bin').read_bytes()[HEADER.size:], record())
            self.assertGreaterEqual((sink.path/'host_metrics.bin').stat().st_size, HOST.size)

    def test_tag_deadline_misses_and_radio_rejections(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            sink = PerformanceMonitor(tmp, {}, {})
            sink.batch('TAG', encode(record(flags=16 | 256 | 512), record(id=2, flags=16 | 256 | 1024),
                                     record(id=3, flags=16)))
            status = sink.tick(emit=False)
            sink.close()
            report = (sink.path/'report.md').read_text(encoding='utf8')
            for field in ('송신 실패 2', '시각 경과 1', '예약 거절 1'):
                self.assertIn(field, status)
                self.assertIn(field, report)

    def test_statistics_missing_values_drop_counts_and_recovery(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as output:
            sink = PerformanceMonitor(tmp, {}, {})
            sink.batch('RX2', encode(record(), record(id=2, ready_us=NA, queued_us=1, queue_fail=1, drops=2)))
            sink.batch('RX2', encode(record())[:-2])
            for seq in (255, 0, 2):
                sink.blink('RX2', seq)
            sink.value('solve_us', 12.5, seq=1)
            sink.last_tick -= 1.5
            sink.tick()
            sink.close()
            self.assertIn('[PERF]', output.getvalue())
            self.assertEqual({f.name for f in sink.path.iterdir()},
                             {'config.json', 'firmware_metrics.bin', 'host_metrics.bin', 'anchor_metrics.csv',
                              'host_metrics.csv', 'summary.csv', 'report.md'})
            counts = json.loads((sink.path/'config.json').read_text(encoding='utf8'))['counts']['RX2']
            self.assertEqual((counts['seq_gaps'], counts['bad_frames'], counts['drops']), (1, 1, 2))
            with (sink.path/'summary.csv').open(encoding='utf8') as f:
                rows = {r['metric']: r for r in csv.DictReader(f)}
            self.assertEqual(rows['ready_us']['count'], '1')
            self.assertEqual(float(rows['queued_us']['p99.9']), 740)
            self.assertEqual(float(rows['solve_us']['mean']), 12.5)
            with (sink.path/'firmware_metrics.bin').open('ab') as out:
                out.write(b'abc')
            export_metrics(sink.path)
            self.assertIn('3바이트', (sink.path/'report.md').read_text(encoding='utf8'))

    def test_module_summary_replay_preserves_older_host_only_records(self):
        cfg = parse_run_config(DEFAULT_RUN_CONFIG)
        host = {'checkpoints_ns': {'program_start': 0, 'first_report': 1000000}}
        modules = {'RX1': {'records': 8, 'queued_us': [400, 520]}}
        with TemporaryDirectory() as tmp:
            with closing(Logger(tmp, cfg)) as log, patch('host.classes.logger.time.time', side_effect=[10, 11]):
                log.record_counters({'performance': host})
                log.record_counters({'performance': dict(host, modules=modules)})
            viewer = WebViewer(cfg, playback=LogPlayback(log.path))
            query = {'performance': ['1']}
            old = viewer.snapshot(0, query=query)['performance']
            self.assertNotIn('modules', old)
            self.assertEqual(old['elapsed_ms'], {'first_report': 1})
            self.assertEqual(viewer.snapshot(1, query=query)['performance']['modules'], modules)

    def test_module_summary_without_host_timing(self):
        cfg = replace(parse_run_config(DEFAULT_RUN_CONFIG), save_logs=False, uwb_performance_monitor=True,
                      host_performance_monitor=False)
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0, span=None, trail=80, true_xy=None)
        session = runtime.RealtimeSession(args, cfg, SimpleNamespace(lock=Lock(), stat={}))
        session.sensors = SensorLog()
        with closing(PerformanceMonitor()) as sink:
            session.metrics = sink
            sink.device_info('RX1', {'Build': 'test'})
            sink.value('solve_us', 123)
            sink.received('RX1', 64, 0)
            sink.batch('RX1', encode(record(cir_us=321), record(id=2, queue_fail=1, queued_us=1, done_us=2)))
            sink.batch('TAG', encode(record(flags=16 | 256 | 512)))
            summary = sink.tick(emit=False)
            self.assertIn('[PERF]', summary)
            self.assertIn('queued 740/740', summary)
            self.assertEqual(sink.stats['RX1']['usb_bytes'], 64)
            session.logger = Mock()
            session.save_counters()
            logged = session.logger.record_counters.call_args.args[0]['performance']
            query = {'performance': ['1']}
            current = session.viewer.snapshot(query=query)['performance']
            self.assertNotIn('performance', session.viewer.snapshot())
            self.assertNotIn('communication', current)
            self.assertEqual(current['modules'], logged['modules'])
            anchor = current['modules']['RX1']
            self.assertEqual(anchor['queued_us'], [740, 740])
            self.assertEqual(anchor['done_us'], [998, 998])
            self.assertEqual(anchor['cir_us'], [321, 321])
            self.assertEqual(anchor['queue_fail'], 1)
            self.assertEqual(current['modules']['TAG']['tx_late'], 1)
            sink.tick(emit=False)
            session.publish_performance()
            self.assertNotIn('queued_us', session.viewer.snapshot(query=query)['performance']['modules']['RX1'])
            self.assertEqual(logged['modules']['RX1']['queued_us'], [740, 740])

    def test_realtime_session_monitor_with_web_and_logging_disabled(self):
        for monitor, save in ((True, False), (True, True), (False, True)):
            with self.subTest(monitor=monitor, save=save):
                self.check_session_files(monitor, save)

    def check_session_files(self, monitor, save):
        cfg = parse_run_config(dict(DEFAULT_RUN_CONFIG, save_logs=False, uwb_performance_monitor=monitor,
                                    save_performance_logs=save, host_performance_monitor=False))
        tracker = Mock(master='RX1', roles=('RX1',), slaves=(), tag_k=cfg.tag_k_m, delta=cfg.ant_delay_m)
        tracker.drain.return_value = []
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0, span=None, trail=80, true_xy=None)
        session = runtime.RealtimeSession(args, cfg, tracker)
        session.viewer = Mock(port=0)
        port = Port(session.stop, b'PERF: 1 PM1\r\n' + encode(record()) + b'\n')
        devices = SimpleNamespace(anchors={'RX1': 'COM1'}, registered={}, tags={})
        modules = {"serial": SimpleNamespace(SerialException=OSError), "serial.tools": SimpleNamespace(list_ports=None)}
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), patch.dict(sys.modules, modules), \
                patch.object(runtime, 'LOG_DIR', Path(tmp)/'logs'), \
                patch.object(runtime, 'host_metadata', return_value={}), \
                patch.object(runtime, 'open_serial_port', return_value=port):
            with self.assertRaisesRegex(RuntimeError, '수신 중인 J20'):
                session.run(devices)
            self.assertFalse((Path(tmp)/'logs').exists())
            self.assertEqual((Path(tmp)/'performance').exists(), monitor and save)
            if monitor:
                self.assertEqual(session.metrics.stats['RX1']['records'], 1)
                self.assertIn(b'PERF 1\r', port.commands)
                if save:
                    self.assertTrue((session.metrics.path/'report.md').is_file())
                else:
                    self.assertIsNone(session.metrics.path)
            else:
                self.assertIsNone(session.metrics)
                self.assertNotIn(b'PERF 1\r', port.commands)
