import base64
from dataclasses import replace
from collections import deque
from contextlib import closing, redirect_stdout
import csv
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock, patch

from host import binlog_to_csv
from host.classes import realtime_session
from host.classes.communication import CommunicationMonitor, PortMonitor
from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer, imu_window
from host.common.binlog import CIR_HEADER, read_header, read_records, sensor_fields
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.protocol import frame_sync_id
from host.common.sensors import (
    MAX_REPORT_BYTES, parse_cir_report, parse_tag_accel, parse_tag_period, serial_report_lines,
)


def tag_frame():
    """가속도를 포함한 태그 Blink 표본을 bytes로 반환한다."""
    return bytes.fromhex(
        "41 88 7F 26 00 FF FF 02 00"
        " 7E 01 02 03 04 05 10 06 07 08 09 0A"
        " A5 01 FF 9C 00 04 03 E8 00 00"
    )


def cir_line(samples):
    """samples (표본 수)에 맞는 CIR 문자열을 만든다."""
    raw = bytes(range(6)) * samples
    return f"CIR: 7F 0102030405 {samples} {base64.b64encode(raw).decode('ascii')}"


class SimulatedSerial:
    def __init__(self, stop, chunks):
        self.stop = stop
        self.chunks = deque(chunks)
        self.commands = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, _):
        if self.chunks:
            return self.chunks.popleft()
        self.stop.set()
        return b""

    def write(self, command):
        self.commands.append(command)
        return len(command)

    def close(self):
        self.closed = True


class SensorReportTests(unittest.TestCase):
    def test_shared_usb_reader_skips_empty_and_disconnected_ports(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0, span=None, trail=400, true_xy=None)
        session = realtime_session.RealtimeSession(args, config, Mock(master='RX1'))
        session.sensors = realtime_session.SensorLog()
        ports = {role: SimulatedSerial(session.stop, []) for role in ('RX1', 'RX2', 'RX3', 'TAG')}
        ports['RX1'].read = Mock(return_value=b'')
        ports['RX2'].read = Mock(side_effect=OSError('케이블 분리'))
        ports['RX3'].chunks.extend([(cir_line(1016)+'\n').encode()] * 2)
        ports['TAG'].read = Mock(return_value=b'')
        with patch.object(realtime_session, 'open_serial_port', side_effect=lambda _, key, **kw: ports[key]) as opened:
            session.read_ports(SimpleNamespace(SerialException=OSError), {k:k for k in ('RX1','RX2','RX3')}, 'TAG')
        self.assertIsNone(session.reader_error)
        self.assertTrue(all(c.kwargs['timeout']==0 for c in opened.call_args_list))
        self.assertEqual(session.sensors.cir_counts['RX3'], 2)
        self.assertTrue(all(p.closed for p in ports.values()))
        session.viewer.close()

    def test_imu_history_uses_only_last_ten_seconds_without_future_data(self):
        slow = [{'wall_s': time} for time in range(0, 51, 10)]
        history = imu_window(slow, 45)
        self.assertEqual([sample['wall_s'] for sample in history['samples']], [40])
        self.assertEqual(history['latest']['wall_s'], 40)
        dense = [{'wall_s': time} for time in range(51)]
        self.assertEqual(imu_window(dense, 45)['samples'], dense[35:46])
        for wall, since in ((45, 41), (45, 45), (20, 14), (55, 51), (60, None)):
            self.assertEqual(imu_window(deque(dense), wall, since), imu_window(dense, wall, since))

    def test_legacy_blink_and_non_tag_frame_do_not_report_acceleration(self):
        frame = tag_frame()
        self.assertEqual(parse_tag_accel(frame), (-100, 4, 1000))
        self.assertEqual(parse_tag_accel(list(frame)), (-100, 4, 1000))
        self.assertIsNone(parse_tag_accel(frame[:21] + frame[-2:]))
        self.assertIsNone(parse_tag_accel(frame[:7] + b"\x01" + frame[8:]))
        self.assertIsNone(parse_tag_accel(frame[:22] + b"\x02" + frame[23:]))
        for offset in (0, 21, 23):
            invalid = list(frame)
            invalid[offset] = 256
            self.assertIsNone(parse_tag_accel(invalid))

    def test_blink_period_extension_preserves_tag_acceleration_fields(self):
        frame = tag_frame()
        period = bytes.fromhex('A6 01 00 12 34 56 27 10')
        extended = frame[:-2] + period + frame[-2:]
        no_imu = frame[:21] + period + frame[-2:]
        self.assertEqual(parse_tag_accel(extended), (-100, 4, 1000))
        self.assertEqual(parse_tag_period(list(extended)), (0x123456, 10000))
        self.assertEqual(parse_tag_period(no_imu), (0x123456, 10000))
        self.assertIsNone(parse_tag_accel(no_imu))
        self.assertIsNone(parse_tag_period(frame))
        self.assertIsNone(parse_tag_period(b'\x00' + extended[1:]))

    def test_sync_id_extension_preserves_blink_acceleration_and_period(self):
        frame = tag_frame()
        sync_id = 0x12345610
        sync = bytes.fromhex('A7 01') + sync_id.to_bytes(4, 'big')
        period = bytes.fromhex('A6 01 00 00 00 42 03 E8')
        with_imu = frame[:-2] + sync + period + frame[-2:]
        without_imu = frame[:21] + sync + period + frame[-2:]
        for blink in (with_imu, without_imu):
            self.assertEqual(frame_sync_id(blink), sync_id)
            self.assertEqual(parse_tag_period(list(blink)), (0x42, 1000))
            wire = ','.join(f'{byte:02X}' for byte in blink)
            line = f'JS0000{{"LSTN":[{wire}],"TS40":"0x0000001234","O":0,"rsl":-60,"fsl":-65}}'
            self.assertEqual(binlog_to_csv.report_row(line, 'lstn', {})['sync_id'], sync_id)
        txts = f'TXTS: 10 0x0000001234 ID={sync_id:08X}'
        self.assertEqual(binlog_to_csv.report_row(txts, 'txts', {})['sync_id'], sync_id)
        self.assertEqual(parse_tag_accel(with_imu), (-100, 4, 1000))
        self.assertIsNone(parse_tag_accel(without_imu))
        self.assertIsNone(frame_sync_id(frame))

    def test_cir_has_exact_complex_sample_length(self):
        for count in (992, 1016):
            with self.subTest(count=count):
                line = cir_line(count)
                seq, ts, parsed_count, payload = parse_cir_report(line)
                self.assertEqual((seq, ts, parsed_count), (0x7F, 0x0102030405, count))
                self.assertEqual(base64.b64decode(payload), bytes(range(6)) * count)
                self.assertIsNone(parse_cir_report(line[:-4]))
                self.assertIsNone(parse_cir_report(line[:-1] + "."))
        self.assertIsNone(parse_cir_report("CIR: 1"))

    def test_first_path_cir_round_trips_window_and_signal_power(self):
        samples, first = 160, 750
        payload = base64.b64encode(bytes(range(6)) * samples).decode('ascii')
        report = f'CIR2: 7F 0102030405 {samples} {first-32} {first*64+16} -7450 -8125 {payload}'
        self.assertIsNotNone(parse_cir_report(report.replace(' 718 ', ' 717 ')))
        self.assertIsNone(parse_cir_report(report.replace(' 718 ', ' 751 ')))
        self.assertIsNone(parse_cir_report(report.replace(' -7450 ', ' 7450 ')))
        edge = base64.b64encode(bytes(range(6)) * 33).decode('ascii')
        self.assertIsNotNone(parse_cir_report(f'CIR2: 01 0102030405 33 983 64960 -7450 -8125 {edge}'))
        with TemporaryDirectory() as directory:
            config = parse_run_config(DEFAULT_RUN_CONFIG)
            viewer = WebViewer(config)
            with closing(Logger(directory, config, on_sensor=viewer.publish_sensor)) as log:
                self.assertTrue(log.record_cir('RX2', report))
            live = viewer.snapshot()['cir']['RX2']
            playback = LogPlayback(log.path)
            replayed = playback.snapshot(0)['cir']['RX2']
            for key, value in (('sample_start', 718), ('fp_index_q6', 48016),
                               ('rsl_cdbm', -7450), ('fsl_cdbm', -8125), ('iq48_base64', payload)):
                self.assertEqual(live[key], value)
                self.assertEqual(replayed[key], value)
            output, rows = binlog_to_csv.convert(log.path, None, {'cir'}, {'RX2'}, 0, 1)
            with output.open(encoding='utf-8', newline='') as source:
                exported = list(csv.DictReader(source))
            self.assertEqual(rows, 160)
            self.assertEqual((exported[0]['sample'], exported[-1]['sample']), ('718', '877'))
            self.assertEqual((exported[0]['first_path_sample'], exported[0]['rsl_dbm'], exported[0]['fsl_dbm']),
                             ('750.25', '-74.5', '-81.25'))

    def test_signal_levels_reach_web_replay_and_csv_without_a_cir_capture(self):
        frame = tag_frame()
        report = 'JS0000{"LSTN":[%s],"TS40":"0x0102030405","O":0,"rsl":-73.5,"fsl":-81.25}' % (
            ','.join(f'{byte:02X}' for byte in frame),
        )
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        viewer = WebViewer(config)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config, on_sensor=viewer.publish_sensor)) as log:
                realtime_session.handle_anchor_report('RX1', report, Mock(master='RX1'), log, log)
            playback = LogPlayback(log.path)
            exported, rows = binlog_to_csv.convert(log.path, None, {'lstn'}, {'RX1'}, 0, 1)
            with exported.open(encoding='utf-8', newline='') as source:
                row, = csv.DictReader(source)
            self.assertEqual(rows, 1)
            self.assertEqual((row['rsl_dbm'], row['fsl_dbm']), ('-73.5', '-81.25'))
            for state in (viewer.snapshot(), playback.snapshot(playback.duration)):
                self.assertEqual(state['cir'], {})
                power = state['signal']['RX1']
                self.assertEqual((power['rsl_dbm'], power['fsl_dbm']), (-73.5, -81.25))

    def test_wait_for_arrival_then_read_whole_chunks_and_keep_partial_lines(self):
        class BurstPort(SimulatedSerial):
            ready = False

            @property
            def in_waiting(self):
                return super().in_waiting if self.ready else 0

            def read(self, count):
                self.ready = False
                if len(self.chunks) == 1:
                    self.stop.set()
                return super().read(count)

        stop = Event()
        chunks = [b'CIR: 1\r\nSY', b'NCM: 1\r\n']
        port = BurstPort(stop, chunks)
        monitor = PortMonitor()
        timeout = True

        def wait():
            nonlocal timeout
            port.ready = not timeout
            timeout = False
            return port.ready

        with patch('host.common.sensors.packet_waiter', return_value=wait), \
             patch.object(port, 'read', wraps=port.read) as read:
            self.assertEqual(list(serial_report_lines(port, stop, monitor=monitor)), ['CIR: 1', 'SYNCM: 1'])
        self.assertEqual([call.args[0] for call in read.call_args_list], list(map(len, chunks)))
        self.assertEqual(monitor.sample()[0][0], sum(map(len, chunks)))
        stages, _ = monitor.take_timing(time.monotonic_ns())
        self.assertEqual(stages['read'][0], len(chunks))
        self.assertEqual(stages['dispatch'][0], len(chunks))
        self.assertEqual(stages['interval'][0], len(chunks)-1)

    @unittest.skipUnless(sys.platform == 'win32', 'Windows 시리얼 이벤트 전용')
    def test_windows_wait_cancels_timeout_and_reaps_pending_operation(self):
        from host.common.serial import packet_waiter
        from serial import win32

        class Port:
            __module__ = 'serial.serialwin32'
            timeout = .2
            _port_handle = 40
            _overlapped_read = SimpleNamespace(hEvent=41)

        with patch.multiple(win32, SetCommMask=Mock(return_value=True), ResetEvent=Mock(return_value=True),
                            WaitCommEvent=Mock(side_effect=[False, True]),
                            GetLastError=Mock(side_effect=[win32.ERROR_IO_PENDING, win32.ERROR_OPERATION_ABORTED]),
                            WaitForSingleObject=Mock(return_value=258), CancelIoEx=Mock(return_value=True),
                            GetOverlappedResult=Mock(return_value=False)):
            wait = packet_waiter(Port())
            self.assertFalse(wait())
            self.assertTrue(wait())
            win32.WaitForSingleObject.assert_called_once_with(41, 200)
            win32.CancelIoEx.assert_called_once()
            win32.GetOverlappedResult.assert_called_once()
            win32.SetCommMask.return_value = False
            self.assertIsNone(packet_waiter(Port()))

    def test_posix_wait_returns_on_timeout_and_data(self):
        from host.common.serial import packet_waiter

        class Port:
            __module__ = 'serial.serialposix'
            timeout = .2

        port = Port()
        wait = packet_waiter(port)
        with patch('select.select', side_effect=[([], [], []), ([port], [], [])]) as poll:
            self.assertFalse(wait())
            self.assertTrue(wait())
            poll.assert_called_with([port], [], [], .2)
        self.assertIsNone(packet_waiter(SimulatedSerial(Event(), [])))

    def test_chunk_reader_recovers_from_oversize_report(self):
        stop = Event()
        line = (cir_line(1016) + "\r\n").encode()
        connection = SimulatedSerial(stop, [b"x" * MAX_REPORT_BYTES, b"overflow\n" + line[:63], line[63:]])
        self.assertEqual(list(serial_report_lines(connection, stop)), [line.decode().strip()])

    def test_runtime_j20_counts_raw_bytes_and_received_report_types(self):
        stop = Event()
        frame = ",".join(f"{byte:02X}" for byte in tag_frame())
        blink = f'JS0000{{"LSTN":[{frame}],"TS40":"0x0102030405","O":0,"rsl":-75.0,"fsl":-76.0}}\r\n'
        payload = (blink + cir_line(1016) + "\r\n").encode()
        connection = SimulatedSerial(stop, [payload[:30], payload[30:]])
        monitor = PortMonitor()
        tracker = Mock(master="RX1")
        viewer = WebViewer(parse_run_config(DEFAULT_RUN_CONFIG))
        sensors = realtime_session.SensorLog(on_sensor=viewer.publish_sensor)
        with patch.object(realtime_session, "open_serial_port", return_value=connection), redirect_stdout(io.StringIO()):
            realtime_session.reader(SimpleNamespace(SerialException=OSError), "COM2", "RX2",
                                    tracker, stop, sensors, monitor=monitor)
        counts, buffers = monitor.sample()
        self.assertEqual(counts[:2], (len(payload), len(b"PERF 0\rCIR 0\r")))
        self.assertEqual(counts[2:], (1, 1, 1))
        self.assertEqual(buffers, (0, len(payload) - 30, 0, 30))

    def test_rolling_traffic_peaks_use_pi_aggregate(self):
        monitor = CommunicationMonitor(("RX1", "RX2"), started_ns=0)
        first = monitor.ports["RX1"]
        second = monitor.ports["RX2"]
        first.received(10_000, 1024)
        first.cir_report()
        first.blink_report(True)
        self.assertNotIn("pi", monitor.snapshot(now_ns=4_000_000_000))
        initial = monitor.snapshot(now_ns=5_000_000_000)
        self.assertEqual(initial["ports"]["RX1"]["reports"], (0.2, 0.2, 0.2))
        self.assertEqual(initial["pi"]["rx"], (2., 2., 2.))
        second.received(10_000, 512)
        latest = monitor.snapshot(now_ns=10_000_000_000)
        self.assertEqual(latest["pi"]["rx"], (2., 2., 2.))
        self.assertEqual(latest["ports"]["RX1"]["rx"], (0., 0., 2.))
        self.assertEqual(latest["ports"]["RX2"]["rx"], (2., 0., 2.))

    def test_live_viewer_and_sensor_log_receive_the_same_signed_cir_from_each_anchor(self):
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        roles = (config.master, *config.slaves)
        viewer = WebViewer(config)
        raw = b"".join(value.to_bytes(3, "little", signed=True) for value in (-3, 4, 5, -12))
        payload = base64.b64encode(raw * 496).decode("ascii")
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config, on_sensor=viewer.publish_sensor)) as log:
                for seq, anchor in enumerate(roles):
                    log.record_cir(anchor, f"CIR: {seq:02X} 0102030405 992 {payload}")
            with log.path.open("rb") as stream:
                read_header(stream)
                rows = [sensor_fields(record) for _, record in read_records(stream)]

        live = viewer.snapshot()["cir"]
        self.assertEqual(len(rows), 4)
        self.assertEqual(set(live), set(roles))
        for row in rows:
            record = live[row["anchor"]]
            self.assertEqual(record["wall_s"], row["wall_s"])
            self.assertEqual(record["blink_seq"], row["blink_seq"])
            self.assertEqual(record["iq48_base64"], row["iq48_base64"])
            self.assertEqual(base64.b64decode(record["iq48_base64"]), raw * 496)

    def test_realtime_passes_all_anchor_reports_to_tracker_and_sensor_log(self):
        trackers = {name: Mock(master="RX1") for name in ("RX1", "RX2", "RX3", "RX4")}
        serial_api = SimpleNamespace(SerialException=OSError)
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        viewer = WebViewer(config)
        expected_reports = []
        expected_axes = {}
        expected_local_axes = {}
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, config, on_sensor=viewer.publish_sensor, metadata={'imu_by_anchor': True})) as log:
                for i, (anchor, tr) in enumerate(trackers.items()):
                    ts = 0x0102030405 + i
                    frame = bytearray(tag_frame())
                    frame[23:25] = (-100 + i).to_bytes(2, 'big', signed=True)
                    expected_axes[anchor] = [-100 + i, 4, 1000]
                    report = 'JS0000{"LSTN":[%s],"TS40":"0x%010X","O":0,"rsl":-75.0,"fsl":-76.0}' % (
                        ",".join(f"{value:02X}" for value in frame), ts,
                    )
                    expected_reports.extend(((anchor, 'CIR: 1'), (anchor, 'CIRWIN: 32 128'), (anchor, report)))
                    expected_local_axes[anchor] = [200 + 4 * i, -24, 960]
                    axes = " ".join(map(str, expected_local_axes[anchor]))
                    local = f"ANCHORIMU: 7F {ts:010X} {axes}"
                    stream = f"{report}\r\n{local}\r\n{cir_line(1016)}\r\n".encode()
                    stop = Event()
                    responses = [b'PERF: 0 PM2\r\n', b'CIR: 1\r\n', b'CIRWIN: 32 128\r\n']
                    connection = SimulatedSerial(stop, responses + [stream[n:n + 251] for n in range(0, len(stream), 251)])
                    with (patch.object(realtime_session, "open_serial_port", return_value=connection),
                          redirect_stdout(io.StringIO())):
                        realtime_session.reader(serial_api, anchor, anchor, tr, stop, log, log)
                    tr.on_lstn.assert_called_once_with(name=anchor, raw=ts, lstn=list(frame), rsl=-75.0, fsl=-76.0)
                    self.assertEqual(connection.commands, [b"PERF 0\r", b"CIR 1\r", b"CIRWIN\r", b"STAT\r", b"CIR 0\r"])
                    self.assertTrue(connection.closed)
                counts, accel, latest = log.status()
            with log.path.open("rb") as source:
                read_header(source)
                records = [record for _, record in read_records(source)]
            playback = LogPlayback(log.path)
            replayed = playback.snapshot(playback.duration, include_anchor_imu=True)['imu_by_anchor']
            local_replay = playback.snapshot(playback.duration, include_local_imu=True)
            output, size = binlog_to_csv.convert(log.path, None, {'imu'}, {'RX2', 'RX4'}, 0, playback.duration + 1)
            with output.open(encoding='utf-8', newline='') as source:
                exported = list(csv.DictReader(source))
            output, local_size = binlog_to_csv.convert(
                log.path, Path(directory, 'local.csv'), {'anchor_imu'}, {'RX2', 'RX4'}, 0, playback.duration + 1,
            )
            with output.open(encoding='utf-8', newline='') as source:
                local_export = list(csv.DictReader(source))

        self.assertEqual(counts, dict.fromkeys(trackers, 1))
        self.assertEqual(set(latest), set(trackers))
        self.assertEqual(accel[2], tuple(expected_axes['RX1']))
        self.assertEqual([(row.anchor, row.payload.decode()) for row in records if row.kind == 'report'], expected_reports)
        cir = [row for row in records if row.kind == 'cir']
        self.assertEqual([row.anchor for row in cir], list(trackers))
        self.assertTrue(all(row.payload[CIR_HEADER.size:] == bytes(range(6)) * 1016 for row in cir))
        imu = [sensor_fields(row) for row in records if row.kind == 'imu']
        self.assertEqual(len(imu), len(expected_axes))
        self.assertEqual({row['anchor']: row['xyz_mg'] for row in imu}, expected_axes)
        live = viewer.snapshot(query={'imu': ['anchors']})['imu_by_anchor']
        self.assertEqual({name: data['latest']['xyz_mg'] for name, data in live.items()}, expected_axes)
        self.assertEqual({name: data['latest']['xyz_mg'] for name, data in replayed.items()}, expected_axes)
        self.assertEqual(size, 2)
        self.assertEqual([(row['anchor'], int(row['ax_mg'])) for row in exported], [('RX2', -99), ('RX4', -97)])
        local = [sensor_fields(row) for row in records if row.kind == 'anchor_imu']
        self.assertEqual({row['anchor']: row['xyz_mg'] for row in local}, expected_local_axes)
        self.assertTrue(all('tag_mac' not in row for row in local))
        for state in (viewer.snapshot(query={'imu': ['local']}), local_replay):
            self.assertEqual(state['latest_imu']['xyz_mg'], expected_axes['RX1'])
            self.assertEqual({name: data['latest']['xyz_mg'] for name, data in state['anchor_imu'].items()},
                             expected_local_axes)
        self.assertEqual(local_size, 2)
        self.assertEqual([(row['kind'], row['anchor'], int(row['ax_mg'])) for row in local_export],
                         [('anchor_imu', 'RX2', 204), ('anchor_imu', 'RX4', 212)])

    def test_realtime_without_log_files_keeps_coordinates_and_sensors_on_web(self):
        config = replace(parse_run_config(DEFAULT_RUN_CONFIG), save_logs=False)
        roles = (config.master, *config.slaves)
        args = SimpleNamespace(mode=None, quiet=True, port=0, span=None, trail=400, true_xy=None)
        tracker = Mock(master=config.master, roles=roles, slaves=config.slaves,
                       tag_k=config.tag_k_m, delta=config.ant_delay_m)
        fix = (100.0, 1, 1.0, 2.0, 3.0, [0.0] * 3, [-75.0] * 4)
        fixes = deque([[(fix, [4.0, 4.5, 4.8, 4.2])]])
        tracker.drain.side_effect = lambda *, with_comparison: fixes.popleft() if fixes else []
        session = realtime_session.RealtimeSession(args, config, tracker, comparison_estimator=lambda _: (2.0, 3.0))
        frame = ",".join(f"{byte:02X}" for byte in tag_frame())
        stream = (f'JS0000{{"LSTN":[{frame}],"TS40":"0x0102030405","O":0,"rsl":-75.0,"fsl":-76.0}}\r\n'
                  + cir_line(1016) + "\r\n").encode()
        port = SimulatedSerial(session.stop, [
            b'PERF: 0 PM2\r\n', b'CIR: 1\r\n', b'CIRWIN: 32 128\r\n',
            b'IMURATE: 400\r\n', stream,
        ])
        modules = {"serial": SimpleNamespace(SerialException=OSError), "serial.tools": SimpleNamespace(list_ports=None)}
        with TemporaryDirectory() as directory:
            destination = Path(directory) / "uwb_logs"
            with (patch.dict(sys.modules, modules), patch.object(realtime_session, "LOG_DIR", destination),
                  patch.object(session, "find_anchors", return_value=({config.master: "COM9"}, {}, None)),
                  patch.object(realtime_session, "open_serial_port", return_value=port), redirect_stdout(io.StringIO())):
                with self.assertRaisesRegex(RuntimeError, "수신 중인 J20"):
                    session.run()
            self.assertFalse(destination.exists())

        live = session.viewer.snapshot()
        self.assertEqual(live["pts"], [(100.0, 1.0, 2.0, 3.0, -75.0)])
        self.assertNotIn("comparison", live)
        comparison = session.viewer.snapshot(query={"compare": ["1"]})
        self.assertEqual(comparison["comparison"], [(100.0, 2.0, 3.0, 4.0, -75.0)])
        self.assertEqual(live["cir"][config.master]["blink_seq"], 0x7F)
        self.assertEqual(live["latest_imu"]["xyz_mg"], [-100, 4, 1000])
        self.assertEqual(port.commands[:4], [b"PERF 0\r", b"CIR 1\r", b"CIRWIN\r", b"IMURATE 400\r"])
        self.assertRegex(port.commands[4], rb"^SCHED [1-9]\d{0,4} 20 400 2:2000\r$")
        self.assertEqual(port.commands[5:], [b"CIR 0\r"])

    def test_reader_records_read_only_status_and_radio_counters_with_position_reports(self):
        cfg = parse_run_config(DEFAULT_RUN_CONFIG)
        tr = Mock(master='RX1')
        stop = Event()
        status = b'{"Info":{\r\n"Device":"DWM3001CDK","Current App":"LISTENER",\r\n"Version":"1.1.0","Sync Master":true}}'
        counters = b'{"RX Events":{\r\n"CRCG":51,"CRCB":7}}'
        tx = b'TXTS: 1A 0x0000001234\r\n'
        length_prefixed = b'JS%04X' % len(status)
        lines = status.split(b'\r\n', 1)
        chunks = [b'PERF: 0 PM2\r\n', b'CIR: 1\r\n', b'CIRWIN: 32 128\r\n',
                  length_prefixed + lines[0] + b'\r\n' + tx + lines[1] + b'\r\n',
                  b'JS%04X' % len(counters) + counters + b'\r\n']
        port = SimulatedSerial(stop, chunks)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, cfg)) as log, (
                patch.object(realtime_session, "open_serial_port", return_value=port)
            ), redirect_stdout(io.StringIO()):
                realtime_session.reader(SimpleNamespace(SerialException=OSError), "COM4", "RX1", tr, stop, log, log)
            with log.path.open('rb') as stream:
                read_header(stream)
                device = [json.loads(entry.payload) for _, entry in read_records(stream, kinds={'device'})
                          if entry.kind == 'device']
        self.assertEqual(port.commands, [b'PERF 0\r', b'CIR 1\r', b'CIRWIN\r', b'STAT\r', b'LSTAT\r', b'CIR 0\r'])
        tr.on_txts.assert_called_once_with(0x1A, 0x1234)
        self.assertEqual(device[0]['Info']['Version'], '1.1.0')
        self.assertEqual(device[1]['RX Events'], {'CRCG': 51, 'CRCB': 7})
