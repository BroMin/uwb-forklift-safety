from collections import deque
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import ntpath
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch

import numpy as np

from host import realtime, view_log
from host.analysis import replay, twr_test
from host.classes import realtime_session
from host.classes.tracker import Tracker
from host.common import serial as serial_ports
from host.common.binlog import read_log_header
from host.common.config import DEFAULT_RUN_CONFIG, load_run_config, load_startup_config
from host.common.constants import CNT_M, U, WRAP
from host.common.positioning import make_xy_solver
from host.common.protocol import process_position_report, sync_key
from host.stages.defaults import StatModeCheck, WindowSynchronizer


def run_config(**overrides):
    """overrides에 지정한 값만 바꾼 run.config JSON 시험 입력을 만든다."""
    data = DEFAULT_RUN_CONFIG | overrides
    return SimpleNamespace(read_text=lambda **kwargs: json.dumps(data))


class J20HostTests(unittest.TestCase):
    def test_resolves_j20_by_group_serial_and_rejects_ambiguous_ports(self):
        registry = {
            "PI4": {
                "RX1": {"J9": "760197764", "J20": "C9271905EE87"},
                "RX2": {"J20": "EE6079B561E6"},
                "RX3": {"J20": "E914A9383573"},
                "RX4": {"J20": "F123456789AB"},
                "TAG": {"J20": "F123456789AB"},
            },
            "PI5": {"RX1": {"J9": "760226605", "J20": "-"}},
        }
        source = SimpleNamespace(name="usb_serial_numbers.json", read_text=lambda **kwargs: json.dumps(registry))
        ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device="COM0", vid=0x1366, pid=0x0105, serial_number="C9271905EE87"),
            SimpleNamespace(device="COM9", vid=0x1915, pid=0x520F, serial_number="c9271905ee87"),
            SimpleNamespace(device="COM4", vid=0x1915, pid=0x520F, serial_number="EE6079B561E6"),
            SimpleNamespace(device="COM5", vid=0x1915, pid=0x520F, serial_number="ee6079b561e6"),
            SimpleNamespace(device="COM6", vid=0x1915, pid=0x520F, serial_number="F123456789AB"),
        ])

        selected, _, warnings = serial_ports.find_uwb_ports(
            ports, "PI4", ("RX1", "RX2", "RX3", "RX4"), serial_map_path=source,
        )
        self.assertEqual(selected, {"RX1": "COM9"})
        self.assertTrue(any("[PI4-RX2] J20 포트 중복" in warning for warning in warnings))
        self.assertIn("[PI4-RX3] J20 포트 없음 (S/N E914A9383573)", warnings)
        self.assertIn("[PI4-RX4] J20 일련번호 중복 등록 (S/N F123456789AB)", warnings)

        selected, _, warnings = serial_ports.find_uwb_ports(ports, "PI5", ("RX1",), serial_map_path=source)
        self.assertEqual(selected, {})
        self.assertIn("[PI5-RX1] J20 일련번호 미등록", warnings)

    def test_numbered_tags_are_optional_and_never_count_as_anchors(self):
        table = {('PI4', 'RX1'): ('', 'C9271905EE87'),
                 ('PI4', 'TAG1'): ('', 'C3C960C24C28'),
                 ('PI4', 'TAG2'): ('', 'C3460AB0BB49'),
                 ('PI5', 'TAG1'): ('', 'C3460AB0BB49')}
        def port(role):
            return SimpleNamespace(device=role, vid=0x1915, pid=0x520F, serial_number=table['PI4', role][1])

        with patch.object(serial_ports, 'load_serial_map', return_value=(table, {})):
            for connected in [(), ('TAG2',), ('TAG1', 'TAG2')]:
                ports = SimpleNamespace(comports=lambda: [port(k) for k in ('RX1', *connected)])
                devices = realtime_session.discover_anchors(ports, 'PI4', ('RX1',))
                self.assertEqual(devices.anchors, {'RX1': 'RX1'})
                self.assertEqual(devices.tags, {k: k for k in connected})
                self.assertEqual(devices.registered['TAG1'], 'C3C960C24C28')
                with patch('host.stages.defaults.open_serial_port'), patch('host.scan_update_modules.SerialReader') as reader:
                    reader.return_value.info = {'Current App': 'SIMPLETX'}
                    modes = StatModeCheck().verify(Mock(), SimpleNamespace(master='RX1'), devices)
                    self.assertEqual(set(modes), {'RX1', *connected})
                    for k in connected:
                        self.assertEqual(modes[k]['status'], 'verified')
            with self.assertRaises(RuntimeError):
                realtime_session.discover_anchors(SimpleNamespace(comports=lambda:[port('TAG1')]), 'PI4', ('RX1',))

    def test_realtime_uses_configured_group_and_j20_even_with_legacy_j9_setting(self):
        config = run_config(com_port="J9", device_group="LAB", master="RX3", slaves=["RX4", "RX1", "RX2"])
        registry = {("LAB", "RX1"): ("760197764", "C9271905EE87"),
                    ("LAB", "TAG"): ("760145556", "C3C960C24C28"),
                    ("PI4", "RX1"): ("760144486", "EE6079B561E6")}
        ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device="COM4", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
            SimpleNamespace(device="COM7", vid=0x1915, pid=0x520F, serial_number="C3C960C24C28"),
            SimpleNamespace(device="COM9", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            SimpleNamespace(device="COM8", vid=0x1366, pid=0x0105, serial_number="000760145556"),
            SimpleNamespace(device="COM5", vid=0x1366, pid=0x0105, serial_number="000760144486"),
        ])
        serial = SimpleNamespace()
        modules = {"serial": serial, "serial.tools": SimpleNamespace(list_ports=ports)}
        output = io.StringIO()
        with (TemporaryDirectory() as directory, patch.object(realtime_session, "LOG_DIR", directory),
              patch.dict(sys.modules, modules), patch.object(sys, "argv", ["realtime.py", "--execution", "threads"]),
              patch.object(realtime, "RUN_CONFIG", config),
              patch.object(serial_ports, "load_serial_map", return_value=(registry, {})),
              patch.object(realtime_session, "host_metadata", return_value={"git_commit": "test"}),
              patch.object(StatModeCheck, "verify", return_value={}),
              patch.object(realtime_session.threading, "Thread") as thread,
              patch.object(realtime_session, "WebViewer") as web_viewer, patch.object(realtime_session.time, "sleep"),
              redirect_stdout(output), redirect_stderr(io.StringIO())):
            thread.return_value.is_alive.return_value = False
            with self.assertRaises(SystemExit) as result:
                realtime.main()
            path, = Path(directory).iterdir()
            self.assertEqual(path.suffix, ".binlog")
            with path.open("rb") as stream:
                recorded, metadata = read_log_header(stream)
            self.assertEqual(web_viewer.return_value.filename, path.name)

        web_viewer.return_value.start.assert_called_once_with()
        web_viewer.return_value.close.assert_called_once_with()
        self.assertEqual(result.exception.code, 1)
        self.assertEqual(thread.call_count, 1)
        usb = thread.call_args.kwargs
        self.assertEqual(usb["args"], (serial, {"RX1": "COM4"}, {"TAG": "COM7"}))
        self.assertEqual(usb["target"].__self__.tracker.master, "RX3")
        self.assertTrue(usb["target"].__self__.stop.is_set())
        self.assertEqual(thread.return_value.join.call_count, 1)
        self.assertEqual((recorded.master, recorded.slaves), ("RX3", ("RX4", "RX1", "RX2")))
        self.assertEqual(metadata["devices"]["RX1"]["j20_serial"], "C9271905EE87")
        self.assertEqual(metadata["devices"]["TAG"]["port"], "COM7")
        self.assertIn("[LAB-TAG] J20 S/N C3C960C24C28 | COM7", output.getvalue())

    def test_cli_creates_run_config_and_only_starts_on_second_run(self):
        for cli, startup in ((realtime, "start_realtime"), (view_log, "start_viewer")):
            with (self.subTest(cli=cli.__name__), TemporaryDirectory() as directory,
                  patch.object(sys, "argv", [cli.__name__]), patch.object(cli, startup) as start,
                  redirect_stdout(io.StringIO()) as output):
                path = Path(directory) / "run.config"
                with patch.object(cli, "RUN_CONFIG", path):
                    cli.main()
                    start.assert_not_called()
                    self.assertEqual(json.loads(path.read_text(encoding="utf-8")), DEFAULT_RUN_CONFIG)
                    self.assertIn("다시 실행", output.getvalue())

                    edited = json.loads(path.read_text(encoding="utf-8"))
                    edited["device_group"] = "PI5"
                    path.write_text(json.dumps(edited), encoding="utf-8")
                    with patch.object(view_log, "wait_for_exit"):
                        cli.main()
                    start.assert_called_once()
                    self.assertEqual(start.call_args.args[1].device_group, "PI5")
                    self.assertEqual(json.loads(path.read_text(encoding="utf-8")), edited)

    def test_realtime_upgrades_existing_config_once_and_starts(self):
        old = dict(device_group="PI5", master="RX3", slaves=["RX4", "RX1", "RX2"],
                   anchor_positions_m=dict(DEFAULT_RUN_CONFIG["anchor_positions_m"], RX4=[1.5, 0]),
                   ant_delay_m=-0.35, tag_k_m=-0.7, save_logs=False, custom="보존",
                   analyze_performance=False, performance_monitor=True,
                   stages={"positioning": "custom:Positioner"})
        with (TemporaryDirectory() as directory, patch.object(sys, "argv", ["realtime.py"]),
              patch.object(realtime, "start_realtime") as start, redirect_stdout(io.StringIO())):
            path = Path(directory) / "run.config"
            path.write_text(json.dumps(old), encoding="utf-8-sig")
            original = path.read_bytes()
            load_startup_config(path)
            self.assertEqual(path.read_bytes(), original)
            with patch.object(realtime, "RUN_CONFIG", path):
                realtime.main()
                start.assert_called_once()
                saved = json.loads(path.read_text(encoding="utf-8"))
                expected = DEFAULT_RUN_CONFIG | old
                expected.update(host_performance_monitor=False, uwb_performance_monitor=True,
                                stages=DEFAULT_RUN_CONFIG["stages"] | {"solver": "custom:Positioner"})
                self.assertEqual(saved, expected)
                self.assertEqual(start.call_args.args[1], load_run_config(path))
                with patch.object(Path, "replace") as replace:
                    realtime.main()
                    replace.assert_not_called()

    def test_upgrade_preserves_user_slots_and_prefers_current_monitor_flags(self):
        old = dict(DEFAULT_RUN_CONFIG, tag_delays_us={"7": 300, "9": 1200}, sync_period_ms=10,
                   analyze_performance=False, performance_monitor=True)
        del old["imu_sample_rate_hz"]
        with TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            path = Path(directory) / "run.config"
            path.write_text(json.dumps(old), encoding="utf-8")
            config = load_startup_config(path, update_missing=True)
            self.assertTrue(config.host_performance_monitor)
            self.assertFalse(config.uwb_performance_monitor)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), dict(old, imu_sample_rate_hz=400))

    def test_upgrade_leaves_invalid_or_unwritable_config_intact(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "run.config"
            for text in ('{"device_group":"PI4"}', '{"a":1,"a":1}', '{',
                         json.dumps(dict(DEFAULT_RUN_CONFIG, stages=None))):
                path.write_text(text, encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_startup_config(path, update_missing=True)
                self.assertEqual(path.read_text(encoding="utf-8"), text)
            old = DEFAULT_RUN_CONFIG.copy()
            del old["sync_period_ms"]
            path.write_text(json.dumps(old), encoding="utf-8")
            with patch.object(Path, "replace", side_effect=PermissionError), redirect_stderr(io.StringIO()) as error:
                config = load_startup_config(path, update_missing=True)
            self.assertEqual(config.sync_period_ms, 20)
            self.assertIn("저장 실패", error.getvalue())
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), old)
            self.assertEqual(list(Path(directory).iterdir()), [path])

    def test_run_config_rejects_invalid_settings(self):
        for data in ('{"device_group":" "}', '{"save_logs":true,"save_logs":false,"device_group":"PI4"}'):
            with self.subTest(data=data):
                config = SimpleNamespace(read_text=lambda **kwargs: data)
                with self.assertRaises(ValueError):
                    load_run_config(config)
        for invalid_save_logs in ("false", 0, None):
            with self.subTest(save_logs=invalid_save_logs), self.assertRaisesRegex(ValueError, "save_logs"):
                load_run_config(run_config(save_logs=invalid_save_logs))

        for config in (run_config(master="RX2"), run_config(slaves=["RX2", "RX2", "RX4"]),
                       run_config(anchor_positions_m={"RX1": [0, 0]}), run_config(ant_delay_m=float("nan"))):
            with self.assertRaises(ValueError):
                    load_run_config(config)

    def test_replay_uses_configured_geometry_and_requires_matching_slaves(self):
        config = load_run_config(run_config(master="RX3", slaves=["RX4", "RX1", "RX2"]))
        positions = np.array([config.anchor_positions_m[n] for n in ("RX3", "RX4", "RX1", "RX2")])
        estimate_xy = make_xy_solver(positions)
        points = np.array([[0.71, 0.4], [0.72, 0.42], [0.74, 0.43]])
        data = ["tof1,dt_RX2,dt_RX4,dt_RX1"]
        for point in points:
            ranges = np.linalg.norm(point - positions, axis=1)
            offsets = (ranges[1:] - ranges[0]) / CNT_M
            data.append(",".join(str(value) for value in (2 * ranges[0], offsets[2], offsets[0], offsets[1])))
        with patch("builtins.open", mock_open(read_data="\n".join(data))), redirect_stdout(io.StringIO()):
            np.testing.assert_allclose(replay.replay("fix.csv", 0, 0, config.slaves, estimate_xy), points)
        with patch("builtins.open", mock_open(read_data="tof1,dt_RX2,dt_RX3,dt_RX4\n")):
            with self.assertRaisesRegex(ValueError, "앵커 열"):
                replay.replay("other_master.csv", 0, 0, config.slaves, estimate_xy)

    def test_replay_cli_overrides_calibration_and_uses_configured_delta_default(self):
        args = ["replay.py", "fix.csv", "--k", "0"]
        config = load_run_config(run_config())
        with (patch.object(sys, "argv", args), patch.object(replay, "load_run_config", return_value=config),
              patch.object(replay, "replay") as replay_call):
            replay.main()
        self.assertEqual(replay_call.call_args.args[:3], (Path("fix.csv"), -0.296, 0.0))

    def test_tracker_computes_a_fix_with_a_different_master_and_slave_order(self):
        config = load_run_config(run_config(master="RX3", slaves=["RX4", "RX1", "RX2"]))
        positions = np.array([config.anchor_positions_m[n] for n in ("RX3", "RX4", "RX1", "RX2")])
        tracker = Tracker(0.0, 0.0, config, make_xy_solver(positions))
        point = np.array([0.71, 0.4])
        ranges = np.linalg.norm(point - positions, axis=1)
        dts = (ranges[1:] - ranges[0]) / CNT_M
        seq, master_rx = 20, 100_000
        tracker.tag[config.master][seq] = (master_rx, -60)
        tracker.rep[seq] = master_rx - 2 * ranges[0] / CNT_M
        tracker.ready[seq] = set((config.master, *config.slaves))
        for role, dt, rsl in zip(config.slaves, dts, (-61, -62, -63)):
            tracker.shift[role] = 0
            tracker.tag[role][seq] = (master_rx + dt - tracker.tau[role], rsl)

        with (patch.object(tracker, "_tpredict", return_value=0.0),
              patch.object(tracker, "_predict", return_value=0.0)):
            tracker._maybe_fix(seq)

        _, recorded_seq, x, y, distance, _, rsls = tracker.drain()[0]
        self.assertEqual(recorded_seq, seq)
        self.assertAlmostEqual(distance, ranges[0])
        self.assertEqual(rsls, [-60, -61, -62, -63])
        np.testing.assert_allclose([x, y], point)

    def test_legacy_sync_waits_for_current_tx_when_old_number_matches(self):
        synchronizer = WindowSynchronizer()
        current = round(9.837 / U)
        old = current - round(6.51 / U)
        step = round(0.025 / U)
        offset = 150_000
        tx = deque([(old, 0x50), (current - step, 0x4F)])
        for initial in ([], [(current - step + offset, offset)]):
            with self.subTest(bootstrapping=not initial):
                model = initial.copy()
                pending = synchronizer.match(tx, [(current + offset, 0x50)], model)
                self.assertEqual(list(pending), [(current + offset, 0x50)])
                self.assertEqual(model, initial)
                self.assertFalse(synchronizer.match([*tx, (current, 0x50)], pending, model))
                self.assertEqual(model[-1], (current + offset, offset))

    def test_full_id_and_time_are_both_checked_when_tx_is_delayed(self):
        synchronizer = WindowSynchronizer()
        current = round(10 / U)
        offset = 150_000
        delay = round(0.1 / U)
        new_id, old_id = sync_key(0x50, 0x12345650), sync_key(0x50, 0x12345550)
        tx = [(current - delay, new_id), (current - 1000, old_id)]
        model = [(current - delay + offset, offset)]
        pending = synchronizer.match(tx, [(current + offset, new_id)], model)
        self.assertEqual(list(pending), [(current + offset, new_id)])
        self.assertEqual(len(model), 1)
        self.assertFalse(synchronizer.match([*tx, (current, new_id)], pending, model))
        self.assertEqual(model[-1], (current + offset, offset))
        self.assertFalse(synchronizer.match([*tx, (current, new_id)], [(current + offset, 0x50)], model))

    def test_full_sync_ids_reach_anchor_and_tag_matching(self):
        tracker = Tracker(0.0, 0.0, load_run_config(run_config()), lambda ranges: ranges[:2])
        old_id, new_id = 0x12345550, 0x12345650
        process_position_report('RX1', f'TXTS: 50 0x0000000100 ID={old_id:08X}', tracker)
        sync = bytes.fromhex('41 88 50 26 00 FF FF 01 00 A7 01') + new_id.to_bytes(4, 'big')
        sync += bytes.fromhex('A6 01 00 00 00 42 03 E8 00 00')
        tracker.on_lstn('RX2', 0x121, sync, -65)
        self.assertEqual(list(tracker.psync['RX2']), [(0x121, sync_key(0x50, new_id))])
        self.assertFalse(tracker.model['RX2'])

        blink = bytes.fromhex('41 88 03 26 00 FF FF 02 00 02 00 00 00 00 11 50 00 00 00 02 21 A7 01')
        blink += new_id.to_bytes(4, 'big') + bytes.fromhex('A6 01 00 00 00 42 03 E8 00 00')
        tracker.on_lstn('RX1', 0x130, blink, -65)
        self.assertEqual(list(tracker.tsync), [(0x221, sync_key(0x50, new_id))])
        self.assertFalse(tracker.tmodel)

        process_position_report('RX1', f'TXTS: 50 0x0000000120 ID={new_id:08X}', tracker)
        self.assertEqual(tracker.model['RX2'], [(0x121, 1)])
        self.assertEqual(tracker.tmodel, [(0x221, 0x101)])
        self.assertFalse(tracker.psync['RX2'])
        self.assertFalse(tracker.tsync)

    def test_slow_blinks_keep_a_valid_tag_clock_across_timestamp_wrap(self):
        config = load_run_config(run_config())
        roles = (config.master, *config.slaves)
        anchors = np.array([config.anchor_positions_m[role] for role in roles])
        point = np.array([0.7, 0.4])
        flight = np.rint(np.linalg.norm(anchors - point, axis=1) / CNT_M).astype(int).tolist()
        tag_clock_offset = 4_000
        sync_step = round(0.02 / U)
        sync_frame = bytearray.fromhex('41 88 00 26 00 FF FF 01 00')

        for period_s, full_id in ((0.5, False), (10, False), (1, True)):
            with self.subTest(period_s=period_s, full_id=full_id):
                tracker = Tracker(0.0, 0.0, config, make_xy_solver(anchors))
                period = round(period_s / U)
                next_sync, sync_index = WRAP - period, 0
                for blink in range(9):
                    tx = WRAP + blink * period + 4 * sync_step
                    while next_sync < tx - sync_step:
                        sync_id = (0xFFFFFFFC + sync_index) % (1 << 32) if full_id else sync_index
                        sync_frame[2] = sync_id % 256
                        extension = b'\xA7\x01' + sync_id.to_bytes(4, 'big') if full_id else b''
                        frame = sync_frame + extension + b'\x00\x00'
                        for index, role in enumerate(config.slaves, 1):
                            rx = next_sync + 2000 * index + round(tracker.tau[role])
                            tracker.on_lstn(role, rx % WRAP, frame, -65)
                        line = f'TXTS: {sync_frame[2]:02X} 0x{next_sync % WRAP:010X}'
                        if full_id:
                            line += f' ID={sync_id:08X}'
                        process_position_report(tracker.master, line, tracker)
                        sync_time, sync_seq = next_sync, sync_frame[2]
                        next_sync += sync_step
                        sync_index += 1

                    t1 = (tx - period + tag_clock_offset) % WRAP if blink else 0
                    t4 = (sync_time + flight[0] + tag_clock_offset) % WRAP
                    frame = (bytes.fromhex('41 88') + bytes((blink,)) +
                             bytes.fromhex('26 00 FF FF 02 00') + bytes(((blink - 1) % 256,)) +
                             t1.to_bytes(5, 'big') + bytes((sync_seq,)) + t4.to_bytes(5, 'big'))
                    if full_id:
                        frame += extension + bytes.fromhex('A6 01 00 00 00 00 03 E8 00 00')
                    for index, role in enumerate(roles):
                        tracker.on_lstn(role, (tx + flight[index] + 2000 * index) % WRAP, frame, -65)

                fixes = tracker.drain()
                self.assertEqual([fix[1] for fix in fixes], [4, 5, 6, 7])
                for _, _, x, y, *_ in fixes:
                    np.testing.assert_allclose([x, y], point, atol=0.025)

    def test_comparison_uses_latest_measured_offset_before_the_same_blink(self):
        config = load_run_config(run_config())
        tracker = Tracker(0., 0., config, lambda ranges: ranges[:2], compare_prediction=True)
        blink, master_rx, tag_tx = 20, 100_000, 99_600

        def samples(timestamp):
            return [(timestamp - 3000, -9), (timestamp - 2000, -6), (timestamp - 1000, -3),
                    (timestamp + 200, 900)]

        tracker.tag[tracker.master][blink] = (master_rx, -60.)
        tracker.rep[blink] = tag_tx
        tracker.tmodel = samples(tag_tx)
        for role in tracker.slaves:
            tracker.shift[role] = 0
            tracker.tag[role][blink] = (master_rx, -61.)
            tracker.model[role] = samples(master_rx)
        tracker._fix_one(blink)

        (fix, comparison), = tracker.drain(with_comparison=True)
        self.assertAlmostEqual(fix[4], 200 * CNT_M)
        self.assertAlmostEqual(comparison[0], 198.5 * CNT_M)
        for index, role in enumerate(tracker.slaves, 1):
            self.assertAlmostEqual(comparison[index], (201.5 + tracker.tau[role]) * CNT_M)

        tracker.model[tracker.slaves[0]] = [(master_rx + 1, 1)]
        with patch.object(tracker, '_predict', return_value=0.):
            tracker._fix_one(blink)
        (_, comparison), = tracker.drain(with_comparison=True)
        self.assertIsNone(comparison)

    def test_realtime_receives_reports_on_the_resolved_j20_port(self):
        listener = (b'{"LSTN":[41,88,01,26,00,FF,FF,02,00,00,00],'
                    b'"TS40":"0x0000001235","O":0,"rsl":-80.5,"fsl":-90.5}\r\n')
        stream = b'TXTS: 1A 0x0000001234\r\nJS%04X' % len(listener) + listener
        stop = threading.Event()
        port = Mock(in_waiting=len(stream))
        serial = SimpleNamespace(Serial=Mock(return_value=port), SerialException=OSError)
        tracker = Mock()
        tracker.master = "RX3"

        def read(size):
            stop.set()
            return stream

        def open_port():
            self.assertEqual(port.port, "COM9")
            self.assertIs(port.dtr, True)
            self.assertIs(port.rts, False)

        port.open.side_effect = open_port
        port.write.side_effect = len
        port.read.side_effect = read
        log = Mock(lock=threading.RLock())
        with redirect_stdout(io.StringIO()):
            realtime_session.reader(serial, "COM9", "RX3", tracker, stop, log, log)

        self.assertEqual(serial.Serial.call_args.kwargs["baudrate"], 230400)
        self.assertEqual([call.args for call in log.record_raw.call_args_list],
                         [("RX3", line) for line in stream.decode().splitlines()])
        tracker.on_txts.assert_called_once_with(0x1A, 0x1234)
        tracker.on_lstn.assert_called_once()
        self.assertEqual(tracker.on_lstn.call_args.kwargs["raw"], 0x1235)
        port.close.assert_called_once()
        self.assertEqual([call.args[0] for call in port.write.call_args_list], [b"PERF 0\r", b"CIR 0\r"])

    def test_realtime_records_four_fragmented_j20_reports_for_analysis_by_default(self):
        reports = {"COM1": b"TXTS: 1A 0x0000001234\r\n"}
        for i in range(2, 5):
            payload = (b'{"LSTN":[41,88,1A,26,00,FF,FF,01,00,EE,77],'
                       b'"TS40":"0x%010X","O":0,"rsl":-64.51,"fsl":-65.22}' % (0x1233 + i))
            reports[f"COM{i}"] = b"JS%04X" % len(payload) + payload + b"\r\n"

        def make_port(**kwargs):
            port = Mock(in_waiting=1024)
            port.write.side_effect = len

            def open_port():
                data = reports[port.port]
                port.read.side_effect = [data[:8], data[8:], OSError("test port closed")]

            port.open.side_effect = open_port
            return port

        registry = {("PI4", f"RX{i}"): ("", f"C0000000000{i}") for i in range(1, 5)}
        ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device=f"COM{i}", vid=0x1915, pid=0x520F, serial_number=f"C0000000000{i}")
            for i in range(1, 5)
        ])
        serial = SimpleNamespace(Serial=make_port, SerialException=OSError)
        modules = {"serial": serial, "serial.tools": SimpleNamespace(list_ports=ports)}
        with (TemporaryDirectory() as directory, patch.object(realtime_session, "LOG_DIR", directory),
              patch.dict(sys.modules, modules), patch.object(sys, "argv", ["realtime.py", "--execution", "threads"]),
              patch.object(realtime, "RUN_CONFIG", run_config()),
              patch.object(serial_ports, "load_serial_map", return_value=(registry, {})),
              patch.object(realtime_session, "WebViewer"),
              patch.object(StatModeCheck, "verify", return_value={}),
              redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO())):
            with self.assertRaises(SystemExit) as stopped:
                realtime.main()
            self.assertEqual(stopped.exception.code, 1)
            raw_path, = Path(directory).iterdir()
            self.assertEqual(raw_path.suffix, ".binlog")
            actual = list(replay.position_reports(raw_path))
            expected = [(f"RX{i}", reports[f"COM{i}"].decode().rstrip()) for i in range(1, 5)]
            self.assertCountEqual(actual, expected)

    def test_twr_accepts_windows_log_paths_with_or_without_a_reference_distance(self):
        path = r"C:\uwb_logs\uwb_input.txt"
        argv = ["twr_test.py", path, path + ":1.25"]
        with (patch.object(sys, "argv", argv), patch.object(twr_test.os.path, "splitdrive", ntpath.splitdrive),
              patch.object(twr_test, "tof_series", return_value=None) as analyze, redirect_stdout(io.StringIO())):
            twr_test.main()
        self.assertEqual([entry.args[0] for entry in analyze.call_args_list], [path, path])


if __name__ == "__main__":
    unittest.main()
