from contextlib import redirect_stderr, redirect_stdout
import io
import json
import ntpath
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch

import numpy as np

from host import uwb_logger, uwb_realtime
from host.analysis import uwb_position, uwb_twr_test
from host.common import uwb_serial
from host.common.positioning import make_xy_solver


def run_config(**overrides):
    data = {"com_port": "J20", "device_group": "PI4",
            "anchor_positions_m": {"RX1": [0.0, 0.0], "RX2": [0.0, -0.45],
                                   "RX3": [-0.50, -0.45], "RX4": [-0.50, 0.0]},
            "master": "RX1", "slaves": ["RX2", "RX3", "RX4"],
            "ant_delay_m": -0.296, "tag_k_m": -0.643}
    data.update(overrides)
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

        selected, _, warnings = uwb_serial.find_uwb_ports(
            ports, "PI4", ("RX1", "RX2", "RX3", "RX4"), serial_map_path=source,
        )
        self.assertEqual(selected, {"RX1": "COM9"})
        self.assertTrue(any("[PI4-RX2] J20 포트 중복" in warning for warning in warnings))
        self.assertIn("[PI4-RX3] J20 포트 없음 (S/N E914A9383573)", warnings)
        self.assertIn("[PI4-RX4] J20 일련번호 중복 등록 (S/N F123456789AB)", warnings)

        selected, _, warnings = uwb_serial.find_uwb_ports(ports, "PI5", ("RX1",), serial_map_path=source)
        self.assertEqual(selected, {})
        self.assertIn("[PI5-RX1] J20 일련번호 미등록", warnings)

    def test_realtime_uses_configured_group_and_j9_for_anchors_and_identifies_tag(self):
        config = run_config(com_port="J9", device_group="LAB", master="RX3", slaves=["RX4", "RX1", "RX2"])
        registry = {("LAB", "RX1"): ("760197764", "C9271905EE87"),
                    ("LAB", "TAG"): ("760145556", "C3C960C24C28"),
                    ("PI4", "RX1"): ("760144486", "EE6079B561E6")}
        ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device="COM4", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
            SimpleNamespace(device="COM9", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            SimpleNamespace(device="COM8", vid=0x1366, pid=0x0105, serial_number="000760145556"),
            SimpleNamespace(device="COM5", vid=0x1366, pid=0x0105, serial_number="000760144486"),
        ])
        serial = SimpleNamespace()
        modules = {"serial": serial, "serial.tools": SimpleNamespace(list_ports=ports)}
        output = io.StringIO()
        with (patch.dict(sys.modules, modules), patch.object(sys, "argv", ["uwb_realtime.py"]),
              patch.object(uwb_realtime, "RUN_CONFIG", config),
              patch.object(uwb_serial, "load_serial_map", return_value=(registry, {})),
              patch.object(uwb_realtime.threading, "Thread") as thread,
              patch.object(uwb_realtime.os, "makedirs"), patch.object(uwb_realtime.time, "sleep"),
              patch("builtins.open", mock_open()) as csv_file, redirect_stdout(output), redirect_stderr(io.StringIO())):
            thread.return_value.is_alive.return_value = False
            with self.assertRaises(SystemExit) as result:
                uwb_realtime.main()

        self.assertEqual(result.exception.code, 1)
        thread.assert_called_once()
        thread_args = thread.call_args.kwargs["args"]
        self.assertEqual(thread_args[:3], (serial, "COM9", "RX1"))
        self.assertEqual(thread_args[-1], "J9")
        self.assertEqual(thread_args[3].master, "RX3")
        self.assertIn("dt_RX4,dt_RX1,dt_RX2,rsl_RX3,rsl_RX4,rsl_RX1,rsl_RX2",
                      csv_file().write.call_args.args[0])
        self.assertIn("[LAB-TAG] J9 S/N 760145556 | COM8", output.getvalue())

    def test_run_config_rejects_invalid_settings(self):
        for data in ('{"com_port":"UART","device_group":"PI4"}', '{"com_port":"J20","device_group":" "}',
                     '{"com_port":"J9","com_port":"J20","device_group":"PI4"}'):
            with self.subTest(data=data):
                config = SimpleNamespace(read_text=lambda **kwargs: data)
                with self.assertRaises(ValueError):
                    uwb_realtime.load_run_config(config)

        for config in (run_config(master="RX2"), run_config(slaves=["RX2", "RX2", "RX4"]),
                       run_config(anchor_positions_m={"RX1": [0, 0]}), run_config(ant_delay_m=float("nan"))):
            with self.assertRaises(ValueError):
                uwb_realtime.load_run_config(config)

    def test_replay_uses_configured_geometry_and_requires_matching_slaves(self):
        config = uwb_realtime.load_run_config(run_config(master="RX3", slaves=["RX4", "RX1", "RX2"]))
        positions = np.array([config.anchor_positions_m[n] for n in ("RX3", "RX4", "RX1", "RX2")])
        estimate_xy = make_xy_solver(positions)
        points = np.array([[0.71, 0.4], [0.72, 0.42], [0.74, 0.43]])
        data = ["tof1,dt_RX2,dt_RX4,dt_RX1"]
        for point in points:
            ranges = np.linalg.norm(point - positions, axis=1)
            offsets = (ranges[1:] - ranges[0]) / uwb_realtime.CNT_M
            data.append(",".join(str(value) for value in (2 * ranges[0], offsets[2], offsets[0], offsets[1])))
        with patch("builtins.open", mock_open(read_data="\n".join(data))), redirect_stdout(io.StringIO()):
            np.testing.assert_allclose(uwb_realtime.replay("fix.csv", 0, 0, config.slaves, estimate_xy), points)
        with patch("builtins.open", mock_open(read_data="tof1,dt_RX2,dt_RX3,dt_RX4\n")):
            with self.assertRaisesRegex(ValueError, "앵커 열"):
                uwb_realtime.replay("other_master.csv", 0, 0, config.slaves, estimate_xy)

    def test_replay_cli_overrides_calibration_and_uses_configured_delta_default(self):
        args = ["uwb_realtime.py", "--replay", "fix.csv", "--k", "0"]
        with (patch.object(sys, "argv", args), patch.object(uwb_realtime, "RUN_CONFIG", run_config()),
              patch.object(uwb_realtime, "replay") as replay):
            uwb_realtime.main()
        self.assertEqual(replay.call_args.args[:3], ("fix.csv", -0.296, 0.0))

    def test_tracker_computes_a_fix_with_a_different_master_and_slave_order(self):
        config = uwb_realtime.load_run_config(run_config(master="RX3", slaves=["RX4", "RX1", "RX2"]))
        positions = np.array([config.anchor_positions_m[n] for n in ("RX3", "RX4", "RX1", "RX2")])
        tracker = uwb_realtime.Tracker(0.0, 0.0, config, make_xy_solver(positions))
        point = np.array([0.71, 0.4])
        ranges = np.linalg.norm(point - positions, axis=1)
        dts = (ranges[1:] - ranges[0]) / uwb_realtime.CNT_M
        seq, master_rx = 20, 100_000
        tracker.tag[config.master][seq] = (master_rx, -60)
        tracker.rep[seq] = master_rx - 2 * ranges[0] / uwb_realtime.CNT_M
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
        port.read.side_effect = read
        with redirect_stdout(io.StringIO()):
            uwb_realtime.reader(serial, "COM9", "RX3", tracker, stop)

        self.assertEqual(serial.Serial.call_args.kwargs["baudrate"], 230400)
        tracker.on_txts.assert_called_once_with(0x1A, 0x1234)
        tracker.on_lstn.assert_called_once()
        self.assertEqual(tracker.on_lstn.call_args.kwargs["raw"], 0x1235)
        port.close.assert_called_once()

    def test_logger_combines_complete_labeled_lines_that_the_analysis_parser_reads(self):
        log = io.StringIO()
        log_lock = threading.Lock()
        streams = {
            "RX1": [b"TXTS: 1A ", b"0x0000001234\r\n"],
            "RX2": [b'JS0064{"LSTN":[41,88,1A,26,00,FF,FF,01,00,EE,77],'
                    b'"TS40":"0x0000001235","O":0,"rsl":-64.51,"fsl":-65.22}\r\n'],
        }
        for index, (role, chunks) in enumerate(streams.items(), 1):
            stop = threading.Event()
            port = Mock()
            serial = SimpleNamespace(Serial=Mock(return_value=port), SerialException=OSError)

            def readline():
                chunk = chunks.pop(0)
                if not chunks:
                    stop.set()
                return chunk

            port.readline.side_effect = readline
            with redirect_stdout(io.StringIO()):
                uwb_logger.log_port(serial, f"COM{index}", role, stop, log, log_lock)
            self.assertEqual(port.port, f"COM{index}")
            self.assertIs(port.dtr, True)
            port.close.assert_called_once()

        lines = log.getvalue().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertTrue(lines[0].endswith("[RX1] TXTS: 1A 0x0000001234"))
        self.assertIn("[RX2] JS0064", lines[1])
        with (patch("builtins.open", mock_open(read_data=log.getvalue())),
              patch.object(uwb_position, "MASTER", "RX1"), redirect_stdout(io.StringIO())):
            tx, sync, _ = uwb_position.parse("uwb_log.txt")
        self.assertEqual(tx, [(0x1234, 0x1A)])
        self.assertEqual(sync["RX2"], [(0x1235, 0x1A)])

    def test_logger_starts_all_four_j20_anchors_with_one_log_file(self):
        registry = {("PI4", f"RX{i}"): ("", f"C0000000000{i}") for i in range(1, 5)}
        ports = SimpleNamespace(comports=lambda: [
            SimpleNamespace(device=f"COM{i}", vid=0x1915, pid=0x520F, serial_number=f"C0000000000{i}")
            for i in range(1, 5)
        ])
        modules = {"serial": SimpleNamespace(), "serial.tools": SimpleNamespace(list_ports=ports)}
        with (patch.dict(sys.modules, modules), patch.object(sys, "argv", ["uwb_logger.py"]),
              patch.object(uwb_serial, "load_serial_map", return_value=(registry, {})),
              patch.object(uwb_logger.os, "makedirs"), patch.object(uwb_logger.threading, "Thread") as thread,
              patch("builtins.open", mock_open()) as open_log, redirect_stdout(io.StringIO())):
            uwb_logger.main()
        open_log.assert_called_once()
        self.assertIn("uwb_", open_log.call_args.args[0])
        plans = [entry.kwargs["args"] for entry in thread.call_args_list]
        self.assertEqual([plan[1:3] for plan in plans], [(f"COM{i}", f"RX{i}") for i in range(1, 5)])
        self.assertTrue(all(plan[4] is open_log() for plan in plans))

    def test_twr_accepts_windows_log_paths_with_or_without_a_reference_distance(self):
        path = r"C:\uwb_logs\uwb_input.txt"
        argv = ["uwb_twr_test.py", path, path + ":1.25"]
        with (patch.object(sys, "argv", argv), patch.object(uwb_twr_test.os.path, "splitdrive", ntpath.splitdrive),
              patch.object(uwb_twr_test, "tof_series", return_value=None) as analyze, redirect_stdout(io.StringIO())):
            uwb_twr_test.main()
        self.assertEqual([entry.args[0] for entry in analyze.call_args_list], [path, path])


if __name__ == "__main__":
    unittest.main()
