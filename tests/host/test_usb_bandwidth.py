from argparse import ArgumentTypeError
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
import io
import json
from pathlib import Path
from threading import Barrier
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import scan_update_modules as scan


def load_test_tool(name):
    path = Path(__file__).resolve().parents[1] / f"{name}.py"
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bench = load_test_tool("usb_bandwidth")
runner = load_test_tool("run_tests")


def frame(session, kind, count, detail=0, busy=0):
    return bench.HEADER.pack(bench.MAGIC, session, kind, count, detail, busy) + bench.PAYLOAD


class SimulatedBoard:
    def __init__(self, app, sync_master=False, barrier=None):
        self.app = app
        self.sync_master = sync_master
        self.barrier = barrier
        self.pending = b""
        self.commands = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, size):
        data, self.pending = self.pending[:size], self.pending[size:]
        return data

    def reset_input_buffer(self):
        self.pending = b""

    def close(self):
        self.closed = True

    def write(self, wire):
        command = wire.decode().strip()
        self.commands.append(command)
        if command == "STAT":
            payload = json.dumps({"Info": {
                "Device": "DWM3001CDK", "Current App": self.app, "Sync Master": self.sync_master,
                "Apps": ["LISTENER", "SIMPLETX"],
            }}, separators=(",", ":")).encode()
            self.pending += ("JS%04X" % len(payload)).encode() + payload + b"\r\n"
        elif command == "STOP":
            self.app, self.sync_master = "NONE", False
        elif command in ("LISTENER", "SIMPLETX"):
            assert self.app == "NONE"
            self.app = command
        elif command.startswith("SYNCM"):
            assert self.app == "LISTENER"
            if command.startswith("SYNCM "):
                self.sync_master = command == "SYNCM 1"
            self.pending += f"\r\nSYNCM: {int(self.sync_master)}\r\n".encode()
        elif command.startswith("USBTEST"):
            assert self.app == "NONE"
            seconds, rate, session = map(int, command.split()[1:])
            if self.barrier:
                self.barrier.wait(timeout=3)
            self.pending += (frame(session, bench.START, seconds, rate) + frame(session, bench.DATA, 0)
                             + frame(session, bench.END, 1, seconds * 1000))
        else:
            raise AssertionError(command)
        return len(wire)


class UsbBandwidthTests(unittest.TestCase):
    def test_checks_fragmented_frames_and_ignores_another_session(self):
        capture = bench.Capture(7)
        stream = (b"old CLI output\r\n" + frame(5, bench.START, 10)
                  + frame(7, bench.START, 3)
                  + frame(7, bench.DATA, 0) + frame(7, bench.DATA, 1)
                  + frame(7, bench.END, 2, 3010, 14))
        for start in range(0, len(stream), 17):
            capture.feed(stream[start:start + 17])
        self.assertEqual(capture.settings, (3, 0))
        self.assertEqual(capture.result, (2, 3010, 14))
        self.assertEqual(capture.received, 2)
        self.assertTrue(capture.successful)

    def test_counts_missing_tail_corruption_and_duplicates(self):
        capture = bench.Capture(42)
        bad = frame(42, bench.DATA, 1)[:-1] + b"\x00"
        capture.feed(frame(42, bench.START, 3) + frame(42, bench.DATA, 0) + bad
                     + frame(42, bench.DATA, 2) * 2 + frame(42, bench.END, 4, 3010))
        self.assertEqual(capture.received, 2)
        self.assertEqual(capture.missing, 2)
        self.assertEqual(capture.corrupt, 1)
        self.assertEqual(capture.reordered, 1)
        self.assertFalse(capture.successful)

    def test_rejects_an_end_count_lower_than_seen_sequence(self):
        capture = bench.Capture(42)
        capture.feed(frame(42, bench.START, 3) + frame(42, bench.DATA, 8) + frame(42, bench.END, 1, 3010))
        self.assertFalse(capture.successful)

    def test_measure_requests_selected_rate_and_accepts_positioned_end_report(self):
        connection = Mock(in_waiting=256)
        connection.write.side_effect = len
        stream = frame(9, bench.START, 5, 100) + frame(9, bench.DATA, 0) + frame(9, bench.END, 1, 5005)
        connection.read.side_effect = (stream[start:start + 256] for start in range(0, len(stream), 256))

        with patch.object(bench.secrets, "randbits", return_value=9):
            capture, elapsed, _ = bench.measure(connection, 5, 100)

        connection.reset_input_buffer.assert_called_once_with()
        connection.write.assert_called_once_with(b"USBTEST 5 100 9\r")
        self.assertTrue(capture.successful)
        self.assertGreaterEqual(elapsed, 0)

    def test_prints_decimal_megabytes_and_individual_and_mixed_estimates(self):
        capture = bench.Capture(42)
        stream = frame(42, bench.START, 1)
        stream += b"".join(frame(42, bench.DATA, seq) for seq in range(400))
        capture.feed(stream + frame(42, bench.END, 400, 1000))
        output = io.StringIO()

        with redirect_stdout(output):
            bench.print_result(capture, 1, 0.01, {"IMU": 24, "CIR": 2048, "위치": 160})

        rendered = output.getvalue()
        self.assertIn("0.204800 MB/s", rendered)
        self.assertIn("IMU 24 B/개 · 단독 전송 시 8,533개/s", rendered)
        self.assertIn("CIR 2,048 B/개 · 단독 전송 시 100개/s", rendered)
        self.assertIn("위치 160 B/개 · 단독 전송 시 1,280개/s", rendered)
        self.assertIn("2,232 B/세트 · 91세트/s", rendered)

    def test_withholds_estimates_when_capture_loses_data(self):
        capture = bench.Capture(42)
        capture.feed(frame(42, bench.START, 1) + frame(42, bench.DATA, 0) + frame(42, bench.END, 2, 1000))
        output = io.StringIO()

        with redirect_stdout(output):
            bench.print_result(capture, 1, 0.01, {"IMU": 24})

        self.assertIn("누락 1", output.getvalue())
        self.assertIn("레코드 수 추정 보류", output.getvalue())
        self.assertNotIn("IMU 24 B/개", output.getvalue())

    def test_device_selection_shows_j20_only_and_accepts_multiple(self):
        ports = [SimpleNamespace(device=f"COM{i}", vid=0x1915, pid=0x520F, serial_number=str(i)) for i in (1, 2, 3)]
        ports.append(SimpleNamespace(device="COM4", vid=0x1366, pid=0x0105, serial_number="42"))
        output = io.StringIO()
        with (patch.object(bench.sys.stdin, "isatty", return_value=True),
              patch("builtins.input", return_value="1, 3"), redirect_stdout(output)):
            self.assertEqual(bench.select_ports(ports, None), ["COM1", "COM3"])
        self.assertIn("COM2", output.getvalue())
        self.assertNotIn("COM4", output.getvalue())
        self.assertEqual(bench.select_ports(ports, ["COM3", "COM1", "COM3"]), ["COM3", "COM1"])

    def test_measures_selected_ports_concurrently_and_restores_modes(self):
        barrier = Barrier(2)
        boards = {"COM1": SimulatedBoard("LISTENER", True, barrier),
                  "COM2": SimulatedBoard("SIMPLETX", barrier=barrier),
                  "COM3": SimulatedBoard("LISTENER")}
        output = io.StringIO()
        with (patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
              patch.object(scan, "sleep"), redirect_stdout(output)):
            self.assertEqual(bench.benchmark(None, ["COM1", "COM2"], 1, bench.blocks_per_second("100"), {}), 0)

        master, tag, unselected = boards.values()
        self.assertEqual((master.app, master.sync_master, tag.app), ("LISTENER", True, "SIMPLETX"))
        self.assertIn("SYNCM 1", master.commands)
        self.assertTrue(master.closed and tag.closed)
        self.assertFalse(unselected.commands)
        self.assertFalse(unselected.closed)
        self.assertIn("포트당 99.840 KB/s 제한", output.getvalue())
        self.assertIn("동시 합산 · 1,024 B", output.getvalue())
        self.assertTrue(all(any(command.startswith("USBTEST 1 195 ") for command in b.commands)
                            for b in (master, tag)))

    def test_unrestorable_initial_mode_prevents_all_stops(self):
        boards = {"COM1": SimulatedBoard("LISTENER", True), "COM2": SimulatedBoard("INITF")}
        with (patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
              redirect_stdout(io.StringIO())):
            with self.assertRaises(bench.ModeChangeError):
                bench.benchmark(None, list(boards), 1, 0, {})
        self.assertEqual(boards["COM1"].commands, ["STAT"])
        self.assertEqual(boards["COM2"].commands, ["STAT"])
        self.assertTrue(all(board.closed for board in boards.values()))

    def test_preparation_error_restores_boards_even_when_stop_already_executed(self):
        boards = {"COM1": SimulatedBoard("LISTENER", True), "COM2": SimulatedBoard("SIMPLETX")}
        apply_mode = bench.apply_mode

        def fail_second_stop(reader, mode, timeout):
            apply_mode(reader, mode, timeout)
            if reader.connection is boards["COM2"] and mode == ("NONE", None):
                raise bench.ModeChangeError("STOP confirmation lost")

        with (patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
              patch.object(bench, "apply_mode", side_effect=fail_second_stop), patch.object(scan, "sleep"),
              patch.object(bench, "measure_together") as measure, redirect_stdout(io.StringIO())):
            with self.assertRaises(bench.ModeChangeError):
                bench.benchmark(None, list(boards), 1, 0, {})
        measure.assert_not_called()
        self.assertTrue(boards["COM1"].sync_master)
        self.assertEqual(boards["COM2"].app, "SIMPLETX")

    def test_measurement_failure_marks_group_failed_and_restores_all_boards(self):
        original_measure = bench.measure

        for timed_out in (True, False):
            with self.subTest(timed_out=timed_out):
                boards = {"COM1": SimulatedBoard("LISTENER", True), "COM2": SimulatedBoard("SIMPLETX")}
                output, stderr = io.StringIO(), io.StringIO()

                def fail_one(connection, seconds, rate):
                    if timed_out and connection is boards["COM1"]:
                        raise TimeoutError("test timeout")
                    capture, elapsed, cpu = original_measure(connection, seconds, rate)
                    if connection is boards["COM1"]:
                        capture.result = (2, 1000, 0)
                    return capture, elapsed, cpu

                with (patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
                      patch.object(bench, "measure", side_effect=fail_one), patch.object(scan, "sleep"),
                      redirect_stdout(output), redirect_stderr(stderr)):
                    self.assertEqual(bench.benchmark(None, list(boards), 1, 0, {}), 1)
                self.assertTrue(boards["COM1"].sync_master)
                self.assertEqual(boards["COM2"].app, "SIMPLETX")
                self.assertIn("전체 결과 · 실패", output.getvalue())
                self.assertNotIn("동시 합산", output.getvalue())
                self.assertIn("[COM1] 측정 실패" if timed_out else "누락 1",
                              stderr.getvalue() if timed_out else output.getvalue())

    def test_rate_converts_decimal_kilobytes_to_whole_blocks(self):
        for value, expected in (("0", 0), ("0.512", 1), ("99.999", 195), ("100", 195), ("4194.304", 8192)):
            with self.subTest(value=value):
                self.assertEqual(bench.blocks_per_second(value), expected)
        for invalid in ("NaN", "inf", "-1", "0.511", "4194.305", "abc"):
            with self.subTest(invalid=invalid), self.assertRaises(ArgumentTypeError):
                bench.blocks_per_second(invalid)

    def test_interrupt_restores_original_modes_before_closing_ports(self):
        boards = {"COM1": SimulatedBoard("LISTENER", True), "COM2": SimulatedBoard("SIMPLETX")}
        with (patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
              patch.object(bench, "measure_together", side_effect=KeyboardInterrupt),
              patch.object(scan, "sleep"), redirect_stdout(io.StringIO())):
            with self.assertRaises(KeyboardInterrupt):
                bench.benchmark(None, list(boards), 1, 0, {})
        self.assertTrue(boards["COM1"].sync_master)
        self.assertEqual(boards["COM2"].app, "SIMPLETX")
        self.assertTrue(all(board.closed for board in boards.values()))

    def test_menu_supports_single_multiple_and_all(self):
        self.assertEqual(runner.selection("2"), ["2"])
        self.assertEqual(runner.selection("3, 1 3"), ["3", "1"])
        self.assertEqual(runner.selection("ALL"), ["1", "2", "3"])
        with self.assertRaises(ValueError):
            runner.selection("4")


if __name__ == "__main__":
    unittest.main()
