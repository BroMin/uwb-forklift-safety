from argparse import ArgumentTypeError
from contextlib import redirect_stderr, redirect_stdout
import csv
from decimal import Decimal
import importlib.util
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from host import scan_update_modules as scan


def load_test_tool(path: str):
    """tests 폴더 아래 path에 있는 테스트 도구를 모듈로 불러온다."""
    path = Path(__file__).resolve().parents[1] / path
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bench = load_test_tool("hardware/usb_bandwidth.py")
runner = load_test_tool("run_tests.py")


def frame(session, kind, count, detail=0, busy=0):
    """시험 번호와 프레임 종류·블록 집계 값으로 모의 전송 프레임을 만든다."""
    return bench.HEADER.pack(bench.MAGIC, session, kind, count, detail, busy) + bench.PAYLOAD


class SimulatedBoard:
    def __init__(self, app, sync_master=False, barrier=None):
        self.app = app
        self.sync_master = sync_master
        self.barrier = barrier
        self.pending = b""
        self.commands = []
        self.closed = False
        self._baudrate = bench.BAUD
        self.baud_changes = []
        self.temporary_frames = b""
        self.restored_frame = b""

    @property
    def baudrate(self):
        return self._baudrate

    @baudrate.setter
    def baudrate(self, value):
        self._baudrate = value
        self.baud_changes.append(value)
        if value == bench.BAUD:
            self.pending += self.restored_frame
            self.restored_frame = b""
        else:
            self.pending += self.temporary_frames
            self.temporary_frames = b""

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
        elif command.startswith(("USBTEST ", "UARTTEST ")):
            assert self.app == "NONE"
            seconds, rate, session, *baud = map(int, command.split()[1:])
            if self.barrier:
                self.barrier.wait(timeout=3)
            data = (frame(session, bench.START, seconds, rate) + frame(session, bench.DATA, 0)
                    + frame(session, bench.END, 1, seconds * 1000))
            if baud:
                assert self.baudrate == bench.BAUD
                self.pending += frame(session, bench.BAUD_READY, baud[0])
                self.temporary_frames = data
                self.restored_frame = frame(session, bench.BAUD_RESTORED, bench.BAUD)
            else:
                self.pending += data
        else:
            raise AssertionError(command)
        return len(wire)


class SimulatedPort:
    def __init__(self, board, name):
        self.board = board
        self.name = name
        self.commands = []
        self.closed = False

    def __getattr__(self, name):
        return getattr(self.board, name)

    def close(self):
        self.closed = True

    def write(self, wire):
        command = wire.decode().strip()
        self.commands.append(command)
        if command in ("UART 1", "UART 0"):
            assert self.name == "J20"
            assert self.board.app == "NONE"
            self.board.route = "J9" if command == "UART 1" else "J20"
        elif self.board.route == self.name:
            self.board.write(wire)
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
        ports = [SimpleNamespace(device=f"COM{i}", vid=0x1915, pid=0x520F, serial_number=f"c{i:011x}") for i in (1, 2, 3)]
        ports.append(SimpleNamespace(device="COM4", vid=0x1366, pid=0x0105, serial_number="42"))
        output = io.StringIO()
        with (patch.object(bench.sys.stdin, "isatty", return_value=True),
              patch.object(bench, "load_serial_map", return_value=({("PI4", "RX1"): ("42", "C00000000001")}, {})),
              patch("builtins.input", return_value="1, 3"), redirect_stdout(output)):
            self.assertEqual(bench.registered_device_names(ports, "J9"), {"COM4": "PI4-RX1"})
            self.assertEqual(bench.select_ports(ports, None), ["COM1", "COM3"])
        self.assertIn("PI4-RX1 | COM1", output.getvalue())
        self.assertIn("N/A | COM2", output.getvalue())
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

    def test_j9_uses_uarttest_and_restores_listener(self):
        j9 = SimpleNamespace(device="COM9", vid=0x1366, pid=0x0105, serial_number="000760197764")
        j20 = SimpleNamespace(device="COM20", vid=0x1915, pid=0x520F, serial_number="C9271905EE87")
        self.assertEqual(bench.select_ports([j9, j20], ["COM9"], transport="J9"), ["COM9"])
        with self.assertRaisesRegex(ValueError, "J9"):
            bench.select_ports([j9, j20], ["COM20"], transport="J9")
        self.assertIn("--transport", runner.TESTS["4"][1])

        board = SimulatedBoard("LISTENER", True)
        output = io.StringIO()
        with (patch.object(bench, "open_serial_port", return_value=board),
              patch.object(scan, "sleep"), redirect_stdout(output)):
            self.assertEqual(bench.benchmark(None, ["COM9"], 1, 20, {"IMU": 24}, transport="J9"), 0)
        self.assertTrue(any(command.startswith("UARTTEST 1 20 ") for command in board.commands))
        self.assertFalse(any(command.startswith("USBTEST ") for command in board.commands))
        self.assertEqual((board.app, board.sync_master), ("LISTENER", True))
        self.assertIn("J9 포트 1개", output.getvalue())

    def test_j9_auto_switch_uses_j20_and_restores_original_mode(self):
        board = SimulatedBoard("LISTENER", True)
        board.route = "J20"
        ports = {name: SimulatedPort(board, name) for name in ("J9", "J20")}
        detected = [
            SimpleNamespace(device="J9", vid=0x1366, pid=0x0105, serial_number="000760144486"),
            SimpleNamespace(device="J20", vid=0x1915, pid=0x520F, serial_number="EE6079B561E6"),
        ]
        modules = {
            "serial": SimpleNamespace(),
            "serial.tools": SimpleNamespace(list_ports=SimpleNamespace(comports=lambda: detected)),
        }
        output = io.StringIO()
        with (patch.dict(bench.sys.modules, modules),
              patch.object(bench, "load_serial_map", return_value=(
                  {("PI4", "RX2"): ("760144486", "EE6079B561E6")}, {},
              )),
              patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: ports[port]),
              patch.object(bench, "COMMAND_TIMEOUT", 0.02), patch.object(scan, "sleep"),
              redirect_stdout(output)):
            self.assertEqual(bench.main(["--transport", "J9", "--port", "J9", "--seconds", "1"]), 0)

        self.assertEqual((board.route, board.app, board.sync_master), ("J20", "LISTENER", True))
        commands = ports["J20"].commands
        self.assertLess(commands.index("STOP"), commands.index("UART 1"))
        self.assertLess(commands.index("UART 0"), commands.index("LISTENER"))
        self.assertEqual(commands.count("UART 1"), 1)
        self.assertEqual(commands.count("UART 0"), 1)
        self.assertTrue(any(command.startswith("UARTTEST 1 0 ") for command in ports["J9"].commands))
        self.assertTrue(all(port.closed for port in ports.values()))
        self.assertIn("J20 → J9 출력 전환 확인", output.getvalue())

    def test_j9_auto_switch_cleans_up_when_j9_confirmation_is_lost(self):
        board = SimulatedBoard("SIMPLETX")
        board.route = "J20"
        j20 = SimulatedPort(board, "J20")
        j9 = SimulatedPort(board, "J9")
        with (patch.object(bench, "open_serial_port", side_effect=[j9, j20]),
              patch.object(j9, "write", side_effect=len),
              patch.object(bench, "COMMAND_TIMEOUT", 0.02), patch.object(scan, "sleep"),
              patch.object(bench, "measure_together") as measure, redirect_stdout(io.StringIO())):
            with self.assertRaisesRegex(bench.ModeChangeError, "J20 → J9 출력 전환 실패"):
                bench.benchmark(None, ["J9"], 1, 0, {}, transport="J9", j20_ports={"J9": "J20"})

        measure.assert_not_called()
        self.assertEqual((board.route, board.app), ("J20", "SIMPLETX"))
        self.assertEqual([cmd for cmd in j20.commands if cmd.startswith("UART ")], ["UART 1", "UART 0"])

    def test_j9_auto_switch_leaves_existing_j9_route_unchanged(self):
        board = SimulatedBoard("SIMPLETX")
        output = io.StringIO()
        with (patch.object(bench, "open_serial_port", return_value=board) as open_port,
              patch.object(scan, "sleep"), redirect_stdout(output)):
            self.assertEqual(bench.benchmark(None, ["J9"], 1, 0, {}, transport="J9",
                                             j20_ports={"J9": "J20"}), 0)

        open_port.assert_called_once_with(None, "J9", timeout=0.05, write_timeout=1)
        self.assertFalse(any(command.startswith("UART ") for command in board.commands))
        self.assertEqual(board.app, "SIMPLETX")

    def test_j9_auto_switch_pairs_only_unambiguous_registered_serials(self):
        j9 = SimpleNamespace(device="COM9", vid=0x1366, pid=0x0105, serial_number="000760197764")
        j20 = SimpleNamespace(device="COM20", vid=0x1915, pid=0x520F, serial_number="c9271905ee87")
        entry = ("760197764", "C9271905EE87")
        registered = {("PI4", "TAG"): entry, ("PI5", "TAG"): (entry[0], "")}

        self.assertEqual(bench.registered_j20_ports([j9, j20], registered), {"COM9": "COM20"})
        self.assertEqual(bench.registered_j20_ports([j9], registered), {})
        duplicate = SimpleNamespace(**{**vars(j20), "device": "COM21"})
        self.assertEqual(bench.registered_j20_ports([j9, j20, duplicate], registered), {})
        for conflicting in (("760144486", entry[1]), (entry[0], "EE6079B561E6")):
            with self.subTest(conflicting=conflicting):
                self.assertEqual(bench.registered_j20_ports(
                    [j9, j20], {**registered, ("PI4", "RX2"): conflicting},
                ), {})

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

                def fail_one(connection, seconds, rate, *, transport):
                    if timed_out and connection is boards["COM1"]:
                        raise TimeoutError("test timeout")
                    capture, elapsed, cpu = original_measure(connection, seconds, rate, transport=transport)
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

    def test_j9_baud_sweep_restores_baud_between_trials_and_records_csv(self):
        presets = (28800, 31250, 38400, 56000, 57600, 76800, 115200, 230400, 250000, 460800, 921600)
        self.assertTrue(set(presets).issubset(bench.J9_BAUDRATES))
        board = SimulatedBoard("LISTENER", True)
        output = io.StringIO()
        with (TemporaryDirectory() as tmp, patch.object(bench, "RESULT_DIR", Path(tmp)),
              patch.object(bench, "open_serial_port", return_value=board),
              patch.object(scan, "sleep"), redirect_stdout(output)):
            result = bench.benchmark(None, ["COM9"], 1, 0, {}, transport="J9",
                                     baud_sweep=presets)
            with next(Path(tmp).glob("j9_*.csv")).open(encoding="utf8", newline="") as log:
                rows = list(csv.DictReader(log))

        self.assertEqual(result, 0)
        self.assertEqual([row["baudrate"] for row in rows], list(map(str, presets)))
        self.assertEqual([row["requested_kb_s"] for row in rows], [""] * len(presets))
        expected_changes = []
        for preset in presets:
            if preset != bench.BAUD:
                expected_changes.extend((preset, bench.BAUD))
        self.assertEqual(board.baud_changes, expected_changes)
        self.assertEqual((board.app, board.sync_master), ("LISTENER", True))
        self.assertIn("요청 921,600 baud", output.getvalue())

    def test_j9_baud_returns_host_to_baseline_when_reply_is_lost(self):
        board = SimulatedBoard("NONE")
        read = board.read

        def drop_measurement(size):
            if board.baudrate != bench.BAUD:
                raise OSError("lost simulated link")
            return read(size)

        with (patch.object(board, "read", side_effect=drop_measurement),
              patch.object(bench, "sleep") as wait):
            with self.assertRaisesRegex(OSError, "lost simulated link"):
                bench.measure(board, 1, 0, transport="J9", baudrate=250000)
        self.assertEqual(board.baud_changes, [250000, 230400])
        wait.assert_called_once()

    def test_baud_sweep_requires_j9_transport(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            bench.main(["--baud-sweep", "230400", "250000"])

    def test_rate_converts_decimal_kilobytes_to_whole_blocks(self):
        cases = (("0", 0), ("0.512", 1), ("99.999", 195), ("100", 195),
                 ("4194.304", 8192), ("5000", 9765), ("2199023255.040", 2**32 - 1))
        for value, expected in cases:
            with self.subTest(value=value):
                self.assertEqual(bench.blocks_per_second(value), expected)
        for invalid in ("NaN", "inf", "-1", "0.511", "2199023255.552", "abc"):
            with self.subTest(invalid=invalid), self.assertRaises(ArgumentTypeError):
                bench.blocks_per_second(invalid)

    def test_sweep_converts_each_requested_rate_without_overshooting_end(self):
        plan = bench.sweep_rates(Decimal("1.5"), Decimal("3"), Decimal("0.6"))
        self.assertEqual(list(bench.sweep_trials(plan)),
                         [(Decimal("1.5"), 2), (Decimal("2.1"), 4), (Decimal("2.7"), 5)])
        for invalid in (("0", "4", "1"), ("4", "1", "1"), ("1", "4", "0.511")):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                bench.sweep_rates(*map(Decimal, invalid))

    def test_sweep_records_port_loss_and_continues_then_restores_modes(self):
        boards = {"COM1": SimulatedBoard("LISTENER", True), "COM2": SimulatedBoard("SIMPLETX")}
        sweep = bench.sweep_rates(Decimal("10"), Decimal("30"), Decimal("10"))
        original_measure = bench.measure
        _, middle, last = [rate for _, rate in bench.sweep_trials(sweep)]
        output = io.StringIO()

        def lose_one(connection, seconds, rate, *, transport):
            capture, elapsed, cpu = original_measure(connection, seconds, rate, transport=transport)
            if rate == middle:
                if connection is boards["COM1"]:
                    capture.result = (2, 1000, 20)
            elif rate == last:
                capture.result = (1, 1100, 0)
            if connection is boards["COM1"]:
                capture.finished, elapsed = 4, 2
            else:
                capture.finished, elapsed = 5, 1
            return capture, elapsed, cpu

        with (TemporaryDirectory() as tmp, patch.object(bench, "RESULT_DIR", Path(tmp)),
              patch.object(bench, "open_serial_port", side_effect=lambda serial, port, **kw: boards[port]),
              patch.object(bench, "measure", side_effect=lose_one), patch.object(scan, "sleep"),
              redirect_stdout(output)):
            result = bench.benchmark(None, list(boards), 1, 0, {}, sweep=sweep,
                                     device_names={"COM1": "PI4-RX1"})
            with next(Path(tmp).glob("j20_*.csv")).open(encoding="utf-8", newline="") as log:
                rows = list(csv.DictReader(log))

        self.assertEqual(result, 1)
        self.assertEqual(len(rows), 6)
        self.assertEqual([row["device_name"] for row in rows], ["PI4-RX1", ""] * 3)
        self.assertEqual([row["aggregate_rx_mb_s"] for row in rows], ["0.000341", "", "", "", "0.000341", ""])
        self.assertIn("동시 합산 · 1,024 B · 0.000341 MB/s", output.getvalue())
        failed, peer = rows[2:4]
        self.assertEqual((failed["requested_kb_s"], failed["applied_kb_s"]), ("20", "19.968"))
        self.assertEqual((failed["lost_blocks"], failed["lost_bytes"], failed["loss_pct"]), ("1", "512", "50.000000"))
        self.assertEqual((failed["port_status"], failed["trial_status"]), ("failed", "failed"))
        self.assertEqual((peer["port_status"], peer["trial_status"]), ("passed", "failed"))
        self.assertEqual((failed["tx_mb_s"], failed["queue_waits"]), ("0.001024", "20"))
        self.assertIn("유실률 50.000000%", output.getvalue())
        top = output.getvalue().split("무손실 최고 실측값", 1)[1]
        self.assertIn("[COM1] 송신 0.000512 MB/s", top)
        self.assertIn("[COM2] 송신 0.000512 MB/s", top)
        self.assertEqual(top.count("요청 10 KB/s"), 2)
        self.assertEqual((rows[4]["requested_kb_s"], rows[4]["trial_status"]), ("30", "passed"))
        self.assertEqual((boards["COM1"].app, boards["COM1"].sync_master, boards["COM2"].app),
                         ("LISTENER", True, "SIMPLETX"))
        self.assertEqual([board.commands.count("STOP") for board in boards.values()], [1, 1])

    def test_sweep_saves_error_without_inventing_loss_and_stops_later_rates(self):
        board = SimulatedBoard("SIMPLETX")
        sweep = bench.sweep_rates(Decimal("10"), Decimal("30"), Decimal("10"))
        with (TemporaryDirectory() as tmp, patch.object(bench, "RESULT_DIR", Path(tmp)),
              patch.object(bench, "open_serial_port", return_value=board),
              patch.object(bench, "measure", side_effect=TimeoutError("no END")) as measure,
              patch.object(scan, "sleep"), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO())):
            result = bench.benchmark(None, ["COM9"], 1, 0, {}, transport="J9", sweep=sweep)
            with next(Path(tmp).glob("j9_*.csv")).open(encoding="utf-8", newline="") as log:
                rows = list(csv.DictReader(log))

        self.assertEqual(result, 1)
        measure.assert_called_once()
        self.assertEqual(len(rows), 1)
        self.assertEqual((rows[0]["port_status"], rows[0]["lost_blocks"], rows[0]["error"]), ("error", "", "no END"))
        self.assertEqual(board.app, "SIMPLETX")

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is optional")
    def test_offline_plot_uses_existing_csv_and_skips_unknown_loss(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            path = Path(tmp) / "sweep.csv"
            path.write_text(
                "port,tx_mb_s,rx_mb_s,loss_pct\n"
                "/dev/ttyACM1,0.100,0.100,0\n"
                "/dev/ttyACM2,0.140,0.129,8\n"
                "/dev/ttyACM3,,,\n",
                encoding="utf8",
            )
            self.assertEqual(bench.main(["--plot-csv", str(path)]), 0)
            png = path.with_suffix(".png").read_bytes()
            self.assertEqual(png[:8], b"\x89PNG\r\n\x1a\n")
            self.assertGreater(len(png), 2000)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_plot_compares_requested_and_measured_tx_in_kb_s(self):
        from matplotlib.figure import Figure

        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "sweep.csv"
            path.write_text(
                "port,requested_kb_s,tx_mb_s,rx_mb_s,loss_pct\n"
                "/dev/ttyACM1,100,0.0625,0.062,1\n"
                "/dev/ttyACM2,40,0.03125,,\n"
                "/dev/ttyACM1,50,0.050,0.050,0\n"
                "/dev/ttyACM3,200,,,\n",
                encoding="utf8",
            )
            with patch.object(Figure, "savefig", autospec=True, side_effect=Figure.savefig) as savefig:
                image = bench.save_sweep_plot(path)
            self.assertTrue(image.is_file())

        tx_loss, rx_loss, combined_axis, rate_axis = savefig.call_args.args[0].axes
        self.assertEqual(len(combined_axis.lines), 0)
        first, second, ideal = rate_axis.lines
        self.assertEqual((list(first.get_xdata()), list(first.get_ydata())), ([50, 100], [50, 62.5]))
        self.assertEqual((list(second.get_xdata()), list(second.get_ydata())), ([40], [31.25]))
        self.assertEqual(list(ideal.get_xdata()), list(ideal.get_ydata()))
        self.assertEqual(ideal.get_linestyle(), "--")
        self.assertEqual(rate_axis.get_xlim(), rate_axis.get_ylim())
        self.assertEqual(first.get_color(), tx_loss.lines[0].get_color())
        self.assertEqual(first.get_color(), rx_loss.lines[0].get_color())
        self.assertEqual(len(tx_loss.lines), 1)
        self.assertEqual(len(rx_loss.lines), 1)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_plot_has_combined_loss_and_device_legends_in_all_panels(self):
        from matplotlib.figure import Figure

        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "sweep.csv"
            path.write_text(
                "port,device_name,requested_kb_s,tx_mb_s,rx_mb_s,loss_pct,sent_blocks,lost_blocks\n"
                "COM1,PI4-RX1,100,0.09,0.09,0,100,0\n"
                "COM2,,100,0.08,0.072,10,300,30\n"
                "COM1,PI4-RX1,50,0.05,0.05,0,100,0\n"
                "COM2,,50,0.049,0.049,0,100,0\n"
                "COM1,PI4-RX1,200,0.13,0.13,0,100,0\n"
                "COM2,,200,,,,,\n",
                encoding="utf8",
            )
            with patch.object(Figure, "savefig", autospec=True, side_effect=Figure.savefig) as savefig:
                bench.save_sweep_plot(path)

        axes = savefig.call_args.args[0].axes
        self.assertEqual([axis.get_title() for axis in axes], [
            "Measured TX vs. block loss", "Measured RX vs. block loss",
            "Combined TX vs. block loss", "Requested vs. measured TX",
        ])
        self.assertEqual([axis.get_subplotspec().get_geometry()[:2] for axis in axes], [(2, 2)] * 4)
        for axis in axes:
            self.assertEqual([item.get_text() for item in axis.get_legend().get_texts()][:2],
                             ["PI4-RX1", "COM2"])
        combined, = axes[2].lines
        self.assertEqual([round(value, 3) for value in combined.get_xdata()], [0.099, 0.170])
        self.assertEqual(list(combined.get_ydata()), [0, 7.5])

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is not installed")
    def test_baud_plot_compares_measured_tx_with_nominal_uart_limit(self):
        from matplotlib.figure import Figure

        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "j9.csv"
            path.write_text(
                "port,baudrate,tx_mb_s,rx_mb_s,loss_pct,sent_blocks,lost_blocks\n"
                "COM1,250000,0.025,0.025,0,100,0\n"
                "COM1,230400,0.023,0.023,0,100,0\n",
                encoding="utf8",
            )
            with patch.object(Figure, "savefig", autospec=True, side_effect=Figure.savefig) as savefig:
                bench.save_sweep_plot(path)

        axis = savefig.call_args.args[0].axes[3]
        measured, nominal = axis.lines
        self.assertEqual(axis.get_xlabel(), "UART baud rate")
        self.assertEqual(axis.xaxis.get_major_formatter()(230400), "230,400")
        self.assertEqual(axis.xaxis.get_major_formatter()(1000000), "1,000,000")
        self.assertIn("100,000", [label.get_text() for label in axis.get_xticklabels()])
        self.assertEqual(list(measured.get_xdata()), [230400, 250000])
        self.assertEqual(list(measured.get_ydata()), [23, 25])
        self.assertAlmostEqual(nominal.get_ydata()[-1], nominal.get_xdata()[-1] / 10_000)
        self.assertEqual(nominal.get_label(), "Nominal 8N1 limit")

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
        self.assertEqual(runner.selection("ALL"), ["1", "2", "3", "4", "5", "6"])
        with self.assertRaises(ValueError):
            runner.selection("7")

    def test_runner_forwards_options_to_one_bandwidth_test(self):
        options = ["--port", "COM4", "--seconds", "5"]
        with (patch.object(runner.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as run,
              redirect_stdout(io.StringIO())):
            self.assertEqual(runner.main(["4", "--", *options]), 0)
        command, = run.call_args.args
        self.assertEqual(command[-7:], ["tests/hardware/usb_bandwidth.py", *options, "--transport", "J9"])

        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            runner.main(["1,4", "--", *options])
        self.assertEqual(error.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
