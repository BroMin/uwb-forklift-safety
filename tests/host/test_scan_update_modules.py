import io
import json
import re
import sys
from subprocess import TimeoutExpired
import unittest
from contextlib import nullcontext, redirect_stdout
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

import scan_update_modules as diagnose


class MockBoard:
    def __init__(self, app="SIMPLETX", apps=("LISTENER", "SIMPLETX")):
        self.app = app
        self.apps = list(apps)
        self.commands = []
        self.pending = None
        self.sync_master = False
        self.ignore_stop = False
        self.ignore_sync = False
        self.output = b""

    @property
    def in_waiting(self):
        return len(self.output)

    def open(self):
        pass

    def close(self):
        pass

    def read(self, size):
        if not self.output:
            raise AssertionError("Missing mock command response")
        data, self.output = self.output[:size], self.output[size:]
        return data

    def write(self, data):
        command = data.decode("ascii").rstrip("\r")
        self.commands.append(command)
        if command == "STAT":
            payload = (b'{"Info":{\r\n"Device":"DWM3001CDK",\r\n"Current App":'
                       + json.dumps(self.app).encode() + b',\r\n"Apps":'
                       + json.dumps(self.apps).encode() + b'}}')
            self.output += b'STAT\rJS%04X' % len(payload) + payload + b'\r\n'
            if self.pending:
                self.app, self.pending = self.pending, None
        elif command == "STOP":
            if not self.ignore_stop:
                self.pending = "NONE"
        elif command in self.apps:
            if self.app != "NONE":
                raise AssertionError("App start sent before confirming idle")
            self.pending = command
        elif command.startswith("SYNCM"):
            if self.app != "LISTENER":
                raise AssertionError("SYNCM sent before confirming LISTENER")
            if " " in command and not self.ignore_sync:
                self.sync_master = command == "SYNCM 1"
            self.output += f"{command}\rSYNCM: {int(self.sync_master)}\r\n".encode()
        else:
            raise AssertionError(f"Unexpected command {command}")


class ModeChangeTests(unittest.TestCase):
    args = SimpleNamespace(baud=230400, timeout=0.5)
    module = diagnose.Result("COM3", app="SIMPLETX", device="DWM3001CDK")

    def set_mode(self, board, choice):
        now = 0.0

        def advance(duration):
            nonlocal now
            now += duration

        serial = SimpleNamespace(Serial=lambda **options: board)
        with patch.object(diagnose, "monotonic", lambda: now), patch.object(diagnose, "sleep", advance):
            diagnose.set_mode(serial, self.module, diagnose.MODE_CHOICES[choice], self.args)

    def test_polls_through_idle_before_starting_and_verifying_sync_master(self):
        board = MockBoard()
        self.set_mode(board, "2")
        self.assertEqual(board.commands, [
            "STAT", "STOP", "STAT", "STAT", "LISTENER", "STAT", "STAT", "SYNCM", "SYNCM 1", "SYNCM",
        ])
        self.assertTrue(board.sync_master)

    def test_leaves_an_existing_listener_running_when_disabling_sync_master(self):
        board = MockBoard(app="LISTENER")
        board.sync_master = True
        self.set_mode(board, "1")
        self.assertEqual(board.commands, ["STAT", "SYNCM", "SYNCM 0", "SYNCM"])
        self.assertFalse(board.sync_master)

    def test_switches_from_listener_to_tag_or_idle(self):
        for choice, app in (("3", "SIMPLETX"), ("4", "NONE")):
            with self.subTest(app=app):
                board = MockBoard(app="LISTENER")
                self.set_mode(board, choice)
                self.assertEqual(board.app, app)
                self.assertEqual(board.commands.count("STOP"), 1)
                self.assertNotIn("SYNCM", board.commands)

    def test_never_starts_an_app_when_stop_cannot_be_verified(self):
        board = MockBoard()
        board.ignore_stop = True
        with self.assertRaisesRegex(diagnose.ModeChangeError, "STOP"):
            self.set_mode(board, "1")
        self.assertEqual(set(board.commands), {"STAT", "STOP"})

    def test_leaves_the_current_app_running_when_target_is_unsupported(self):
        board = MockBoard(apps=("SIMPLETX",))
        with self.assertRaisesRegex(diagnose.ModeChangeError, "LISTENER"):
            self.set_mode(board, "2")
        self.assertEqual(board.commands, ["STAT"])

    def test_reports_a_sync_mismatch_after_app_confirmation(self):
        board = MockBoard(app="LISTENER")
        board.ignore_sync = True
        with self.assertRaisesRegex(diagnose.ModeChangeError, "동기 마스터"):
            self.set_mode(board, "2")
        self.assertEqual(board.commands, ["STAT", "SYNCM", "SYNCM 1"])

    def test_all_skips_unresponsive_and_replaced_ports(self):
        serial = SimpleNamespace(SerialException=OSError)
        second_module = diagnose.Result("COM6", app="LISTENER", device="DWM3001CDK")
        results = [self.module, diagnose.Result("COM4", problem="STAT 응답 없음"),
                   diagnose.Result("COM5", "old-serial", app="LISTENER", device="DWM3001CDK"), second_module]
        ports = SimpleNamespace(comports=lambda: [SimpleNamespace(device="COM5", serial_number="new-serial")])
        with (patch("builtins.input", side_effect=["ALL", "3"]),
              patch.object(diagnose, "set_mode") as set_mode,
              redirect_stdout(io.StringIO()) as output):
            self.assertEqual(diagnose.configure_modules(serial, ports, results, self.args), 1)
        self.assertEqual([call.args[1] for call in set_mode.call_args_list], [self.module, second_module])
        self.assertTrue(all(call.args[2] == diagnose.MODE_CHOICES["3"] for call in set_mode.call_args_list))
        self.assertIn("[3] COM5 | 전환 실패", output.getvalue())

    def test_enter_at_mode_prompt_cancels_without_setting(self):
        with (patch("builtins.input", side_effect=["1", ""]),
              patch.object(diagnose, "set_mode") as set_mode,
              redirect_stdout(io.StringIO())):
            self.assertIsNone(diagnose.configure_modules(None, None, [self.module], self.args))
        set_mode.assert_not_called()

    def test_scan_only_prints_one_line_per_module_and_skips_the_prompt(self):
        list_ports = SimpleNamespace(comports=lambda: [])
        modules = {"serial": SimpleNamespace(), "serial.tools": SimpleNamespace(list_ports=list_ports)}
        master = diagnose.Result("COM5", app="LISTENER", sync_master=True)
        master.traffic.tx = 125
        master.traffic.rx[2] = 31
        results = {"COM3": self.module, "COM4": diagnose.Result("COM4", app="NONE"), "COM5": master}
        argv = ["scan_update_modules.py", "--port", "COM3", "--port", "COM4", "--port", "COM5", "--scan-only"]
        with (patch.dict(sys.modules, modules),
              patch.object(sys, "argv", argv),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: results[row.port]),
              patch("builtins.input") as prompt,
              redirect_stdout(io.StringIO()) as output):
            self.assertEqual(diagnose.main(), 0)
        prompt.assert_not_called()
        fields = [" | ".join(field.strip() for field in line.split(" | "))
                  for line in output.getvalue().splitlines()[1:]]
        self.assertEqual(fields, [
            "[1]: N/A | J9S/N: N/A | J20S/N: N/A | COM3 | SIMPLETX (태그) | 정상 작동 중",
            "[2]: N/A | J9S/N: N/A | J20S/N: N/A | COM4 | NONE (대기) | 통신 정상",
            "[3]: N/A | J9S/N: N/A | J20S/N: N/A | COM5 | LISTENER (앵커, 동기 마스터 켜짐) | 정상 작동 중",
        ])

    def test_terminal_status_colours_follow_uwb_activity_and_errors(self):
        master = diagnose.Result("COM3", app="LISTENER", sync_master=True)
        master.traffic.tx = 125
        anchor = diagnose.Result("COM4", app="LISTENER", sync_master=False)
        anchor.traffic.rx[1] = 125
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan([master, anchor]), 230400)
            master.traffic.tx_timeouts = 1
            anchor.traffic.rx.clear()
            diagnose.print_scan(diagnose.Scan([master, anchor]), 230400)
        statuses = [line.rsplit(" | ", 1)[1] for line in output.getvalue().splitlines() if line.startswith("[")]
        self.assertEqual(statuses, ["\x1b[32m정상 작동 중\x1b[0m"] * 2
                         + ["\x1b[33m통신 정상 · UWB 미확인\x1b[0m"] * 2)

    def test_native_usb_retries_initial_stat_within_the_original_timeout(self):
        row = diagnose.Result("COM4", native_usb=True, j20_serial="C9271905EE87")
        reader = SimpleNamespace(query=Mock(side_effect=[False, True]), app="NONE",
                                 info={"Device": "DWM3001CDK"})
        with (patch.object(diagnose, "open_reader", return_value=nullcontext(reader)),
              patch.object(diagnose, "monotonic", side_effect=[10.0, 10.5, 10.5, 10.5])):
            result = diagnose.probe(SimpleNamespace(SerialException=OSError), row,
                                    SimpleNamespace(timeout=1.0, seconds=0.0))
        self.assertEqual(reader.query.call_args_list, [call(b"STAT", "info", 0.5), call(b"STAT", "info", 0.5)])
        self.assertEqual(diagnose.result_fields(1, result, False, False)[-1], "통신 정상")
        self.assertEqual(diagnose.result_fields(2, diagnose.Result("COM5"), False, False)[-1], "통신 미확인")

    def test_scan_aligns_long_codes_and_korean_modes_with_terminal_colors(self):
        anchor = diagnose.Result("/dev/ttyACM1", app="NONE", codes=(("PI4", "RX1"),),
                                 j9_serial="000760197764", j20_serial="C9271905EE87")
        tag = diagnose.Result("/dev/ttyACM10", codes=(("PI4", "TAG"), ("PI5", "태그")),
                              j9_serial="000760145556", pairing_problem="시간 초과")
        unknown = diagnose.Result("COM3")
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan([anchor, tag, unknown]), 230400)

        rows = output.getvalue().splitlines()[1:]
        self.assertIn("\x1b[94mPI5\x1b[0m", rows[1])
        self.assertIn("짝 확인 실패", rows[1])

        def separator_positions(row):
            plain = re.sub(r"\x1b\[\d+m", "", row)
            return [match.start() + len(re.findall(r"[가-힣]", plain[:match.start()]))
                    for match in re.finditer(r"\|", plain)]

        self.assertEqual(len(separator_positions(rows[0])), 5)
        self.assertEqual(separator_positions(rows[0]), separator_positions(rows[1])[:5])
        self.assertEqual(separator_positions(rows[0]), separator_positions(rows[2]))


class InteractiveMenuTests(unittest.TestCase):
    args = SimpleNamespace(baud=230400)
    serial = SimpleNamespace(SerialException=OSError)
    list_ports = SimpleNamespace(comports=lambda: [])
    clear_screen = "\x1b[2J\x1b[H"

    def test_full_rescan_replaces_ports_and_mode_change_only_refreshes_status(self):
        old = diagnose.Result("COM3", app="NONE")
        new = diagnose.Result("COM6", app="NONE")
        changed = diagnose.Result("COM6", app="SIMPLETX")
        latest_scan = diagnose.Scan([new])
        output = io.StringIO()
        answers = iter(["2", "1", "1", "3", "q"])
        frames = []

        def answer(prompt):
            frames.append((prompt, output.getvalue().rsplit(self.clear_screen, 1)[-1]))
            return next(answers)

        with (patch.dict("os.environ", {"TERM": "xterm-256color"}),
              patch.object(sys.stdin, "isatty", return_value=True),
              patch.object(output, "isatty", return_value=True),
              patch.object(diagnose, "scan_modules", side_effect=[
                  diagnose.Scan([old]), latest_scan,
              ]) as scan,
              patch.object(diagnose, "refresh_serial_status", return_value=diagnose.Scan([changed])) as refresh,
              patch.object(diagnose, "set_mode") as set_mode,
              patch("builtins.input", side_effect=answer),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 0)

        self.assertEqual(scan.call_count, 2)
        refresh.assert_called_once_with(self.serial, self.list_ports, latest_scan, self.args)
        set_mode.assert_called_once_with(self.serial, new, diagnose.MODE_CHOICES["3"], self.args)
        self.assertIn("무엇을 하시겠어요?", frames[0][1])
        self.assertIn("COM3", frames[0][1])
        self.assertIn("COM6", frames[1][1])
        self.assertNotIn("COM3", frames[1][1])
        self.assertIn("전환 대상 [1] COM6", frames[3][1])
        self.assertNotIn("무엇을 하시겠어요?", frames[3][1])
        self.assertIn("COM6 | SIMPLETX (태그)", frames[4][1])
        self.assertNotIn("확인: SIMPLETX", frames[4][1])
        self.assertIn("무엇을 하시겠어요?", frames[4][1])
        self.assertNotIn("전환 대상", frames[4][1])
        self.assertTrue(output.getvalue().startswith("\x1b[?1049h"))
        self.assertTrue(output.getvalue().endswith("\x1b[?1049l"))

    def test_action_prompt_distinguishes_action_numbers_from_device_numbers(self):
        boards = [diagnose.Result(f"COM{index}", app="NONE") for index in range(1, 6)]
        output = io.StringIO()
        with (patch.object(diagnose, "scan_modules", return_value=diagnose.Scan(boards)),
              patch.object(diagnose, "refresh_serial_status", return_value=diagnose.Scan(boards)),
              patch.object(diagnose, "set_mode") as set_mode,
              patch("builtins.input", side_effect=["5", "1", "5", "3", "q"]) as prompt,
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 0)

        self.assertIn("작업 번호 [1/2]", prompt.call_args_list[0].args[0])
        self.assertIn("장치 번호 또는 all", prompt.call_args_list[2].args[0])
        self.assertIn("모드 번호 [1~4]", prompt.call_args_list[3].args[0])
        self.assertIn("장치 번호는 모드 변경에서 선택합니다.", output.getvalue())
        set_mode.assert_called_once_with(self.serial, boards[4], diagnose.MODE_CHOICES["3"], self.args)

    def test_cancelling_either_selection_returns_to_menu_without_rescan(self):
        board = diagnose.Result("COM3", app="NONE")
        output = io.StringIO()
        with (patch.object(diagnose, "scan_modules", return_value=diagnose.Scan([board])) as scan,
              patch.object(diagnose, "set_mode") as set_mode,
              patch("builtins.input", side_effect=["1", "", "1", "1", "", "q"]),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 0)

        scan.assert_called_once_with(self.serial, self.list_ports, self.args)
        set_mode.assert_not_called()
        self.assertEqual(output.getvalue().count("무엇을 하시겠어요?"), 3)
        self.assertNotIn("\x1b", output.getvalue())

    def test_failed_mode_change_refreshes_status_without_a_full_scan(self):
        board = diagnose.Result("COM3", app="NONE")
        output = io.StringIO()
        with (patch.dict("os.environ", {"TERM": "xterm-256color"}),
              patch.object(sys.stdin, "isatty", return_value=True),
              patch.object(output, "isatty", return_value=True),
              patch.object(diagnose, "scan_modules", return_value=diagnose.Scan([board])) as scan,
              patch.object(diagnose, "refresh_serial_status", return_value=diagnose.Scan([board])) as refresh,
              patch.object(diagnose, "set_mode", side_effect=diagnose.ModeChangeError("응답 없음")),
              patch("builtins.input", side_effect=["1", "1", "3", "q"]),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 1)

        self.assertEqual(scan.call_count, 1)
        self.assertEqual(refresh.call_count, 1)
        final_frame = output.getvalue().rsplit(self.clear_screen, 1)[-1]
        self.assertIn("COM3 | NONE (대기)", final_frame)
        self.assertIn("[1] COM3 | 전환 실패: 응답 없음", final_frame)


class PortPairingTests(unittest.TestCase):
    class SerialPort(SimpleNamespace):
        def __lt__(self, other):
            return self.device < other.device

    def test_status_refresh_reopens_only_the_same_usb_serial_on_its_new_port(self):
        anchor = diagnose.Result("COM3", "C9271905EE87", app="LISTENER", sync_master=True,
                                 native_usb=True, j9_serial="000760197764", j20_serial="C9271905EE87")
        anchor.traffic.tx = 12
        disconnected = diagnose.Result("COM4", "EE6079B561E6", app="NONE",
                                        native_usb=True, j20_serial="EE6079B561E6")
        ports = SimpleNamespace(comports=lambda: [
            self.SerialPort(device="COM3", vid=0x1915, pid=0x520F, serial_number="D23412345678"),
            self.SerialPort(device="COM4", vid=0x1366, pid=0x0105, serial_number="EE6079B561E6"),
            self.SerialPort(device="COM7", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
        ])
        scan = diagnose.Scan([anchor, disconnected], warnings=["기존 경고"])
        with patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row) as probe:
            refreshed = diagnose.refresh_serial_status(None, ports, scan, None)
        same_board, unavailable = refreshed.results
        self.assertEqual((same_board.port, same_board.app, same_board.traffic.tx), ("COM7", "", 0))
        self.assertEqual(same_board.j9_serial, "000760197764")
        self.assertEqual((unavailable.port, unavailable.app), ("", ""))
        self.assertIn("다시 스캔 필요", unavailable.problem)
        self.assertEqual(refreshed.warnings, scan.warnings)
        self.assertEqual((anchor.port, anchor.traffic.tx), ("COM3", 12))
        probe.assert_called_once_with(None, same_board, None)

    def test_mixed_connections_use_ficr_and_only_probe_one_port_per_board(self):
        ports = SimpleNamespace(comports=lambda: [
            self.SerialPort(device="/dev/ttyACM0", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            self.SerialPort(device="/dev/ttyACM1", vid=0x1915, pid=0x520F, serial_number="c9271905ee87"),
            self.SerialPort(device="/dev/ttyACM2", vid=0x1915, pid=0x520F, serial_number="D23412345678"),
        ])
        words = {
            "760197764": "1905EE87 00000927",
            "760144486": "00000001 00000888",
        }

        def commander(executable, commands, **options):
            if commands[0] == "ShowEmuList USB":
                return "\n".join(f"S/N: {number}" for number in words)
            self.assertEqual(options["device"], "Cortex-M4")
            self.assertFalse(options["auto_connect"])
            self.assertEqual(options["timeout"], 3)
            self.assertEqual(commands, ["exec SetAllowStopMode = 0", "connect",
                                        "mem32 0x10000100 1", "mem32 0x100000A4 2", "exit"])
            return f"10000100 = 00052833\n100000A4 = {words[options['serial']]}\n"

        registry = {("PI4", "RX1"): ("760197764", ""),
                    ("PI4", "RX2"): ("760144486", "")}
        with (patch.object(diagnose, "load_serial_map", return_value=registry),
              patch.object(diagnose, "find_tool", return_value="JLinkExe"),
              patch.object(diagnose, "run_jlink", side_effect=commander),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row) as probe):
            scan = diagnose.scan_modules(None, ports, SimpleNamespace(port=None, verify_pairs=False))
        self.assertEqual(scan.warnings, [])
        self.assertEqual([(row.j9_serial, row.j20_serial, row.port, row.codes) for row in scan.results], [
            ("000760197764", "C9271905EE87", "/dev/ttyACM1", (("PI4", "RX1"),)),
            ("000760144486", "", "", (("PI4", "RX2"),)),
            ("", "D23412345678", "/dev/ttyACM2", ()),
        ])
        self.assertEqual([call.args[1].port for call in probe.call_args_list], ["/dev/ttyACM1", "/dev/ttyACM2"])
        self.assertTrue(all(call.args[1].native_usb for call in probe.call_args_list))

    def test_swd_failure_keeps_both_ports_separate(self):
        port = SimpleNamespace(device="COM4", vid=0x1915, pid=0x520F, serial_number="C9271905EE87")
        ports = SimpleNamespace(comports=lambda: [port])
        registry = {("PI4", "RX1"): ("760197764", "")}
        with (patch.object(diagnose, "load_serial_map", return_value=registry),
              patch.object(diagnose, "find_tool", return_value="JLinkExe"),
              patch.object(diagnose, "run_jlink", side_effect=["S/N: 760197764", "bad memory response"]),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row)):
            scan = diagnose.scan_modules(None, ports, SimpleNamespace(port=None, verify_pairs=False))
        j9, j20 = scan.results
        self.assertEqual((j9.j9_serial, j9.j20_serial), ("000760197764", ""))
        self.assertIn("FICR", j9.pairing_problem)
        self.assertEqual((j20.j9_serial, j20.j20_serial), ("", "C9271905EE87"))

    def test_registered_rx1_pairs_without_swd_and_other_j9s_stay_single(self):
        ports = SimpleNamespace(comports=lambda: [
            self.SerialPort(device="/dev/ttyACM0", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            self.SerialPort(device="/dev/ttyACM1", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
            self.SerialPort(device="/dev/ttyACM3", vid=0x1366, pid=0x0105, serial_number="000760144486"),
        ])
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87"),
                    ("PI4", "RX2"): ("760144486", "")}
        with (patch.object(diagnose, "load_serial_map", return_value=registry),
              patch.object(diagnose, "find_tool", return_value="JLinkExe"),
              patch.object(diagnose, "run_jlink", return_value="S/N: 760197764\nS/N: 760144486") as jlink,
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row)):
            scan = diagnose.scan_modules(None, ports, SimpleNamespace(port=None, verify_pairs=False))
        jlink.assert_called_once_with("JLinkExe", ["ShowEmuList USB", "exit"], timeout=3, quiet=True)
        rx1, rx2 = scan.results
        self.assertEqual((rx1.port, rx1.j9_serial, rx1.j20_serial, rx1.codes),
                         ("/dev/ttyACM1", "000760197764", "C9271905EE87", (("PI4", "RX1"),)))
        self.assertEqual((rx2.port, rx2.j20_serial, rx2.pairing_problem), ("/dev/ttyACM3", "", ""))

    def test_verifying_registered_pair_keeps_fallback_and_reports_last_timeout_output(self):
        ports = SimpleNamespace(comports=lambda: [
            self.SerialPort(device="COM3", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            self.SerialPort(device="COM4", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
        ])
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87")}
        timeout = TimeoutExpired(["JLinkExe", "-CommandFile", "/tmp/commands.jlink"], 3,
                                 output=b"J-Link>connect\nConnecting to target via SWD\n")
        with (patch.object(diagnose, "load_serial_map", return_value=registry),
              patch.object(diagnose, "find_tool", return_value="JLinkExe"),
              patch.object(diagnose, "run_jlink", side_effect=["S/N: 760197764", timeout]),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row)):
            scan = diagnose.scan_modules(None, ports, SimpleNamespace(port=None, verify_pairs=True))
        self.assertEqual(len(scan.results), 1)
        self.assertEqual(scan.results[0].j20_serial, "C9271905EE87")
        self.assertEqual(scan.results[0].pairing_problem,
                         "3초 시간 초과 · 마지막 출력 Connecting to target via SWD")

    def test_verified_address_takes_priority_over_wrong_registered_pair(self):
        ports = SimpleNamespace(comports=lambda: [
            self.SerialPort(device="COM3", vid=0x1366, pid=0x0105, serial_number="000760197764"),
            self.SerialPort(device="COM4", vid=0x1915, pid=0x520F, serial_number="C9271905EE87"),
            self.SerialPort(device="COM5", vid=0x1915, pid=0x520F, serial_number="D23412345678"),
        ])
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87")}
        with (patch.object(diagnose, "load_serial_map", return_value=registry),
              patch.object(diagnose, "find_tool", return_value="JLinkExe"),
              patch.object(diagnose, "run_jlink", return_value="S/N: 760197764"),
              patch.object(diagnose, "read_j20_serial", return_value="D23412345678"),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row)):
            scan = diagnose.scan_modules(None, ports, SimpleNamespace(port=None, verify_pairs=True))
        self.assertEqual([(row.j9_serial, row.j20_serial) for row in scan.results],
                         [("000760197764", "D23412345678"), ("", "C9271905EE87")])
        self.assertIn("J20 기록 C9271905EE87와 SWD로 확인한 D23412345678", scan.warnings[0])

    def test_conflicts_are_local_to_each_pi_group_and_render_in_red(self):
        data = {"PI4": {"RX1": {"J9": "000760197764", "J20": "C9271905EE87"}},
                "PI5": {"RX3": {"J9": "760197764", "J20": "C9271905EE87"}}}
        source = SimpleNamespace(name="usb_serial_numbers.json", read_text=lambda **kwargs: json.dumps(data))
        warnings = []
        serial_map = diagnose.load_serial_map(source, warnings)
        self.assertEqual(diagnose.matching_codes(serial_map, "760197764", "C9271905EE87", warnings),
                         (("PI4", "RX1"), ("PI5", "RX3")))
        self.assertEqual(warnings, [])

        data["PI4"]["RX2"] = {"J9": "760197764", "J20": "D11112345678"}
        serial_map = diagnose.load_serial_map(source, warnings)
        codes = diagnose.matching_codes(serial_map, "760197764", "C9271905EE87", warnings)
        row = diagnose.Result("COM4", j9_serial="000760197764", j20_serial="C9271905EE87", codes=codes)
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan([row], warnings), 230400)
        self.assertIn("[\x1b[94mPI4\x1b[0m]-[N/A]", output.getvalue())
        self.assertIn("[\x1b[94mPI5\x1b[0m]-[RX3]", output.getvalue())
        self.assertIn("\n\n\x1b[31m<S/N 충돌 경고>\x1b[0m\n", output.getvalue())
        self.assertIn("PI4-RX1, PI4-RX2에 중복 등록", output.getvalue())
        self.assertIn("J20 기록 D11112345678와 SWD로 확인한 C9271905EE87", output.getvalue())

    def test_native_usb_opens_with_dtr_and_j9_keeps_dtr_low(self):
        board = MockBoard()
        serial = SimpleNamespace(Serial=lambda **options: board)
        for native_usb in (True, False):
            with diagnose.open_reader(serial, "COM4", ModeChangeTests.args, native_usb=native_usb):
                self.assertIs(board.dtr, native_usb)


if __name__ == "__main__":
    unittest.main()
