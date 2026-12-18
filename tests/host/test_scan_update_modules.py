import io
import json
import re
import sys
import unittest
from contextlib import nullcontext, redirect_stdout
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from host import scan_update_modules as diagnose
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


class UsbPort(SimpleNamespace):
    def __init__(self, device, serial_number="", *, vid=0x1915, pid=0x520F):
        super().__init__(device=device, serial_number=serial_number, vid=vid, pid=pid)

    def __lt__(self, other):
        return self.device < other.device


class MockBoard:
    def __init__(self, app="SIMPLETX", apps=("LISTENER", "SIMPLETX")):
        self.app = app
        self.apps = list(apps)
        self.commands = []
        self.pending = None
        self.sync_master = False
        self.reports_sync_in_stat = False
        self.ignore_stop = False
        self.ignore_sync = False
        self.tag_mac = 300
        self.ignore_tag_write = False
        self.wrong_reply = {}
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
            sync_field = b""
            if self.reports_sync_in_stat and self.app == "LISTENER":
                sync_field = b',\r\n"Sync Master":' + json.dumps(self.sync_master).encode()
            payload = (b'{"Info":{\r\n"Device":"DWM3001CDK",\r\n"Current App":'
                       + json.dumps(self.app).encode() + b',\r\n"Apps":'
                       + json.dumps(self.apps).encode() + sync_field + b'}}')
            self.output += b'STAT\rJS%04X' % len(payload) + payload + b'\r\n'
            if self.pending:
                self.app, self.pending = self.pending, None
        elif command == "STOP":
            if not self.ignore_stop:
                self.pending = "NONE"
        elif command.startswith("TAGID") and self.app == "SIMPLETX":
            value = self.tag_mac
            if " " in command:
                value = int(command.split()[1])
                if not self.ignore_tag_write:
                    self.tag_mac = value
            self.output += f"{command}\rTAGID: {value}\r\n".encode()
        elif command in self.apps:
            if self.app != "NONE":
                raise AssertionError("App start sent before confirming idle")
            self.pending = command
        elif command.startswith(("IMURATE ", "SCHED ")) and self.app == "LISTENER":
            if data.count(b"\r") != 1:
                raise AssertionError("Expected one command terminator")
            key, value, *_ = command.split()
            if key == "SCHED" and not self.ignore_sync:
                self.sync_master = True
            self.output += f"{command}\r{key}: {self.wrong_reply.get(key, value)}\r\n".encode()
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
        ports = SimpleNamespace(comports=lambda: [UsbPort("COM3"), UsbPort("COM5", "new-serial"), UsbPort("COM6")])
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

    def test_comma_separated_selection_changes_each_valid_port_once_in_input_order(self):
        serial = SimpleNamespace(SerialException=OSError)
        results = [diagnose.Result(f"COM{index}", app="NONE") for index in range(1, 5)]
        ports = SimpleNamespace(comports=lambda: [UsbPort(row.port) for row in results])
        answers = ["1, 9", "1,,2", "all, 2", "3, 1, 2, 3", "4"]
        output = io.StringIO()
        with (patch("builtins.input", side_effect=answers),
              patch.object(diagnose, "set_mode") as set_mode,
              redirect_stdout(output)):
            result = diagnose.configure_modules(serial, ports, results, self.args, redraw=lambda: None)

        self.assertEqual(result, 0)
        self.assertEqual(set_mode.call_args_list, [
            call(serial, results[index], diagnose.MODE_CHOICES["4"], self.args) for index in (2, 0, 1)
        ])
        self.assertEqual(output.getvalue().count("목록 번호를 쉼표로 구분해"), 3)
        self.assertIn("전환 대상 [3] COM3, [1] COM1, [2] COM2", output.getvalue())

    def test_registered_mode_option_applies_each_serials_mode_and_skips_missing_or_conflicting_entries(self):
        data = {
            "PI4": {"RX1": {"J20": "C9271905EE87", "MODE": "SYNC_MASTER"},
                    "RX2": {"J20": "EE6079B561E6", "MODE": "LISTENER"},
                    "RX3": {"J20": "E914A9383573"},
                    "TAG": {"J20": "C3C960C24C28", "MODE": "SIMPLETX"}},
            "PI5": {"TAG": {"J20": "C3C960C24C28", "MODE": "NONE"}},
        }
        source = SimpleNamespace(name="usb_serial_numbers.json", read_text=lambda **kwargs: json.dumps(data))
        results = [diagnose.Result(f"COM{index}", serial_number, app="NONE")
                   for index, serial_number in enumerate(("c9271905ee87", "EE6079B561E6",
                                                         "E914A9383573", "C3C960C24C28"), 1)]
        ports = SimpleNamespace(comports=lambda: [UsbPort(row.port, row.serial_number) for row in results])
        serial = SimpleNamespace(SerialException=OSError)
        args = SimpleNamespace(port=None)
        with (patch.object(diagnose, "SERIAL_MAP", source),
              patch.object(diagnose, "probe_rows", return_value=results)):
            scan = diagnose.scan_modules(serial, ports, args)
        self.assertTrue(any("서로 다른 MODE" in warning for warning in scan.warnings))

        report = Mock()
        config = parse_run_config(DEFAULT_RUN_CONFIG)
        with (patch("builtins.input", side_effect=["all", "5"]),
              patch.object(diagnose, "load_run_config", return_value=config) as load,
              patch.object(diagnose, "set_mode") as set_mode, redirect_stdout(io.StringIO())):
            status = diagnose.configure_modules(serial, ports, scan.results, args,
                                                registered_modes=scan.registered_modes, report=report)

        self.assertEqual(status, 0)
        self.assertEqual(set_mode.call_args_list, [
            call(serial, results[0], ("LISTENER", True), args, config=config),
            call(serial, results[1], ("LISTENER", False), args, config=config),
        ])
        load.assert_called_once_with()
        report.assert_has_calls([call(f"[{index}] COM{index} | 적용 가능한 등록 MODE 없음")
                                 for index in (3, 4)])

    def test_scan_only_prints_one_line_per_module_and_skips_the_prompt(self):
        list_ports = SimpleNamespace(comports=lambda: [UsbPort("COM3"), UsbPort("COM4"), UsbPort("COM5")])
        modules = {"serial": SimpleNamespace(), "serial.tools": SimpleNamespace(list_ports=list_ports)}
        master = diagnose.Result("COM5", app="LISTENER", sync_master=True)
        master.traffic.tx = 125
        master.traffic.rx[2] = 31
        master.traffic.blinks[2] = 31
        tag = diagnose.Result("COM3", app="SIMPLETX", tag_mac=2)
        results = {"COM3": tag, "COM4": diagnose.Result("COM4", app="NONE"), "COM5": master}
        argv = ["scan_update_modules.py", "--port", "COM3", "--port", "COM4", "--port", "COM5", "--scan-only"]
        with (patch.dict(sys.modules, modules),
              patch.object(sys, "argv", argv),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: results[row.port]),
              patch("builtins.input") as prompt,
              redirect_stdout(io.StringIO()) as output):
            self.assertEqual(diagnose.main(), 0)
        prompt.assert_not_called()
        fields = [" | ".join(field.strip() for field in line.split(" | "))
                  for line in output.getvalue().splitlines() if line.startswith("[")]
        self.assertEqual(fields, [
            "[1]: N/A | S/N: N/A | COM3 | SIMPLETX (태그) MAC 2 (등록 없음) | 정상 작동 중",
            "[2]: N/A | S/N: N/A | COM4 | NONE (대기) | 통신 정상",
            "[3]: N/A | S/N: N/A | COM5 | LISTENER (앵커, 동기 마스터 켜짐) | 정상 작동 중",
        ])

    def test_terminal_status_colours_follow_uwb_activity_and_errors(self):
        master = diagnose.Result("COM3", app="LISTENER", sync_master=True)
        master.traffic.tx = 125
        anchor = diagnose.Result("COM4", app="LISTENER", sync_master=False)
        anchor.traffic.rx[1] = 125
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan([master, anchor]))
            master.traffic.tx_timeouts = 1
            anchor.traffic.rx.clear()
            diagnose.print_scan(diagnose.Scan([master, anchor]))
        statuses = [line.rsplit(" | ", 1)[1] for line in output.getvalue().splitlines() if line.startswith("[")]
        self.assertEqual(statuses, ["\x1b[32m정상 작동 중\x1b[0m"] * 2
                         + ["\x1b[33m통신 정상 · UWB 미확인\x1b[0m"] * 2)

    def test_native_usb_retries_initial_stat_within_the_original_timeout(self):
        row = diagnose.Result("COM4", "C9271905EE87")
        reader = SimpleNamespace(query=Mock(side_effect=[False, True]), app="NONE",
                                 info={"Device": "DWM3001CDK"})
        with (patch.object(diagnose, "open_reader", return_value=nullcontext(reader)),
              patch.object(diagnose, "monotonic", side_effect=[10.0, 10.5, 10.5, 10.5])):
            result = diagnose.probe(SimpleNamespace(SerialException=OSError), row,
                                    SimpleNamespace(timeout=1.0, seconds=0.0))
        self.assertEqual(reader.query.call_args_list, [call(b"STAT", "info", 0.5), call(b"STAT", "info", 0.5)])
        self.assertEqual(diagnose.result_fields(1, result, False, False)[-1], "통신 정상")
        self.assertEqual(diagnose.result_fields(2, diagnose.Result("COM5"), False, False)[-1], "통신 미확인")

    def test_scan_accepts_stat_during_uwb_observation(self):
        row = diagnose.Result("COM4", "C9271905EE87")
        reader = SimpleNamespace(query=Mock(side_effect=[False, False, True, False]), info=None,
                                 app="LISTENER", sync_master=True, send=Mock())

        def receive_late_stat():
            reader.info = {"Device": "DWM3001CDK", "Current App": "LISTENER"}
            reader.traffic.tx = 1

        reader.read = receive_late_stat
        with (patch.object(diagnose, "open_reader", return_value=nullcontext(reader)),
              patch.object(diagnose, "monotonic", side_effect=[10.0, 10.5, 11.0, 11.5, 11.6, 14.1])):
            result = diagnose.probe(SimpleNamespace(SerialException=OSError), row,
                                    SimpleNamespace(timeout=1.0, seconds=3.0))
        reader.send.assert_called_once_with(b"STAT")
        self.assertEqual(reader.query.call_args_list,
                         [call(b"STAT", "info", 0.5), call(b"STAT", "info", 0.5), call(b"SYNCM", "sync_master", 0.5),
                          call(b"LSTAT", "lstat", 0.5)])
        self.assertEqual((result.app, result.sync_master, result.problem), ("LISTENER", True, ""))
        self.assertEqual(diagnose.result_fields(1, result, False, False)[-1], "정상 작동 중")

    def test_stat_resynchronizes_after_a_truncated_listener_report(self):
        board = MockBoard(app="LISTENER")
        reader = diagnose.SerialReader(board)
        board.output = b'JS0120{"LSTN":[00,'
        reader.read()
        board.write(b"STAT\r")
        reader.read()
        self.assertEqual(reader.app, "LISTENER")

    def test_scan_reads_both_sync_master_states_from_stat_without_another_command(self):
        args = SimpleNamespace(baud=230400, timeout=1.0, seconds=0.0)
        for state, label in ((True, "켜짐"), (False, "꺼짐")):
            with self.subTest(state=state):
                board = MockBoard(app="LISTENER")
                board.reports_sync_in_stat = True
                board.sync_master = state
                serial = SimpleNamespace(Serial=lambda **options: board, SerialException=OSError)
                result = diagnose.probe(serial, diagnose.Result("COM4"), args)

                self.assertEqual(board.commands, ["STAT"])
                self.assertIs(result.sync_master, state)
                self.assertIn(f"동기 마스터 {label}", diagnose.mode_label(result.app, result.sync_master))

    def test_scan_retries_legacy_sync_master_read_during_observation(self):
        reader = SimpleNamespace(query=Mock(side_effect=[True, False, False, False]), send=Mock(),
                                 info={"Device": "DWM3001CDK"}, app="LISTENER", sync_master=None)

        def receive_sync():
            reader.sync_master = False

        reader.read = receive_sync
        with (patch.object(diagnose, "open_reader", return_value=nullcontext(reader)),
              patch.object(diagnose, "monotonic", side_effect=[10.0, 10.1, 10.2, 10.7, 11.2, 11.3, 13.2])):
            result = diagnose.probe(SimpleNamespace(SerialException=OSError), diagnose.Result("COM4"),
                                    SimpleNamespace(timeout=1.0, seconds=3.0))

        reader.send.assert_called_once_with(b"SYNCM")
        self.assertIs(result.sync_master, False)

    def test_scan_aligns_long_codes_and_korean_modes_with_terminal_colors(self):
        anchor = diagnose.Result("/dev/ttyACM1", "C9271905EE87", app="LISTENER")
        tag = diagnose.Result("/dev/ttyACM10", "EE6079B561E6", app="SIMPLETX")
        unknown = diagnose.Result("COM3")
        confirmed = {("000760197764", "C9271905EE87"): [("PI4", "RX1")],
                     ("000760145556", "EE6079B561E6"): [("PI4", "TAG"), ("PI5", "태그")]}
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan([anchor, tag, unknown], confirmed=confirmed))

        j20, matches = output.getvalue().split("<J20>\n", 1)[1].split("\n<확인된 모듈>\n", 1)
        rows = j20.strip().splitlines()
        confirmed_rows = matches.strip().splitlines()
        self.assertIn("\x1b[94mPI5\x1b[0m", confirmed_rows[1])

        def separator_positions(row):
            plain = re.sub(r"\x1b\[\d+m", "", row)
            return [match.start() + len(re.findall(r"[가-힣]", plain[:match.start()]))
                    for match in re.finditer(r"\|", plain)]

        self.assertEqual(len(separator_positions(rows[0])), 4)
        self.assertEqual(separator_positions(rows[0]), separator_positions(rows[1]))
        self.assertEqual(separator_positions(rows[0]), separator_positions(rows[2]))
        self.assertEqual(separator_positions(confirmed_rows[0]), separator_positions(confirmed_rows[1]))


class AnchorSettingsTests(unittest.TestCase):
    def setUp(self):
        self.config = dict(DEFAULT_RUN_CONFIG, sync_period_ms=10, imu_sample_rate_hz=50,
                           tag_delays_us={"3": 4000, "2": 1000})
        self.rows = [diagnose.Result("COM1", "C9271905EE87", app="LISTENER"),
                     diagnose.Result("COM2", "EE6079B561E6", app="LISTENER"),
                     diagnose.Result("COM3", "C3460AB0BB49", app="SIMPLETX", tag_mac=3, registered_mac=3)]
        self.boards = {row.port: MockBoard(row.app) for row in self.rows}
        self.master = self.boards["COM1"]
        self.slave = self.boards["COM2"]
        self.modes = {row.serial_number: diagnose.MODE_CHOICES[str(i)] for row, i in zip(self.rows, (2, 1, 3))}

    def configure(self, target="1", choice="2"):
        args = SimpleNamespace(baud=230400, timeout=0.5, seconds=0)
        serial = SimpleNamespace(SerialException=OSError)
        ports = SimpleNamespace(comports=lambda: [UsbPort(row.port, row.serial_number) for row in self.rows])
        source = SimpleNamespace(read_text=lambda **kw: json.dumps(self.config))
        with (patch("host.common.config.RUN_CONFIG", source),
              patch.object(diagnose.secrets, "randbelow", return_value=122),
              patch.object(diagnose, "open_serial_port", side_effect=lambda _, port, **kw: self.boards[port]),
              patch("builtins.input", side_effect=[target, choice]), patch.object(diagnose, "sleep"),
              redirect_stdout(io.StringIO()) as output):
            result = diagnose.configure_modules(serial, ports, self.rows, args, registered_modes=self.modes)
        return result, output.getvalue()

    def test_registered_batch_configures_master_slave_and_tag(self):
        self.slave.sync_master = True
        status, text = self.configure("all", "5")
        self.assertEqual(status, 0)
        self.assertEqual(self.master.commands, ["STAT", "IMURATE 50", "SCHED 123 10 50 2:1000 3:4000", "SYNCM"])
        self.assertEqual(self.slave.commands, ["STAT", "SYNCM", "SYNCM 0", "SYNCM", "IMURATE 50"])
        self.assertEqual(self.boards["COM3"].commands, ["STAT", "TAGID 3", "TAGID"])
        self.assertIn("Sync 10 ms", text)
        self.assertIn("3:4000", text)

    def test_direct_master_reloads_config_and_warns_for_missing_slot(self):
        self.master.app = "NONE"
        self.config.update(imu_sample_rate_hz=0, tag_delays_us={"2": 0})
        status, text = self.configure()
        self.assertEqual(status, 0)
        self.assertIn("LISTENER", self.master.commands)
        self.assertIn("SCHED 123 10 0 2:0", self.master.commands)
        self.assertIn("MAC 3 송신 슬롯 없음", text)
        self.config.update(imu_sample_rate_hz=100, tag_delays_us={"2": 1000, "3": 3000})
        self.assertEqual(self.configure()[0], 0)
        self.assertEqual(self.master.commands[-3:], ["IMURATE 100", "SCHED 123 10 100 2:1000 3:3000", "SYNCM"])
        self.assertFalse(self.slave.commands or self.boards["COM3"].commands)

    def test_invalid_schedule_aborts_before_writing_any_board(self):
        self.config["tag_delays_us"] = {"2": 1000, "3": 1000}
        status, text = self.configure("all", "5")
        self.assertEqual(status, 1)
        self.assertIn("run.config 확인 실패", text)
        self.assertFalse(any(board.commands for board in self.boards.values()))
        self.assertEqual(self.configure("3", "3")[0], 0)

    def test_wrong_reply_or_disabled_master_cannot_report_success(self):
        for command, error in (("IMURATE", "IMU 50 Hz"), ("SCHED", "시간표 응답"), ("SYNCM", "마스터 활성화")):
            with self.subTest(command=command):
                self.master.sync_master = False
                self.master.ignore_sync = command == "SYNCM"
                self.master.wrong_reply = {command: 42}
                status, text = self.configure()
                self.assertEqual(status, 1)
                self.assertIn(error, text)
                self.assertNotIn("설정 응답 확인", text)


class TagDiagnosticsTests(unittest.TestCase):
    def test_probe_reads_tagid_without_writing_an_address(self):
        board = MockBoard()
        serial = SimpleNamespace(Serial=lambda **options: board, SerialException=OSError)
        args = SimpleNamespace(baud=230400, timeout=0.5, seconds=0)
        tag = diagnose.probe(serial, diagnose.Result("COM7"), args)
        self.assertEqual(board.commands, ["STAT", "TAGID"])
        self.assertEqual(tag.tag_mac, 300)
        reader = diagnose.SerialReader(None)
        for line in (b"TAGID: 1", b"TAGID: 65535", b"TAGID: 2 3", b"TAGID 2"):
            reader.process_line(line)
            self.assertIsNone(reader.tag_mac)
        reader.process_line(b"TAGID: 65534\r")
        self.assertEqual(reader.tag_mac, 65534)

    def setUp(self):
        self.tags = [diagnose.Result("COM7", "C3C960C24C28", app="SIMPLETX", tag_mac=2),
                     diagnose.Result("COM8", "C3460AB0BB49", app="SIMPLETX", tag_mac=300)]
        self.rx = [diagnose.Result(port, app="LISTENER", sync_master=False) for port in ("COM1", "COM2")]
        self.registry = {"PI4": {"TAG1": {"J20": self.tags[0].serial_number.lower(), "MAC": "2"},
                                 "TAG2": {"J20": self.tags[1].serial_number, "MAC": 300}}}
        self.rx[0].traffic.blinks[2] = 12
        self.rx[1].traffic.blinks[2] = 13

    def render(self):
        source = SimpleNamespace(read_text=lambda **kw: json.dumps(self.registry))
        with (patch.object(diagnose, "SERIAL_MAP", source),
              patch.object(diagnose, "probe_rows", side_effect=lambda serial, rows, args: rows),
              redirect_stdout(io.StringIO()) as output):
            scan = diagnose.scan_ports(None, {}, self.tags + self.rx, None)
            diagnose.print_scan(scan)
        return output.getvalue()

    def test_each_tag_requires_its_own_blink_and_keeps_anchor_counts_separate(self):
        self.rx[0].traffic.blinks[5] = 4
        text = self.render()
        self.assertRegex(text, r"PI4-TAG1 .*MAC 2 \(등록 2\).*정상 작동 중")
        self.assertRegex(text, r"PI4-TAG2 .*MAC 300 \(등록 300\).*UWB 미확인")
        self.assertIn("MAC 2  COM1 12건  COM2 13건", text)
        self.assertIn("MAC 300  COM1 0건  COM2 0건", text)
        self.assertIn("MAC 5  COM1 4건  COM2 0건", text)
        self.rx[1].traffic.blinks[300] = 6
        self.assertRegex(self.render(), r"PI4-TAG2 .*정상 작동 중")
        self.rx[1].problem = "시리얼 오류"
        self.assertRegex(self.render(), r"PI4-TAG2 .*UWB 미확인")

    def test_duplicate_and_mismatched_addresses_do_not_confirm_a_tag(self):
        self.tags[1].tag_mac = 2
        text = self.render()
        self.assertEqual(text.count("실제 MAC 중복"), 2)
        self.assertRegex(text, r"PI4-TAG2 .*등록 MAC 불일치")
        self.assertNotIn("정상 작동 중", text)
        self.tags[1].tag_mac = 300
        self.rx[1].traffic.blinks[300] = 1
        self.registry["PI4"]["TAG2"]["MAC"] = 2
        self.assertEqual(self.render().count("등록 MAC 중복"), 2)
        self.registry["PI4"]["TAG2"]["MAC"] = True
        self.assertRegex(self.render(), r"PI4-TAG2 .*등록 MAC 오류")

    def test_missing_tagid_never_uses_registry_or_another_blink_as_proof(self):
        self.tags = self.tags[:1]
        self.tags[0].tag_mac = None
        text = self.render()
        self.assertIn("TAGID 조회 실패 · UWB 미확인", text)
        self.assertNotIn("정상 작동 중", text)


class TagModeTests(unittest.TestCase):
    def setUp(self):
        self.rows = [diagnose.Result("COM7", "C3C960C24C28", app="SIMPLETX", tag_mac=2),
                     diagnose.Result("COM8", "C3460AB0BB49", app="SIMPLETX", tag_mac=2)]
        self.ports = SimpleNamespace(comports=lambda: [UsbPort(r.port, r.serial_number) for r in self.rows])
        self.registry = {"PI4": {
            "TAG1": {"J20": self.rows[0].serial_number, "MODE": "SIMPLETX", "MAC": 2},
            "TAG2": {"J20": self.rows[1].serial_number.lower(), "MODE": "SIMPLETX", "MAC": "300"}}}
        self.boards = [MockBoard(), MockBoard()]
        for board in self.boards:
            board.tag_mac = 2

    def configure(self, target="all", choice="5"):
        source = SimpleNamespace(read_text=lambda **kw: json.dumps(self.registry))
        args = SimpleNamespace(baud=230400, timeout=0.5, seconds=0)
        serial = SimpleNamespace(SerialException=OSError)
        boards = {r.port: board for r, board in zip(self.rows, self.boards)}
        with (patch.object(diagnose, "SERIAL_MAP", source),
              patch.object(diagnose, "probe_rows", return_value=self.rows),
              patch.object(diagnose, "open_serial_port", side_effect=lambda _, port, **kw: boards[port]),
              patch("builtins.input", side_effect=[target, choice]),
              patch.object(diagnose, "sleep"), redirect_stdout(io.StringIO()) as output):
            scan = diagnose.scan_ports(serial, {}, self.rows, args)
            status = diagnose.configure_modules(serial, self.ports, scan.results, args,
                                                registered_modes=scan.registered_modes)
        return status, output.getvalue()

    def test_registered_modes_resolve_duplicate_boot_addresses_and_read_back_each_tag(self):
        status, text = self.configure()
        self.assertEqual(status, 0)
        for board, mac in zip(self.boards, (2, 300)):
            self.assertEqual(board.commands, ["STAT", f"TAGID {mac}", "TAGID"])
            self.assertEqual(board.tag_mac, mac)
            self.assertIn(f"태그 MAC {mac} 적용 확인", text)

    def test_direct_simpletx_applies_registered_mac_after_start(self):
        self.boards[1].app = self.rows[1].app = "NONE"
        status, _ = self.configure("2", "3")
        self.assertEqual(status, 0)
        self.assertEqual(self.boards[0].commands, [])
        self.assertEqual(self.boards[1].commands, ["STAT", "SIMPLETX", "STAT", "STAT", "TAGID 300", "TAGID"])

    def test_wrong_readback_fails_even_when_set_reply_matches(self):
        self.boards[1].ignore_tag_write = True
        status, text = self.configure("2", "3")
        self.assertEqual(status, 1)
        self.assertIn("등록 MAC 300 적용 실패 (실제 2)", text)
        self.assertNotIn("적용 확인", text)

    def test_missing_mac_changes_only_mode_and_invalid_registration_skips_write(self):
        del self.registry["PI4"]["TAG1"]["MAC"]
        self.registry["PI4"]["TAG2"]["MAC"] = 65535
        status, text = self.configure()
        self.assertEqual(status, 1)
        self.assertIn("등록 MAC 없음", text)
        self.assertIn("등록 MAC 오류", text)
        self.assertEqual(self.boards[0].commands, ["STAT"])
        self.assertEqual(self.boards[1].commands, [])

    def test_conflicting_or_duplicate_registered_macs_are_not_applied(self):
        self.registry["PI5"] = {"TAG": {"J20": self.rows[1].serial_number, "MAC": 40}}
        status, text = self.configure("2", "3")
        self.assertEqual(status, 1)
        self.assertIn("J20 등록 MAC 충돌", text)
        del self.registry["PI5"]
        self.registry["PI4"]["TAG2"]["MAC"] = 2
        status, text = self.configure()
        self.assertEqual(status, 1)
        self.assertIn("중복", text)
        self.assertFalse(any(board.commands for board in self.boards))

    def test_unselected_tag_keeps_its_active_address(self):
        self.rows[0].tag_mac = 300
        status, text = self.configure("2", "3")
        self.assertEqual(status, 1)
        self.assertIn("전환 후 태그 MAC 300 중복", text)
        self.assertFalse(any(board.commands for board in self.boards))


class ListenerDiagnosticsTests(unittest.TestCase):
    @staticmethod
    def status(events):
        data = json.dumps({"RX Events": events}, separators=(",", ":")).encode()
        return b"LSTAT\rJS%04X" % len(data) + data + b"\r\n"

    def test_probe_reads_two_snapshots_and_reports_progress_without_a_tag(self):
        board = MockBoard(app="LISTENER")
        board.reports_sync_in_stat = board.sync_master = True
        dumps = iter([{"CRCG": 4095, "TXF": 4094,
                       "Diag": {"ticks": 1, "listener": 0xffffffff, "reports": 1,
                                "sync_try": 4, "sync_ok": 4, "sync_fail": 0, "samples": 0}},
                      {"CRCG": 0, "TXF": 1,
                       "Diag": {"ticks": 3001, "listener": 2, "reports": 5,
                                "sync_try": 8, "sync_ok": 7, "sync_fail": 1, "samples": 150,
                                "imu_request": 50, "imu_hz": 50, "imu_ready": 1, "usb_open": 1}}])
        original_write = board.write

        def respond(command):
            if command != b"LSTAT\r":
                return original_write(command)
            board.commands.append("LSTAT")
            board.output += self.status(next(dumps))

        board.write = respond
        serial = SimpleNamespace(Serial=lambda **options: board, SerialException=OSError)
        args = SimpleNamespace(baud=230400, timeout=1.0, seconds=3.0)
        original_read = board.read
        now = 0.0

        def read(size):
            nonlocal now
            if board.output:
                return original_read(size)
            now += 0.05
            return b""

        board.read = read
        with patch.object(diagnose, "monotonic", lambda: now):
            result = diagnose.probe(serial, diagnose.Result("COM4"), args)
        self.assertEqual(board.commands, ["STAT", "LSTAT", "LSTAT"])
        self.assertTrue(result.sync_master)
        output = "\n".join(diagnose.diagnostic_lines(result))
        self.assertIn("TXF/CRCG=3/1", output)
        self.assertIn("Listener/Report=3/4", output)
        self.assertIn("시도/성공/실패=4/3/1", output)
        self.assertIn("IMU 준비", output)
        self.assertIn("USB 열림", output)
        self.assertIn("큐 성공/실패=?/?", output)
        self.assertIn("UWB 미확인", diagnose.result_fields(1, result, False, False)[-1])

    def test_legacy_multiline_lstat_and_missing_reply(self):
        reader = diagnose.SerialReader(None)
        data = b'{"RX Events":{\r\n"CRCG":1}}'
        reader.process_line(b"JS%04X" % len(data) + data.split(b"\n")[0])
        reader.process_line(data.split(b"\n")[1] + b"\r")
        self.assertEqual(reader.lstat, {"CRCG": 1})
        result = diagnose.Result("COM4", lstat_start=reader.lstat)
        self.assertIn("응답 부족", diagnose.diagnostic_lines(result)[-1])
        result.lstat_end = {"CRCG": 1}
        lines = diagnose.diagnostic_lines(result)
        self.assertIn("TXF/CRCG=?/0", lines[0])
        self.assertIn("확장 진단 미지원", lines[1])

    def test_reset_does_not_show_huge_deltas(self):
        row = diagnose.Result("COM4", lstat_start={"Diag": {"ticks": 5000, "listener": 5}},
                              lstat_end={"Diag": {"ticks": 100, "listener": 1}})
        self.assertIn("재시작", diagnose.diagnostic_lines(row)[-1])

    def test_binary_samples_between_truncated_and_complete_status(self):
        wire = diagnose.wire
        body = bytes(wire.ACCEL_HEADER.size + 2 * wire.SAMPLE.size)
        frame = wire.HEAD.pack(wire.ACCEL, len(body)) + body
        frame += wire.crc_hqx(frame, 0xffff).to_bytes(2, "little")
        board = MockBoard()
        board.output = (b'JS0200{"RX Events":{\r\n' + wire.MAGIC +
                        frame.replace(b"}", b"}]").replace(b"\n", b"}*") + b"\n" +
                        self.status({"CRCG": 8, "Diag": {"samples": 2}}))
        reader = diagnose.SerialReader(board)
        reader.read()
        self.assertEqual(reader.lstat["Diag"]["samples"], 2)
        self.assertEqual((reader.traffic.imu_samples, reader.traffic.malformed), (2, 0))


class InteractiveMenuTests(unittest.TestCase):
    args = SimpleNamespace(baud=230400)
    serial = SimpleNamespace(SerialException=OSError)
    list_ports = SimpleNamespace(comports=lambda: [UsbPort(f"COM{i}") for i in range(3, 7)])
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
        self.assertIn("<J20> 목록 번호 또는 all", prompt.call_args_list[2].args[0])
        self.assertIn("모드 번호 [1~5]", prompt.call_args_list[3].args[0])
        self.assertIn("J20 목록 번호는 모드 변경에서 선택합니다.", output.getvalue())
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


class PortInventoryTests(unittest.TestCase):
    args = SimpleNamespace(port=None)

    def test_refresh_reopens_only_the_same_j20_serial_on_its_new_port(self):
        anchor = diagnose.Result("COM3", "C9271905EE87", app="LISTENER", sync_master=True)
        anchor.traffic.tx = 12
        disconnected = diagnose.Result("COM4", "EE6079B561E6", app="NONE")
        ports = SimpleNamespace(comports=lambda: [
            UsbPort("COM3", "D23412345678"),
            UsbPort("COM4", "EE6079B561E6", vid=0x1366, pid=0x0105),
            UsbPort("COM7", "C9271905EE87"),
            UsbPort("COM9", "000760197764", vid=0x1366, pid=0x0105),
        ])
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87")}
        scan = diagnose.Scan([anchor, disconnected])
        with (patch.object(diagnose, "load_serial_map", return_value=(registry, {})),
              patch.object(diagnose, "probe", side_effect=lambda serial, row, args: row) as probe):
            refreshed = diagnose.refresh_serial_status(None, ports, scan, self.args)
        same_board, unavailable = refreshed.results
        self.assertEqual((same_board.port, same_board.app, same_board.traffic.tx), ("COM7", "", 0))
        self.assertEqual((unavailable.port, unavailable.app), ("", ""))
        self.assertIn("다시 스캔 필요", unavailable.problem)
        self.assertEqual(refreshed.confirmed, {("000760197764", "C9271905EE87"): [("PI4", "RX1")]})
        self.assertEqual((anchor.port, anchor.traffic.tx), ("COM3", 12))
        probe.assert_called_once_with(None, same_board, self.args)

    def test_lists_each_usb_port_and_shows_only_complete_registered_modules(self):
        ports = SimpleNamespace(comports=lambda: [
            UsbPort("/dev/ttyACM0", "000760197764", vid=0x1366, pid=0x0105),
            UsbPort("/dev/ttyACM1", "000760144486", vid=0x1366, pid=0x0105),
            UsbPort("/dev/ttyACM2", "c9271905ee87"),
            UsbPort("/dev/ttyACM3", "E914A9383573"),
            UsbPort("/dev/ttyACM4", "000760123456", vid=0x1366, pid=0x0105),
            UsbPort("/dev/ttyACM5", "D23412345678"),
            UsbPort("/dev/ttyUSB0", "foreign", vid=0x0403, pid=0x6001),
        ])
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87"),
                    ("PI4", "RX2"): ("760144486", "EE6079B561E6"),
                    ("PI4", "RX3"): ("760143773", "E914A9383573")}
        output = io.StringIO()

        def respond(serial, row, args):
            row.app = "NONE"
            return row

        with (patch.object(diagnose, "load_serial_map", return_value=(registry, {})),
              patch("subprocess.Popen", side_effect=AssertionError("scan started an external process")),
              patch.object(diagnose, "probe", side_effect=respond) as probe,
              redirect_stdout(output)):
            scan = diagnose.scan_modules(None, ports, self.args)
            diagnose.print_scan(scan)
        self.assertEqual(scan.warnings, [])
        self.assertCountEqual([call.args[1].port for call in probe.call_args_list],
                              ["/dev/ttyACM2", "/dev/ttyACM3", "/dev/ttyACM5"])
        self.assertEqual(output.getvalue().splitlines(), [
            "<J9>",
            "[1]: PI4-RX1 | S/N: 000760197764 | /dev/ttyACM0",
            "[2]: PI4-RX2 | S/N: 000760144486 | /dev/ttyACM1",
            "[3]: N/A     | S/N: 000760123456 | /dev/ttyACM4",
            "",
            "<J20>",
            "[1]: PI4-RX1 | S/N: C9271905EE87 | /dev/ttyACM2 | NONE (대기) | 통신 정상",
            "[2]: PI4-RX3 | S/N: E914A9383573 | /dev/ttyACM3 | NONE (대기) | 통신 정상",
            "[3]: N/A     | S/N: D23412345678 | /dev/ttyACM5 | NONE (대기) | 통신 정상",
            "",
            "<확인된 모듈>",
            "[1]: PI4-RX1 | J9-S/N: 000760197764 | J20-S/N: C9271905EE87",
            "",
            "이 목록은 data/id/usb_serial_numbers.json의 등록 정보를 기준으로 표시하며,"
            " 실제 보드의 J9·J20 조합과 다를 수 있습니다.",
        ])

    def test_explicit_port_filter_leaves_j9_visible_without_querying_it(self):
        ports = SimpleNamespace(comports=lambda: [
            UsbPort("COM3", "000760197764", vid=0x1366, pid=0x0105),
            UsbPort("COM4", "C9271905EE87"),
            UsbPort("COM5", vid=None, pid=None),
        ])
        args = SimpleNamespace(port=["COM3", "COM5", "COM6", "COM3"])
        with patch.object(diagnose, "probe") as probe:
            scan = diagnose.scan_modules(None, ports, args)
        self.assertEqual(scan.j9_ports, {"COM3": "000760197764"})
        self.assertEqual(scan.results, [])
        self.assertEqual(scan.confirmed, {})
        probe.assert_not_called()

    def test_registry_conflicts_stay_within_each_group(self):
        data = {"PI4": {"RX1": {"J9": "000760197764", "J20": "C9271905EE87"}},
                "PI5": {"RX3": {"J9": "760197764", "J20": "C9271905EE87"}}}
        source = SimpleNamespace(name="usb_serial_numbers.json", read_text=lambda **kwargs: json.dumps(data))
        j9_ports = {"COM3": "000760197764"}
        j20_ports = {"COM4": "C9271905EE87"}
        warnings = []
        serial_map, _ = diagnose.load_serial_map(source, warnings)
        pair = ("000760197764", "C9271905EE87")
        self.assertEqual(diagnose.confirmed_modules(serial_map, j9_ports, j20_ports, warnings),
                         {pair: [("PI4", "RX1"), ("PI5", "RX3")]})
        self.assertEqual(diagnose.registered_port_codes(serial_map, 0)["760197764"],
                         [("PI4", "RX1"), ("PI5", "RX3")])
        self.assertEqual(warnings, [])

        data["PI4"]["RX2"] = {"J9": "760197764", "J20": "D11112345678"}
        serial_map, _ = diagnose.load_serial_map(source, warnings)
        confirmed = diagnose.confirmed_modules(serial_map, j9_ports, j20_ports, warnings)
        self.assertEqual(confirmed, {pair: [("PI5", "RX3")]})
        self.assertEqual(diagnose.registered_port_codes(serial_map, 0)["760197764"],
                         [("PI4", "N/A"), ("PI5", "RX3")])
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_scan(diagnose.Scan(warnings=warnings, confirmed=confirmed))
        self.assertIn("\x1b[94mPI5\x1b[0m-RX3", output.getvalue())
        self.assertIn("\n\n\x1b[31m<S/N 충돌 경고>\x1b[0m\n", output.getvalue())
        self.assertIn("PI4-RX1, PI4-RX2에 중복 등록", output.getvalue())

    def test_duplicate_connected_serials_do_not_confirm_a_module(self):
        registry = {("PI4", "RX1"): ("760197764", "C9271905EE87")}
        warnings = []
        confirmed = diagnose.confirmed_modules(registry, {"COM3": "000760197764"},
                                               {"COM4": "C9271905EE87", "COM5": "c9271905ee87"}, warnings)
        self.assertEqual(confirmed, {})
        self.assertIn("C9271905EE87가 여러 포트에서 감지됐습니다 (COM4, COM5)", warnings[0])

    def test_j20_opens_with_dtr(self):
        board = MockBoard()
        serial = SimpleNamespace(Serial=lambda **options: board)
        with diagnose.open_reader(serial, "COM4", ModeChangeTests.args):
            self.assertTrue(board.dtr)


if __name__ == "__main__":
    unittest.main()
