import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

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
              patch.object(diagnose, "probe", side_effect=lambda serial, port, sn, args: results[port]),
              patch("builtins.input") as prompt,
              redirect_stdout(io.StringIO()) as output):
            self.assertEqual(diagnose.main(), 0)
        prompt.assert_not_called()
        self.assertEqual(output.getvalue().splitlines()[1:], [
            "[1] COM3 | SIMPLETX (태그) | 정상 작동 중",
            "[2] COM4 | NONE (대기) | 작동 미확인",
            "[3] COM5 | LISTENER (앵커, 동기 마스터 켜짐) | 정상 작동 중",
        ])

    def test_terminal_status_colours_follow_uwb_activity_and_errors(self):
        master = diagnose.Result("COM3", app="LISTENER", sync_master=True)
        master.traffic.tx = 125
        anchor = diagnose.Result("COM4", app="LISTENER", sync_master=False)
        anchor.traffic.rx[1] = 125
        output = io.StringIO()
        with redirect_stdout(output), patch.object(output, "isatty", return_value=True):
            diagnose.print_result(1, master, False)
            diagnose.print_result(2, anchor, False)
            master.traffic.tx_timeouts = 1
            anchor.traffic.rx.clear()
            diagnose.print_result(1, master, False)
            diagnose.print_result(2, anchor, False)
        statuses = [line.rsplit(" | ", 1)[1] for line in output.getvalue().splitlines()]
        self.assertEqual(statuses, ["\x1b[32m정상 작동 중\x1b[0m"] * 2 + ["\x1b[31m작동 미확인\x1b[0m"] * 2)


class InteractiveMenuTests(unittest.TestCase):
    args = SimpleNamespace(baud=230400)
    serial = SimpleNamespace(SerialException=OSError)
    list_ports = SimpleNamespace(comports=lambda: [])
    clear_screen = "\x1b[2J\x1b[H"

    def test_rescan_replaces_ports_and_mode_change_rescans_before_return(self):
        old = diagnose.Result("COM3", app="NONE")
        new = diagnose.Result("COM6", app="NONE")
        changed = diagnose.Result("COM6", app="SIMPLETX")
        output = io.StringIO()
        answers = iter(["2", "1", "1", "3", "q"])
        frames = []

        def answer(prompt):
            frames.append((prompt, output.getvalue().rsplit(self.clear_screen, 1)[-1]))
            return next(answers)

        with (patch.dict("os.environ", {"TERM": "xterm-256color"}),
              patch.object(sys.stdin, "isatty", return_value=True),
              patch.object(output, "isatty", return_value=True),
              patch.object(diagnose, "scan_modules", side_effect=[[old], [new], [changed]]) as scan,
              patch.object(diagnose, "set_mode") as set_mode,
              patch("builtins.input", side_effect=answer),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 0)

        self.assertEqual(scan.call_count, 3)
        set_mode.assert_called_once_with(self.serial, new, diagnose.MODE_CHOICES["3"], self.args)
        self.assertIn("무엇을 하시겠어요?", frames[0][1])
        self.assertIn("COM3", frames[0][1])
        self.assertIn("COM6", frames[1][1])
        self.assertNotIn("COM3", frames[1][1])
        self.assertIn("전환 대상 [1] COM6", frames[3][1])
        self.assertNotIn("무엇을 하시겠어요?", frames[3][1])
        self.assertIn("[1] COM6 | SIMPLETX (태그)", frames[4][1])
        self.assertNotIn("확인: SIMPLETX", frames[4][1])
        self.assertIn("무엇을 하시겠어요?", frames[4][1])
        self.assertNotIn("전환 대상", frames[4][1])
        self.assertTrue(output.getvalue().startswith("\x1b[?1049h"))
        self.assertTrue(output.getvalue().endswith("\x1b[?1049l"))

    def test_action_prompt_distinguishes_action_numbers_from_device_numbers(self):
        boards = [diagnose.Result(f"COM{index}", app="NONE") for index in range(1, 6)]
        output = io.StringIO()
        with (patch.object(diagnose, "scan_modules", return_value=boards),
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
        with (patch.object(diagnose, "scan_modules", return_value=[board]) as scan,
              patch.object(diagnose, "set_mode") as set_mode,
              patch("builtins.input", side_effect=["1", "", "1", "1", "", "q"]),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 0)

        scan.assert_called_once_with(self.serial, self.list_ports, self.args)
        set_mode.assert_not_called()
        self.assertEqual(output.getvalue().count("무엇을 하시겠어요?"), 3)
        self.assertNotIn("\x1b", output.getvalue())

    def test_failed_mode_change_rescans_and_clears_the_transition_message(self):
        board = diagnose.Result("COM3", app="NONE")
        output = io.StringIO()
        with (patch.dict("os.environ", {"TERM": "xterm-256color"}),
              patch.object(sys.stdin, "isatty", return_value=True),
              patch.object(output, "isatty", return_value=True),
              patch.object(diagnose, "scan_modules", side_effect=[[board], [board]]) as scan,
              patch.object(diagnose, "set_mode", side_effect=diagnose.ModeChangeError("응답 없음")),
              patch("builtins.input", side_effect=["1", "1", "3", "q"]),
              redirect_stdout(output)):
            self.assertEqual(diagnose.interactive_menu(self.serial, self.list_ports, self.args), 1)

        self.assertEqual(scan.call_count, 2)
        self.assertIn("[1] COM3 | 전환 실패: 응답 없음", output.getvalue())
        final_frame = output.getvalue().rsplit(self.clear_screen, 1)[-1]
        self.assertIn("[1] COM3 | NONE (대기)", final_frame)
        self.assertNotIn("전환 실패", final_frame)


if __name__ == "__main__":
    unittest.main()
