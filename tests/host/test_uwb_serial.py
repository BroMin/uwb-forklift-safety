from contextlib import redirect_stderr, redirect_stdout
import io
import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch

from host import uwb_logger, uwb_realtime, uwb_serial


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
        config = SimpleNamespace(read_text=lambda **kwargs: '{"com_port":"J9","device_group":"LAB"}')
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
              patch("builtins.open", mock_open()), redirect_stdout(output), redirect_stderr(io.StringIO())):
            thread.return_value.is_alive.return_value = False
            with self.assertRaises(SystemExit) as result:
                uwb_realtime.main()

        self.assertEqual(result.exception.code, 1)
        thread.assert_called_once()
        thread_args = thread.call_args.kwargs["args"]
        self.assertEqual(thread_args[:3], (serial, "COM9", "RX1"))
        self.assertEqual(thread_args[-1], "J9")
        self.assertIn("[LAB-TAG] J9 S/N 760145556 | COM8", output.getvalue())

    def test_run_config_rejects_invalid_settings(self):
        for data in ('{"com_port":"UART","device_group":"PI4"}', '{"com_port":"J20","device_group":" "}',
                     '{"com_port":"J9","com_port":"J20","device_group":"PI4"}'):
            with self.subTest(data=data):
                config = SimpleNamespace(read_text=lambda **kwargs: data)
                with self.assertRaises(ValueError):
                    uwb_realtime.load_run_config(config)

    def test_realtime_receives_reports_on_the_resolved_j20_port(self):
        listener = (b'{"LSTN":[41,88,01,26,00,FF,FF,02,00,00,00],'
                    b'"TS40":"0x0000001235","O":0,"rsl":-80.5,"fsl":-90.5}\r\n')
        stream = b'TXTS: 1A 0x0000001234\r\nJS%04X' % len(listener) + listener
        stop = threading.Event()
        port = Mock(in_waiting=len(stream))
        serial = SimpleNamespace(Serial=Mock(return_value=port), SerialException=OSError)
        tracker = Mock()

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
            uwb_realtime.reader(serial, "COM9", "RX1", tracker, stop)

        self.assertEqual(serial.Serial.call_args.kwargs["baudrate"], 230400)
        tracker.on_txts.assert_called_once_with(0x1A, 0x1234)
        tracker.on_lstn.assert_called_once()
        self.assertEqual(tracker.on_lstn.call_args.kwargs["raw"], 0x1235)
        port.close.assert_called_once()

    def test_logger_writes_received_j20_lines_with_the_existing_file_prefix(self):
        stop = threading.Event()
        port = Mock()
        serial = SimpleNamespace(Serial=Mock(return_value=port), SerialException=OSError)
        log = mock_open()

        def readline():
            stop.set()
            return b"TXTS: 1A 0x0000001234\r\n"

        port.readline.side_effect = readline
        with patch("builtins.open", log), redirect_stdout(io.StringIO()):
            uwb_logger.log_port(serial, "COM9", "listener1", stop)

        self.assertEqual(port.port, "COM9")
        self.assertIs(port.dtr, True)
        self.assertIn("listener1_", log.call_args.args[0])
        self.assertTrue(log().write.call_args.args[0].endswith("TXTS: 1A 0x0000001234\r\n"))
        port.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
