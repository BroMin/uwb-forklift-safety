from contextlib import redirect_stdout
import io
import json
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

        selected, warnings = uwb_serial.find_j20_ports(
            ports, "PI4", ("RX1", "RX2", "RX3", "RX4"), serial_map_path=source,
        )
        self.assertEqual(selected, {"RX1": "COM9"})
        self.assertTrue(any("[PI4-RX2] J20 포트 중복" in warning for warning in warnings))
        self.assertIn("[PI4-RX3] J20 포트 없음 (S/N E914A9383573)", warnings)
        self.assertIn("[PI4-RX4] J20 일련번호 중복 등록 (S/N F123456789AB)", warnings)

        selected, warnings = uwb_serial.find_j20_ports(ports, "PI5", ("RX1",), serial_map_path=source)
        self.assertEqual(selected, {})
        self.assertIn("[PI5-RX1] J20 일련번호 미등록", warnings)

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
