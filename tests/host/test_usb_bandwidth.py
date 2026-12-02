from contextlib import redirect_stdout
import importlib.util
import io
from pathlib import Path
import unittest
from unittest.mock import Mock, patch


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

    def test_menu_supports_single_multiple_and_all(self):
        self.assertEqual(runner.selection("2"), ["2"])
        self.assertEqual(runner.selection("3, 1 3"), ["3", "1"])
        self.assertEqual(runner.selection("ALL"), ["1", "2", "3"])
        with self.assertRaises(ValueError):
            runner.selection("4")


if __name__ == "__main__":
    unittest.main()
