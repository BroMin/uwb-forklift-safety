import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from host import uwb_realtime as uwb


def tag_report(payload=b"", seq=0x2A):
    header = bytes.fromhex("41 88 00 26 00 FF FF 02 00")
    timestamps = bytes.fromhex("29 01 02 03 04 05 07 0A 0B 0C 0D 0E")
    return header[:2] + bytes([seq]) + header[3:] + timestamps + payload + b"\x00\x00"


class TagAccelerationTests(unittest.TestCase):
    def setUp(self):
        self.tracker = uwb.Tracker(uwb.TAG_K_M, uwb.ANT_DELAY_M)

    def test_listener_uart_delivers_signed_axes_before_a_position_fix(self):
        payload = b"\xA5\x01" + struct.pack(">hhh", 12, -28, 1000)
        frame = ",".join(f"{byte:02X}" for byte in tag_report(payload))
        line = f'JS0000{{"LSTN":[{frame}],"TS40":"0x123","O":0,"rsl":-62.5,"fsl":-63.5}}\r\n'
        stop = threading.Event()

        def read(_size):
            stop.set()
            return line.encode()

        receiver = SimpleNamespace(in_waiting=len(line), read=read, close=lambda: None)
        serial = SimpleNamespace(Serial=lambda **_kwargs: receiver)
        with patch.dict("sys.modules", {"serial": serial}), patch.object(uwb, "find_port", return_value="/test"):
            uwb.reader("test", uwb.MASTER, self.tracker, stop)

        _, seq, axes = self.tracker.latest_accel()
        self.assertEqual((seq, axes), (0x2A, (12, -28, 1000)))
        self.assertEqual(self.tracker.drain(), [])

    def test_position_tracking_receives_the_same_timestamp_report(self):
        extended = tag_report(b"\xA5\x01" + struct.pack(">hhh", 0, 0, 1000))
        legacy_tracker = uwb.Tracker(uwb.TAG_K_M, uwb.ANT_DELAY_M)
        legacy_tracker.on_lstn(uwb.MASTER, 0x123, tag_report(), -60.0)
        self.tracker.on_lstn(uwb.MASTER, 0x123, extended, -60.0)

        self.assertEqual(self.tracker.rep, legacy_tracker.rep)
        self.assertEqual(self.tracker.tsync, legacy_tracker.tsync)
        self.assertEqual(self.tracker.tag, legacy_tracker.tag)
        self.assertIsNone(legacy_tracker.latest_accel())

    def test_wrong_version_truncated_payload_and_legacy_fcs_are_not_samples(self):
        axes = struct.pack(">hhh", 0, 0, 1000)
        frames = [
            tag_report(b"\xA5\x02" + axes, seq=1),
            tag_report(b"\xA5\x01" + axes[:-1], seq=2),
            tag_report(seq=3)[:-2] + b"\xA5\x01",
        ]
        for frame in frames:
            self.tracker.on_lstn(uwb.MASTER, 0x123, frame, -60.0)
            self.assertIsNone(self.tracker.latest_accel())


if __name__ == "__main__":
    unittest.main()
