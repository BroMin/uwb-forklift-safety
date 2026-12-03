import base64
from io import BytesIO
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from host import web


PAYLOAD = base64.b64encode(b"\x03\0\0\x04\0\0" * 1016).decode("ascii")


def sensor_row(anchor, seq, **changes):
    row = dict(kind="cir", wall_s=100.0, anchor=anchor, blink_seq=seq,
               rx_ts40=0x1000 + seq, samples=1016, iq48_base64=PAYLOAD)
    row.update(changes)
    return json.dumps(row).encode() + b"\n"


class WebCirTests(unittest.TestCase):
    def test_pairs_sensor_log_with_selected_coordinate_file(self):
        root = Path("uwb_logs")
        self.assertEqual(web.matching_sensor_log(root / "fix_current.csv"), root / "sensor_current.jsonl")
        self.assertIsNone(web.matching_sensor_log(root / "other.csv"))
        self.assertIsNone(web.matching_sensor_log(None))

    def test_seed_returns_latest_per_anchor_across_file_blocks(self):
        raw = (sensor_row("RX4", 4) + sensor_row("RX3", 3) + sensor_row("RX2", 2)
               + sensor_row("RX1", 10) + sensor_row("RX1", 11)
               + sensor_row("RX2", 33, kind="imu") + sensor_row("RX3", 34, iq48_base64="bad")
               + sensor_row("RX1", 12).rstrip(b"\n"))
        stream = BytesIO(raw)
        with patch.object(web, "CIR_SCAN_BLOCK", 460):
            latest = web.seed_cir_log(stream)
        self.assertEqual({name: data["blink_seq"] for name, data in latest.items()},
                         {"RX1": 11, "RX2": 2, "RX3": 3, "RX4": 4})
        cursor = stream.tell()
        self.assertEqual(stream.read(), sensor_row("RX1", 12).rstrip(b"\n"))
        stream.seek(cursor)
        self.assertEqual(web.read_cir_updates(stream), {})
        self.assertEqual(stream.tell(), cursor)
        stream.seek(0, 2)
        stream.write(b"\n" + sensor_row("RX4", 44))
        stream.seek(cursor)
        updates = web.read_cir_updates(stream)
        self.assertEqual({name: data["blink_seq"] for name, data in updates.items()},
                         {"RX1": 12, "RX4": 44})

    def test_empty_log_and_invalid_sensor_rows_do_not_produce_traces(self):
        stream = BytesIO()
        self.assertEqual(web.seed_cir_log(stream), {})
        for invalid in (b"null\n", b"{\n", sensor_row("RX5", 3), sensor_row("RX1", 9, samples=999),
                        sensor_row("RX1", 9, wall_s=float("inf")), sensor_row("RX1", 256)):
            with self.subTest(invalid=invalid[:100]):
                self.assertIsNone(web.cir_log_record(invalid))
