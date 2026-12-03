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


class WebSensorTests(unittest.TestCase):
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
        with patch.object(web, "SENSOR_SCAN_BLOCK", 460):
            latest, imu = web.seed_sensor_log(stream)
        self.assertFalse(imu)
        self.assertEqual({name: data["blink_seq"] for name, data in latest.items()},
                         {"RX1": 11, "RX2": 2, "RX3": 3, "RX4": 4})
        cursor = stream.tell()
        self.assertEqual(stream.read(), sensor_row("RX1", 12).rstrip(b"\n"))
        stream.seek(cursor)
        cir, imu = web.read_sensor_updates(stream)
        self.assertEqual(cir, {})
        self.assertFalse(imu)
        self.assertEqual(stream.tell(), cursor)
        stream.seek(0, 2)
        stream.write(b"\n" + sensor_row("RX4", 44))
        stream.seek(cursor)
        updates, imu = web.read_sensor_updates(stream)
        self.assertFalse(imu)
        self.assertEqual({name: data["blink_seq"] for name, data in updates.items()},
                         {"RX1": 12, "RX4": 44})

    def test_empty_log_and_invalid_sensor_rows_do_not_produce_traces(self):
        stream = BytesIO()
        self.assertEqual(web.seed_sensor_log(stream), ({}, []))
        for invalid in (b"null\n", b"{\n", sensor_row("RX5", 3), sensor_row("RX1", 9, samples=999),
                        sensor_row("RX1", 9, wall_s=float("inf")), sensor_row("RX1", 256)):
            with self.subTest(invalid=invalid[:100]):
                self.assertIsNone(web.sensor_log_record(invalid))

    def test_seeds_recent_imu_in_time_order_alongside_cir(self):
        raw = sensor_row("RX4", 4, wall_s=90)
        raw += b"".join(sensor_row("RX1", seq, kind="imu", wall_s=stamp, xyz_mg=[-100, seq, 1000])
                        for stamp, seq in ((94, 1), (96, 2), (99, 3)))
        raw += sensor_row("RX2", 5, wall_s=100)
        raw += sensor_row("RX1", 7, kind="imu", wall_s=101, xyz_mg=[-104, 4, 996]).rstrip(b"\n")
        stream = BytesIO(raw)
        with patch.object(web, "SENSOR_SCAN_BLOCK", 500):
            cir, imu = web.seed_sensor_log(stream)
        self.assertEqual(set(cir), {"RX2", "RX4"})
        self.assertEqual([(row["wall_s"], row["blink_seq"]) for row in imu], [(96, 2), (99, 3)])
        self.assertEqual(imu[-1]["xyz_mg"], [-100, 3, 1000])

        cursor = stream.tell()
        stream.seek(0, 2)
        stream.write(b"\n")
        stream.seek(cursor)
        cir, imu = web.read_sensor_updates(stream)
        self.assertEqual(cir, {})
        self.assertEqual(list(imu), [{"wall_s": 101, "blink_seq": 7, "xyz_mg": [-104, 4, 996]}])

    def test_rejects_acceleration_with_invalid_axes(self):
        for axes in ([1, 2], [1, False, 3], [1, 2.5, 3], [1, 2, 32768]):
            with self.subTest(axes=axes):
                self.assertIsNone(web.sensor_log_record(sensor_row("RX1", 3, kind="imu", xyz_mg=axes)))
