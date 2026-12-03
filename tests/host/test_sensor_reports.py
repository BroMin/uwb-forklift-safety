import base64
from collections import deque
from contextlib import redirect_stdout
import io
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from host import realtime
from host.common.sensors import (
    MAX_REPORT_BYTES, SensorLog, parse_cir_report, parse_tag_accel, serial_report_lines,
)


def tag_frame():
    return bytes.fromhex(
        "41 88 7F 26 00 FF FF 02 00"
        " 7E 01 02 03 04 05 10 06 07 08 09 0A"
        " A5 01 FF 9C 00 04 03 E8 00 00"
    )


def cir_line(samples):
    raw = bytes(range(6)) * samples
    return f"CIR: 7F 0102030405 {samples} {base64.b64encode(raw).decode('ascii')}"


class SimulatedSerial:
    def __init__(self, stop, chunks):
        self.stop = stop
        self.chunks = deque(chunks)
        self.commands = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, _):
        if self.chunks:
            return self.chunks.popleft()
        self.stop.set()
        return b""

    def write(self, command):
        self.commands.append(command)
        return len(command)

    def close(self):
        self.closed = True


class SensorReportTests(unittest.TestCase):
    def test_legacy_blink_and_non_tag_frame_do_not_report_acceleration(self):
        frame = tag_frame()
        self.assertEqual(parse_tag_accel(frame), (-100, 4, 1000))
        self.assertEqual(parse_tag_accel(list(frame)), (-100, 4, 1000))
        self.assertIsNone(parse_tag_accel(frame[:21] + frame[-2:]))
        self.assertIsNone(parse_tag_accel(frame[:7] + b"\x01" + frame[8:]))
        self.assertIsNone(parse_tag_accel(frame[:22] + b"\x02" + frame[23:]))

    def test_cir_has_exact_complex_sample_length(self):
        for count in (992, 1016):
            with self.subTest(count=count):
                line = cir_line(count)
                seq, ts, parsed_count, payload = parse_cir_report(line)
                self.assertEqual((seq, ts, parsed_count), (0x7F, 0x0102030405, count))
                self.assertEqual(base64.b64decode(payload), bytes(range(6)) * count)
                self.assertIsNone(parse_cir_report(line[:-4]))
                self.assertIsNone(parse_cir_report(line[:-1] + "."))
        self.assertIsNone(parse_cir_report("CIR: 1"))

    def test_chunk_reader_recovers_from_oversize_report(self):
        stop = Event()
        line = (cir_line(1016) + "\r\n").encode()
        connection = SimulatedSerial(stop, [b"x" * MAX_REPORT_BYTES, b"overflow\n" + line[:63], line[63:]])
        self.assertEqual(list(serial_report_lines(connection, stop)), [line.decode().strip()])

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib is optional")
    def test_signed_cir_samples_render_in_four_anchor_panels(self):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        payload = base64.b64encode(b"".join(value.to_bytes(3, "little", signed=True)
                                           for value in (-3, 4, 5, -12))).decode("ascii")
        figure = Figure()
        FigureCanvasAgg(figure)
        traces = realtime.setup_cir_plot(figure, ("RX2", "RX1", "RX4", "RX3"))
        realtime.update_cir_plot(traces, {"RX1": (0x7F, payload)})
        figure.canvas.draw()

        self.assertEqual(list(traces), ["RX1", "RX2", "RX3", "RX4"])
        np.testing.assert_allclose(traces["RX1"].get_ydata(), [5, 13])
        self.assertEqual(traces["RX1"].axes.get_title(), "RX1 | Blink 7F")
        self.assertGreater(traces["RX4"].axes.get_ylim()[1], 13)

    def test_realtime_passes_all_anchor_reports_to_tracker_and_sensor_log(self):
        frame = tag_frame()
        report = "JS0000{\"LSTN\":[%s],\"TS40\":\"0x0102030405\",\"O\":0,\"rsl\":-75.0,\"fsl\":-76.0}\r\n" % (
            ",".join(f"{value:02X}" for value in frame),
        )
        stream = ("CIR: 1\r\n" + report + cir_line(1016) + "\r\n").encode()
        trackers = {name: Mock(master="RX1") for name in ("RX1", "RX2", "RX3", "RX4")}
        serial_api = SimpleNamespace(SerialException=OSError)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "sensors.jsonl"
            log = SensorLog(path)
            for anchor, tr in trackers.items():
                stop = Event()
                connection = SimulatedSerial(stop, [stream[i:i + 251] for i in range(0, len(stream), 251)])
                with (patch.object(realtime, "open_serial_port", return_value=connection),
                      redirect_stdout(io.StringIO())):
                    realtime.reader(serial_api, anchor, anchor, tr, stop, "J20", log, True)
                tr.on_lstn.assert_called_once_with(name=anchor, raw=0x0102030405, lstn=list(frame), rsl=-75.0)
                self.assertEqual(connection.commands, [b"CIR 1\r", b"CIR 0\r"])
                self.assertTrue(connection.closed)
            counts, _, latest = log.status()
            log.close()
            rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]

        self.assertEqual(counts, dict.fromkeys(trackers, 1))
        self.assertEqual(set(latest), set(trackers))
        self.assertEqual([row["anchor"] for row in rows if row["kind"] == "cir"], list(trackers))
        imu, = [row for row in rows if row["kind"] == "imu"]
        self.assertEqual((imu["anchor"], imu["blink_seq"], imu["xyz_mg"]), ("RX1", 0x7F, [-100, 4, 1000]))
