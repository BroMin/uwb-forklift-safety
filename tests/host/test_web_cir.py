import argparse
import base64
import json
from threading import Timer
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import urlopen

from host.classes.web_viewer import WebViewer, add_viewer_options, sensor_log_record


PAYLOAD = base64.b64encode(b"\x03\0\0\x04\0\0" * 1016).decode("ascii")
CONFIG = SimpleNamespace(anchor_positions_m={"RX1": [0, 0]}, master="RX1")


def sensor_row(anchor, seq, **changes):
    """anchor (앵커 이름), seq (Blink 번호)와 선택 변경값으로 센서 행을 만든다."""
    row = dict(kind="cir", wall_s=100.0, anchor=anchor, blink_seq=seq,
               rx_ts40=0x1000 + seq, samples=1016, iq48_base64=PAYLOAD)
    row.update(changes)
    return row


class WebViewerTests(unittest.TestCase):
    def test_position_delta_tracks_both_series_and_same_time_fixes(self):
        viewer = WebViewer(CONFIG)
        query = dict(tag=['2'], compare=['1'], points=['400'])
        with patch("host.classes.web_viewer.time.time", return_value=110):
            viewer.publish_fix(100, 1, 1, 4, [], comparison=(1, 1, 3))
            first = viewer.snapshot(query=query)
            query['history'] = [first['history']]
            viewer.publish_fix(100, 2, 2, 5, [], comparison=(80, 2, 5))
            viewer.publish_fix(101, 80, 2, 5, [], comparison=(2, 3, 6))
            update = viewer.snapshot(query=query)
            self.assertTrue(update['points_delta'])
            self.assertEqual(update['twr'], [(100, 5)])
            self.assertEqual(update['comparison_twr'], [(101, 6)])
            self.assertEqual(first['pts'] + update['pts'], viewer.snapshot()['pts'])
            self.assertEqual(viewer.snapshot(query=query), update)
            query['history'] = [update['history']]
            empty = viewer.snapshot(query=query)
            for name in ('pts', 'twr', 'comparison', 'comparison_twr'):
                self.assertEqual(empty[name], [])
            for change in (dict(history=['bad']), dict(points=['1000']), dict(compare=['0']), dict(tag=['3'])):
                self.assertFalse(viewer.snapshot(query={**query, **change})['points_delta'])
            self.assertFalse(WebViewer(CONFIG).snapshot(query=query)['points_delta'])

    def test_position_delta_recovers_after_disconnection_and_keeps_full_twr_window(self):
        viewer = WebViewer(CONFIG)
        cursor = viewer.snapshot()['history']
        for i in range(2100):
            viewer.publish_fix(i, 1, 1, 2, [])
        full = viewer.snapshot(query={'history': [cursor]})
        self.assertFalse(full['points_delta'])
        self.assertEqual(len(full['pts']), 400)
        for i in range(500):
            viewer.publish_fix(2100 + i / 50, 1, 1, 2, [])
        with patch("host.classes.web_viewer.time.time", return_value=2110):
            frame = viewer.snapshot(query={'history': [full['history']]})
        self.assertEqual((len(frame['pts']), len(frame['twr'])), (400, 500))

    def test_live_counts_out_of_range_prediction_comparisons(self):
        viewer = WebViewer(CONFIG)
        viewer.publish_fix(100., 0.1, -0.2, 0.25, [-70.], comparison=(13_082_128., -22_318_063., 5.85))
        state = viewer.snapshot(query={'compare': ['1']})
        self.assertEqual((state['rows'], state['bad']), (1, 0))
        self.assertEqual((state['comparison'], state['comparison_rows'], state['comparison_bad']), ([], 0, 1))

    def test_live_keeps_recent_trail_latest_cir_and_imu(self):
        viewer = WebViewer(CONFIG, filename="fix_test.csv", trail=2)
        for i in range(401):
            viewer.publish_fix(100 + i, 1, 2, 2.5, [-70, -65])
        viewer.publish_fix(501, -30, 0, 31, [-75])
        for anchor, seq in (("RX1", 12), ("RX4", 13), ("RX1", 20)):
            viewer.publish_sensor(sensor_row(anchor, seq))
        for i in range(201):
            viewer.publish_sensor(sensor_row("RX1", i, kind="imu", xyz_mg=(-100, i, 1000), wall_s=100 + i/50))
        with patch("host.classes.web_viewer.time.time", return_value=104):
            data = viewer.snapshot()
        self.assertEqual((data["rows"], data["bad"], data["file"], data["server_time"]), (401, 1, "fix_test.csv", 104))
        self.assertEqual((len(data["pts"]), data["pts"][-1]), (400, (500, 1, 2, 2.5, -70)))
        self.assertEqual({name: r["blink_seq"] for name, r in data["cir"].items()}, {"RX1": 20, "RX4": 13})
        self.assertEqual(len(data["imu"]), 201)
        self.assertEqual(data["imu"][0]["blink_seq"], 0)
        self.assertEqual(data["imu"][-1]["xyz_mg"], [-100, 200, 1000])
        with patch("host.classes.web_viewer.time.time", return_value=115):
            stale = viewer.snapshot()
        self.assertEqual(stale["imu"], [])
        self.assertEqual(stale["latest_imu"], data["imu"][-1])

    def test_ten_seconds_are_independent_of_trail_and_imu_rate(self):
        viewer = WebViewer(CONFIG, trail=1)
        for i in range(4801):
            stamp = 100 + i/400
            for kind, name in (('imu', 'RX1'), ('anchor_imu', 'RX4')):
                viewer.publish_sensor(sensor_row(name, i % 256, kind=kind, wall_s=stamp, xyz_mg=[i, 10, -2]))
            if i % 4 == 0:
                viewer.publish_fix(stamp, 1, 2, 3, [-72], comparison=(2, 1, 4))
        query = {'points': ['1'], 'imu': ['local'], 'compare': ['1']}
        with patch('host.classes.web_viewer.time.time', return_value=112):
            data = viewer.snapshot(query=query)
            update = viewer.snapshot(query=dict(query, imu_since=['111.5']))
            with self.assertRaises(ValueError):
                viewer.snapshot(query={'imu_since': ['nan']})
        for rows in (data['imu'], data['anchor_imu']['RX4']['samples']):
            self.assertEqual(len(rows), 4001)
            self.assertEqual((rows[0]['wall_s'], rows[-1]['wall_s']), (102, 112))
        self.assertEqual(update['imu'], data['imu'][-201:])
        self.assertEqual(update['anchor_imu']['RX4']['samples'], data['anchor_imu']['RX4']['samples'][-201:])
        self.assertEqual(len(data['pts']), 400)
        for key, distance in (('twr', 3), ('comparison_twr', 4)):
            self.assertEqual(len(data[key]), 1001)
            self.assertEqual((data[key][0], data[key][-1]), ((102, distance), (112, distance)))
        with patch('host.classes.web_viewer.time.time', return_value=123):
            stale = viewer.snapshot(query=query)
        self.assertEqual((stale['imu'], stale['twr'], stale['comparison_twr']), ([], [], []))
        self.assertEqual(len(stale['pts']), 400)

    def test_rejects_invalid_sensor_rows_and_axes(self):
        for row in (sensor_row("RX5", 3), sensor_row("RX1", 9, samples=999), sensor_row("RX1", 9, iq48_base64="bad"),
                    sensor_row("RX1", 9, wall_s=float("inf")), sensor_row("RX1", 9, wall_s=10**400),
                    sensor_row("RX1", 256), None):
            with self.subTest(row_type=type(row)):
                self.assertIsNone(sensor_log_record(json.dumps(row)))
        self.assertIsNone(sensor_log_record(b"{\n"))
        for axes in ([1, 2], [1, False, 3], [1, 2.5, 3], [1, 2, 32768]):
            with self.subTest(axes=axes):
                row = sensor_row("RX1", 1, kind="imu", xyz_mg=axes)
                self.assertIsNone(sensor_log_record(json.dumps(row)))
        row = sensor_row("RX2", 1, kind="imu", xyz_mg=[1, 2, 3])
        self.assertEqual(sensor_log_record(json.dumps(row)), ("imu", "RX2", {"wall_s": 100., "blink_seq": 1, "xyz_mg": [1, 2, 3]}))

    def test_live_http_lifecycle_and_replay_requests_are_stateless(self):
        timeline = SimpleNamespace(duration=10., snapshot=lambda t: dict(pts=[], file="fix.csv", rows=0, bad=0,
                                                                          cir={}, imu=[], server_time=1000+t))
        for data in (None, timeline):
            with self.subTest(live=data is None):
                viewer = WebViewer(CONFIG, port=0, playback=data)
                viewer.start()
                self.addCleanup(viewer.close)
                url = f"http://127.0.0.1:{viewer.port}"
                with urlopen(url + "/", timeout=2) as response:
                    page = response.read().decode()
                self.assertNotIn("PLAYBACK_DURATION_JSON", page)
                self.assertIn("const duration=" + ("null" if data is None else "10.0") + ";", page)
                for t in (9, 2):
                    with urlopen(url + f"/data?t={t}", timeout=2) as response:
                        state = json.load(response)
                    if data is not None:
                        self.assertEqual(state["server_time"], 1000+t)
                    self.assertEqual(state["pts"], [])
                with self.assertRaises(HTTPError) as invalid:
                    urlopen(url + "/data?t=nan", timeout=2)
                self.assertEqual(invalid.exception.code, 400)
                invalid.exception.close()
                viewer.close()

    def test_live_trail_can_expand_to_2000_without_expanding_default_response(self):
        viewer = WebViewer(CONFIG)
        for stamp in range(2100):
            viewer.publish_fix(stamp, 1, 2, 3, [-70], comparison=(1.5, 2.5, 3.5))

        default = viewer.snapshot()
        self.assertEqual(len(default['pts']), 400)
        self.assertEqual(default['pts'][0][0], 1700)
        one = viewer.snapshot(query={'points': ['1']})
        self.assertEqual(len(one['pts']), 400)

        for length in (1000, 2000):
            state = viewer.snapshot(query={'points': [str(length)], 'compare': ['1']})
            self.assertEqual(state['rows'], 2100)
            self.assertEqual(state['point_limit'], length)
            for key in ('pts', 'comparison'):
                self.assertEqual(len(state[key]), length)
                self.assertEqual(state[key][0][0], 2100 - length)
        with self.assertRaises(ValueError):
            viewer.snapshot(query={'points': ['2001']})

    def test_live_http_waits_for_changes_and_sends_metrics_separately(self):
        viewer = WebViewer(CONFIG, port=0)
        viewer.start()
        self.addCleanup(viewer.close)
        url = f"http://127.0.0.1:{viewer.port}/data?performance=1"
        with urlopen(url + "&after=-1&performance_after=-1", timeout=3) as response:
            initial = json.load(response)
        graph = initial['graph_revision']
        metrics = initial['performance_revision']
        current = f"{url}&after={graph}&performance_after={metrics}"
        with urlopen(current, timeout=3) as response:
            self.assertEqual(response.status, 204)
            self.assertEqual(response.read(), b'')

        snapshot = {'checkpoints_ns': {'program_start': 0, 'first_fix': 1_000_000}}
        update = Timer(0.05, viewer.publish_performance, args=(snapshot,))
        self.addCleanup(update.cancel)
        update.start()
        with urlopen(current, timeout=3) as response:
            metric_update = json.load(response)
        self.assertEqual(set(metric_update), {'performance', 'performance_revision'})
        self.assertEqual(metric_update['performance']['elapsed_ms'], {'first_fix': 1})
        self.assertGreater(metric_update['performance_revision'], metrics)

        metrics = metric_update['performance_revision']
        current = f"{url}&after={graph}&performance_after={metrics}"
        viewer.publish_performance(snapshot)
        viewer.publish_sensor(sensor_row('RX1', 3))
        with urlopen(current, timeout=3) as response:
            sensor_update = json.load(response)
        self.assertNotIn('performance', sensor_update)
        self.assertGreater(sensor_update['graph_revision'], graph)
        self.assertEqual(sensor_update['cir']['RX1']['blink_seq'], 3)

    def test_viewer_options(self):
        parser = argparse.ArgumentParser(exit_on_error=False)
        add_viewer_options(parser)
        options = parser.parse_args(["--port", "0", "--span", "4.5", "--trail", "20", "--true", "1.2,-0.5"])
        self.assertEqual((options.port, options.span, options.trail, options.true_xy), (0, 4.5, 20, (1.2, -0.5)))
        for args in (["--port", "65536"], ["--span", "nan"], ["--trail", "0"], ["--true", "0,inf"]):
            with self.subTest(args=args), self.assertRaises(argparse.ArgumentError):
                parser.parse_args(args)
