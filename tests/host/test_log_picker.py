import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import urlopen

from host.classes.log_library import LogLibrary
from host.classes.web_viewer import WebViewer


CONFIG = SimpleNamespace(anchor_positions_m={"RX1": [0, 0]}, master="RX1")


class LogPickerHttpTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.logs = self.root / "logs"
        self.logs.mkdir()
        self.library = LogLibrary(self.logs)

    def write_fixes(self, stamp, x1, x2, directory=None):
        path = (directory or self.logs) / f"fix_{stamp}.csv"
        path.write_text(f"wall,x,y,d1\n100,{x1},0,2\n104,{x2},0,2\n", encoding="utf-8")
        return path

    def start_viewer(self, **options):
        viewer = WebViewer(CONFIG, port=0, library=self.library, **options)
        viewer.start()
        self.addCleanup(viewer.close)
        self.url = f"http://127.0.0.1:{viewer.port}"
        return viewer

    def get(self, route, **query):
        url = self.url + route + ("?" + urlencode(query) if query else "")
        with urlopen(url, timeout=3) as response:
            if route == "/raw":
                self.assertEqual(response.headers.get_content_type(), "text/plain")
                return response.read()
            return response.read().decode("utf-8") if route == "/" else json.load(response)

    def test_replay_tabs_can_seek_in_different_files_independently(self):
        path_a = self.write_fixes("20261201_120000", 1, 2)
        path_b = self.write_fixes("20261201_130000", 3, 4)
        (self.logs / "sensor_20261201_120000.jsonl").write_text("", encoding="utf-8")
        (self.logs / "uwb_20261201_120000.txt").write_text("", encoding="utf-8")
        self.start_viewer(live=False)

        menu = self.get("/logs")
        self.assertFalse(menu["live"])
        ids = {frozenset(row["files"]): row["id"] for row in menu["recordings"] if row["playable"]}
        a, b = ids[frozenset(["좌표", "센서", "원시"])], ids[frozenset(["좌표"])]
        self.assertEqual(self.get("/raw", log=a), b"")
        for recording_id in (a, b):
            self.assertIn("<html", self.get("/", log=recording_id).lower())
        lookups = [(a, 4), (b, 0), (b, 4), (a, 0)]
        with ThreadPoolExecutor(max_workers=2) as tabs:
            data = list(tabs.map(lambda selection: self.get("/data", log=selection[0], t=selection[1]), lookups))
        self.assertEqual([(p["file"], p["rows"], p["pts"][-1][1]) for p in data],
                         [(path_a.name, 2, 2), (path_b.name, 1, 3), (path_b.name, 2, 4), (path_a.name, 1, 1)])

    def test_live_viewer_serves_current_positions_only(self):
        archive = self.write_fixes("20261201_120000", 1, 2)
        (self.logs / "uwb_20261201_120000.txt").write_text("old session", encoding="utf-8")
        log_id = self.library.id_for(archive)
        viewer = self.start_viewer(live=True)
        viewer.publish_fix(110, 5, 0, 2, [-70])

        self.assertIn("<html", self.get("/").lower())
        self.assertEqual(self.get("/data")["pts"][-1][1], 5)
        for route, query in (("/logs", {}), ("/", {"log": log_id}), ("/data", {"log": log_id}),
                             ("/raw", {"log": log_id})):
            with self.subTest(route=route), self.assertRaises(HTTPError) as error:
                self.get(route, **query)
            with error.exception as response:
                self.assertEqual(response.code, 404)
        viewer.publish_fix(111, 6, 0, 2, [-70])
        live = self.get("/data")
        self.assertEqual((live["rows"], live["pts"][-1][1]), (2, 6))

    def test_empty_replay_menu_discovers_new_recordings_and_rejects_unavailable_sources(self):
        self.start_viewer(live=False)
        self.assertIn("<html", self.get("/").lower())
        menu = self.get("/logs")
        self.assertEqual((menu["recordings"], menu["current"], menu["live"]), ([], None, False))

        raw = self.logs / "uwb_20261202_111100.txt"
        raw_bytes = "[RX1] TXTS: 01 0x0000000001\r\n[RX2] 원시 보고\n".encode("utf-8") * 2000
        raw.write_bytes(raw_bytes)
        sensor = self.logs / "sensor_20261202_120000.jsonl"
        sensor.write_text(json.dumps(dict(kind="imu", anchor="RX1", wall_s=103.0, blink_seq=7,
                                          xyz_mg=[0, 0, 1000])) + "\n", encoding="utf-8")
        items = self.get("/logs")["recordings"]
        self.assertEqual(len(items), 2)
        items = {tuple(row["files"]): row for row in items}
        raw_row, sensor_row = items[("원시",)], items[("센서",)]
        self.assertFalse(raw_row["playable"])
        self.assertEqual(self.get("/raw", log=raw_row["id"]), raw_bytes)
        self.assertTrue(sensor_row["playable"])
        self.assertEqual(self.get("/data", log=sensor_row["id"])["latest_imu"]["blink_seq"], 7)
        with self.assertRaises(HTTPError) as error:
            self.get("/raw", log=sensor_row["id"])
        with error.exception as response:
            self.assertEqual(response.code, 404)
        self.assertTrue(all(row["label"] for row in items.values()))

        outside = self.write_fixes("20261203_000000", 1, 2, directory=self.root)
        invalid_ids = [{"log": log_id} for log_id in ("missing", "../" + outside.name, str(outside))]
        for route in ("/", "/data", "/raw"):
            queries = invalid_ids if route == "/raw" else [*invalid_ids, {"log": raw_row["id"]}, {"live": 1}]
            for query in queries:
                with self.subTest(route=route, query=query), self.assertRaises(HTTPError) as error:
                    self.get(route, **query)
                with error.exception as response:
                    self.assertGreaterEqual(response.code, 400)
                    self.assertLess(response.code, 500)

    def test_replay_default_survives_other_tabs_selections(self):
        first = self.write_fixes("20261201_120000", 1, 2)
        other = self.write_fixes("20261201_130000", 3, 4)
        first_id = self.library.id_for(first)
        self.start_viewer(live=False, playback=self.library.load(first_id), recording_id=first_id)
        menu = self.get("/logs")
        self.assertEqual((menu["current"], menu["live"]), (first_id, False))
        self.assertEqual(self.get("/data", log=self.library.id_for(other), t=4)["file"], other.name)
        self.assertEqual(self.get("/data", t=4)["file"], first.name)
