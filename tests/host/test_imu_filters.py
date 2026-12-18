"""IMU 레이어의 등록, 센서별 상태, 실시간 전환과 로그 재계산을 검증한다."""

from contextlib import closing
import json
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.imu_motion import ImuMotion
from host.filters.imu import ImuFilters, load_imu_filters


CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)
MODULES = load_imu_filters(CONFIG.imu_filters)


def sample(i, x=0):
    return dict(wall_s=100+i/50, xyz_mg=[x, 0, 1000], blink_seq=i%256,
                sample_seq=i, sample_us=i*20000, sample_hz=50, dropped=0)


class ImuFilterTests(unittest.TestCase):
    def test_registry_and_default_selection(self):
        self.assertEqual(ImuFilters(MODULES).selection, ['low_pass.py'])
        self.assertEqual(ImuFilters(load_imu_filters([])).selection, [])
        for files in [['../other.py'], ['median.py']*2, 'median.py']:
            with self.assertRaises(ValueError):
                parse_run_config(dict(DEFAULT_RUN_CONFIG, imu_filters=files))
        with self.assertRaises(ValueError):
            load_imu_filters(['not_registered.py'])
        for selection in [['unknown.py'], ['low_pass.py']*2, [None]]:
            with self.assertRaises(ValueError):
                ImuFilters(MODULES, selection)

    def test_order_isolation_and_gap(self):
        def process(keys):
            plan = ImuFilters(MODULES, keys)
            a = ImuMotion(filters=plan)
            b = ImuMotion(filters=plan)
            for i, x in enumerate([0, 120, 0]):
                a.update(sample(i, x))
                b.update(sample(i, 800))
            self.assertEqual(b.filtered[0], 800)
            result = a.filtered[0]
            a.update(sample(50, -50))
            self.assertEqual(a.filtered[0], -50)
            return result

        keys = ['median.py', 'moving_average.py']
        self.assertEqual(process(keys), 20)
        self.assertEqual(process(keys[::-1]), 40)
        self.assertEqual(process([]), 0)

    def test_bad_output_bypasses_layer_and_records_cost(self):
        class Broken:
            def process(self, xyz, dt):
                return (0, 1, float('nan'))

        observed = []
        performance = SimpleNamespace(observe=lambda name, start, end: observed.append(name))
        plan = ImuFilters(dict(MODULES, broken=SimpleNamespace(Filter=Broken)), ['broken', 'moving_average.py'])
        motion = ImuMotion(performance, plan)
        motion.update(sample(0, 40))
        motion.update(sample(1, 60))
        self.assertEqual(motion.filtered[0], 50)
        self.assertIn('broken', plan.error)
        self.assertIn('imu.anchor.layer.moving_average.py', observed)
        self.assertEqual(set(plan.status()['mean_us']), set(plan.selection))

    def test_live_switch_retains_raw_and_resets_only_on_change(self):
        viewer = WebViewer(CONFIG)
        rows = [sample(i, 0 if i < 50 else 100) for i in range(60)]
        for name in CONFIG.anchor_positions_m:
            viewer.publish_anchor_batch(name, rows)
        viewer.publish_tag_batch(3, 'RX1', rows)
        viewer.publish_tag_batch(2, 'RX2', [sample(59, 500)])
        self.assertEqual(viewer._tags[2].motion.filtered[0], 500)
        with patch('host.classes.web_viewer.time.time', return_value=101.2):
            query = dict(tag=['3'], imu=['local'])
            before = viewer.snapshot(query=query)
            self.assertEqual(viewer.set_imu_filters(['low_pass.py'])['revision'], 0)
            self.assertGreater(viewer._tags[3]._tag_imu[-1]['speed_mps'], 0)
            self.assertEqual(viewer.set_imu_filters([])['revision'], 1)
            after = viewer.snapshot(query=query)
            self.assertGreater(before['latest_imu']['speed_mps'], 0)
            self.assertEqual(after['imu'], rows)
            self.assertEqual(after['anchor_imu']['RX1']['samples'], rows)
            self.assertIsNone(viewer._tags[3].motion.zero)
            viewer.publish_tag_batch(3, 'RX1', [sample(60, -80)])
            latest = viewer.snapshot(query=query)['latest_imu']
            self.assertEqual(latest['xyz_filtered_mg'], (-80, 0, 1000))
            self.assertIsNone(latest['speed_mps'])

    def test_replay_switch_seek_and_raw_match(self):
        with TemporaryDirectory() as folder:
            rows = [sample(i, 120 if i%3==1 and i >= 50 else 0) for i in range(120)]
            with closing(Logger(folder, CONFIG)) as log:
                log.save_tag_batch(3, 'RX1', 7, rows)
                for name in CONFIG.anchor_positions_m:
                    log.save_anchor_batch(name, 7, rows)
            viewer = WebViewer(CONFIG, playback=LogPlayback(log.path))

            def frame(t, keys):
                return viewer.snapshot(t, query=dict(imu=['local'], tag=['3'], imu_filters=[json.dumps(keys)]))

            keys = ['median.py', 'moving_average.py']
            short = frame(1.3, keys)
            full = frame(2.3, keys)
            self.assertEqual(frame(1.3, keys)['imu'], short['imu'])
            raw = frame(2.3, [])
            self.assertNotEqual(raw['imu'], full['imu'])
            for row in raw['imu']:
                self.assertEqual(tuple(row['xyz_mg']), row['xyz_filtered_mg'])
            self.assertEqual(frame(2.3, keys)['anchor_imu'], full['anchor_imu'])
            self.assertEqual(frame(2.3, keys)['imu'], full['imu'])
            self.assertEqual(full['latest_imu']['speed_mps'], 0)
            self.assertGreater(raw['latest_imu']['speed_mps'], 0)
            with self.assertRaises(ValueError):
                frame(1, ['unregistered.py'])

    def test_live_origin_and_registry(self):
        with closing(WebViewer(CONFIG, port=0, controls=SimpleNamespace())) as viewer:
            viewer.start()
            url = f'http://127.0.0.1:{viewer.port}'

            def post(selection, origin=url):
                request = Request(url+'/imu-filters', data=json.dumps(selection).encode(),
                                  headers={'Origin': origin, 'Content-Type': 'application/json'})
                with urlopen(request, timeout=3) as response:
                    return json.load(response)

            self.assertEqual(post(['median.py'])['selection'], ['median.py'])
            for origin, selection, status in [('http://other', [], 403), (url, ['unknown.py'], 400)]:
                with self.assertRaises(HTTPError) as caught:
                    post(selection, origin)
                self.assertEqual(caught.exception.code, status)
                caught.exception.close()
            self.assertEqual(viewer.imu_revision, 1)
            self.assertEqual(post([])['selection'], [])
