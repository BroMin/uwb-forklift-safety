"""필터 경로와 기존 두 측위 결과의 독립성, 실시간 설정 및 로그 재생 검증."""

from contextlib import closing
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from host.classes.log_library import LogPlayback
from host.classes.logger import Logger
from host.classes.realtime_session import RealtimeSession
from host.classes.tracker import Tracker
from host.classes.web_viewer import WebViewer
from host.common.config import DEFAULT_RUN_CONFIG, load_startup_config, parse_run_config
from host.common.constants import CNT_M
from host.filters import load_filters
from host.filters.position import PositionFilter
from host.filters.solver import SolverFilter


CONFIG = parse_run_config(DEFAULT_RUN_CONFIG)


class Counter:
    title = '테스트 호출 횟수'

    def __init__(self):
        self.count = 0

    def process(self, frame):
        self.count += 1
        return replace(frame, xy_m=(frame.xy_m[0] + self.count, frame.xy_m[1]))


class ViewerFilterTests(unittest.TestCase):
    def setUp(self):
        self.modules = load_filters(CONFIG.filters)
        self.modules['counter.py'] = ('테스트 호출 횟수', Counter)
        self.viewer = WebViewer(CONFIG, filter_modules=self.modules)

    def publish(self, mac=2, wall=100):
        return self.viewer.publish_fix(wall, 1, 2, 3, [-70]*4, seq=12, dts=[1, 2, 3],
                                       delta=.2, tag_mac=mac, comparison=(4, 5, 6))

    def test_upgrade_removes_only_retired_filter(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'run.config'
            for remaining in ([], ['kalman.py'], ['custom.py', 'kalman.py']):
                old = dict(DEFAULT_RUN_CONFIG, filters=['passthrough.py', *remaining])
                path.write_text(json.dumps(old), encoding='utf-8')
                self.assertEqual(load_startup_config(path).filters, remaining)
                self.assertEqual(json.loads(path.read_text(encoding='utf-8')), old)
                with patch('builtins.print'):
                    self.assertEqual(load_startup_config(path, update_missing=True).filters, remaining)
                self.assertEqual(json.loads(path.read_text(encoding='utf-8')), dict(old, filters=remaining))

    def test_startup_list_and_no_runtime_imports(self):
        for files in ('a.py', ['../a.py'], ['a:b'], ['a.py', 'a.py'], [1], ['_private.py']):
            with self.assertRaises(ValueError):
                parse_run_config(dict(DEFAULT_RUN_CONFIG, filters=files))
        self.assertEqual(WebViewer(replace(CONFIG, filters=[])).filter_modules, {})
        with self.assertRaisesRegex(ValueError, 'missing.py'):
            WebViewer(replace(CONFIG, filters=['missing.py']))
        with self.assertRaisesRegex(ValueError, 'base.py'):
            WebViewer(replace(CONFIG, filters=['base.py']))
        config = parse_run_config(dict(DEFAULT_RUN_CONFIG, filters=['z.py', 'a.py']))
        modules = [SimpleNamespace(FILTER_NAME=name, Filter=Counter) for name in ('Z module', 'A module')]
        with patch('host.filters.import_module', side_effect=modules) as loader:
            viewer = WebViewer(config)
            self.assertIn(b'Z module', viewer.page({}))
            self.assertEqual(viewer.set_filters(['a.py', 'z.py'])['selection'], ['a.py', 'z.py'])
            viewer.set_filters([])
            viewer.set_filters(['z.py'])
            with self.assertRaises(ValueError):
                viewer.set_filters(['kalman.py'])
            self.assertEqual(loader.call_count, 2)

    def test_log_config_never_loads_modules(self):
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, replace(CONFIG, filters=['unavailable.py']))) as log:
                log.record_fix(100., 1, 0., 0., 1., [0.]*3, [-70.]*4, 0, 0)
                log.record_view(100., {'filter_result': dict(selection=['unavailable.py'], result=[2., 3., 4.])})
            with patch('host.filters.import_module') as loader:
                viewer = WebViewer(CONFIG, playback=LogPlayback(log.path), filter_modules=self.modules)
                recorded = viewer.snapshot(0, query={'filters': ['"recorded"']})
                self.assertEqual(recorded['filtered'][0][1], 2.)
                with self.assertRaises(ValueError):
                    viewer.snapshot(0, query={'filters': ['["unavailable.py"]']})
                viewer.snapshot(0, query={'filters': ['["counter.py"]']})
                loader.assert_not_called()

    def test_select_delta_reset_and_mac_isolation(self):
        self.assertIsNone(self.publish())
        self.viewer.set_filters(['counter.py'])
        self.publish()
        self.publish(3)
        query = {'all': ['1'], 'compare': ['1']}
        first = self.viewer.snapshot(query=query)
        self.assertEqual(first['filtered'][0][1], 2)
        self.assertEqual(first['other_trails'][3]['filtered'][0][1], 2)
        query['history'] = [first['history']]
        self.publish()
        update = self.viewer.snapshot(query=query)
        self.assertTrue(update['points_delta'])
        self.assertEqual([p[1] for p in update['filtered']], [3])
        self.assertEqual(update['other_trails'][3]['filtered'], [])
        self.assertEqual(update['pts'][0][1:3], (1, 2))
        self.assertEqual(update['comparison'][0][1:3], (4, 5))
        self.assertEqual(self.viewer.set_filters(['counter.py'])['revision'], 1)
        self.viewer.set_filters(['counter.py', 'kalman.py'])
        self.publish()
        reset = self.viewer.snapshot(query=query)
        self.assertFalse(reset['points_delta'])
        self.assertEqual(reset['filtered_rows'], 1)
        self.assertEqual(reset['filtered'][0][1], 2)
        self.assertEqual(reset['other_trails'][3]['filtered'], [])
        self.viewer.set_filters([])
        off = self.viewer.snapshot(query=query)
        self.assertNotIn('filtered', off)
        self.assertEqual((off['rows'], off['comparison_rows']), (4, 4))

    def test_reordering_resets_live_state_and_recomputes_playback(self):
        class Double(PositionFilter):
            def process(self, frame):
                return replace(frame, xy_m=(2*frame.xy_m[0], frame.xy_m[1]))

        modules = dict(self.modules, double=('두 배', Double))
        first = ['counter.py', 'double']
        second = first[::-1]
        with closing(WebViewer(CONFIG, filter_modules=modules)) as live:
            self.viewer = live
            live.set_filters(first)
            self.assertEqual(self.publish()['result'][0], 4)
            self.assertEqual(self.publish(3)['result'][0], 4)
            self.assertEqual(live.set_filters(first)['revision'], 1)
            self.assertEqual(self.publish()['result'][0], 6)
            self.assertEqual(live.set_filters(second)['revision'], 2)
            self.assertEqual(self.publish()['result'][0], 3)
            self.assertEqual(self.publish(3)['result'][0], 3)
            state = live.snapshot(query={'all': ['1']})
            self.assertEqual(state['filters']['selection'], second)
            self.assertEqual((state['rows'], state['filtered_rows']), (3, 1))
            self.assertEqual(len(state['other_trails'][3]['filtered']), 1)

        with TemporaryDirectory() as directory:
            with closing(Logger(directory, CONFIG)) as log:
                for i in range(2):
                    log.record_fix(100.+i, i, 1., 2., 3., [0.]*3, [-70.]*4, 0, 0)
            with closing(WebViewer(CONFIG, playback=LogPlayback(log.path), filter_modules=modules)) as replay:
                for selection, expected in [(first, [4, 6]), (second, [3, 4]), (first, [4, 6])]:
                    snapshot = replay.snapshot(1, query={'filters': [json.dumps(selection)]})
                    self.assertEqual(snapshot['filters']['selection'], selection)
                    self.assertEqual([p[1] for p in snapshot['filtered']], expected)

    def test_solver_execution_uses_requested_order(self):
        class Add(SolverFilter):
            def process(self, frame):
                return replace(frame, ranges_m=tuple(d+.1 for d in frame.ranges_m))

        class Scale(SolverFilter):
            def process(self, frame):
                return replace(frame, ranges_m=tuple(d*2 for d in frame.ranges_m))

        modules = {'add': ('거리 이동', Add), 'scale': ('거리 배율', Scale)}
        with closing(WebViewer(CONFIG, filter_modules=modules)) as viewer:
            self.viewer = viewer
            viewer.set_filters(['add', 'scale'])
            self.assertAlmostEqual(self.publish()['result'][2], 6.2)
            viewer.set_filters(['scale', 'add'])
            self.assertAlmostEqual(self.publish()['result'][2], 6.1)

    def test_order_ranges_and_sensor_copies(self):
        seen = []

        class Probe:
            title = '테스트'
            sensors = True

            def process(self, frame):
                seen.append((self.key, frame))
                if self.key == 'range':
                    frame.sensors['imu'][0]['xyz_mg'][0] = 500
                    return replace(frame, ranges_m=(1., 2., 3., 4.))
                if self.key == 'position':
                    return replace(frame, xy_m=frame.ranges_m[:2])
                return frame

        keys = ['range', 'fusion', 'other', 'position', 'second']
        modules = {key: (key, type('Probe', (Probe,), {'key': key})) for key in keys}
        self.viewer = WebViewer(CONFIG, filter_modules=dict(reversed(list(modules.items()))))
        self.viewer.set_filters(keys)
        self.viewer.publish_tag_batch(2, 'RX1', [dict(wall_s=99, xyz_mg=[1, 2, 3]), dict(wall_s=101, xyz_mg=[0]*3)])
        self.viewer.publish_anchor_batch('RX2', [dict(wall_s=99, xyz_mg=[4, 5, 6])])
        self.viewer.publish_binary_cir(2, 'RX2', dict(wall_s=101))
        result = self.publish()
        self.assertEqual([k for k, _ in seen], keys)
        frame = seen[0][1]
        self.assertAlmostEqual(frame.ranges_m[1], 3.2 + CNT_M)
        self.assertEqual(frame.blink_seq, 12)
        self.assertEqual(seen[1][1].sensors['imu'][0]['xyz_mg'][0], 1)
        self.assertEqual(len(frame.sensors['imu']), 1)
        self.assertFalse(frame.sensors['cir'])
        self.assertEqual(frame.sensors['anchor_imu']['RX2'][0]['xyz_mg'], [4, 5, 6])
        self.assertEqual(self.viewer._tags[2]._tag_imu[0]['xyz_mg'], [1, 2, 3])
        self.assertEqual(result['result'], (1, 2, 1))
        self.assertEqual(self.viewer.snapshot()['filters']['mean_us'].keys(), modules.keys())

    def test_failure_isolated_and_invalid_settings_preserve_state(self):
        class Broken:
            title = '실패'

            def process(self, frame):
                raise ValueError('failed')

        with patch.dict(self.modules, {'broken.py': ('실패', Broken)}):
            self.viewer.set_filters(['broken.py'])
            self.publish()
            for invalid in ({}, None, [2], ['counter.py']*2, ['host.module:Counter'], ['other.py']):
                with self.assertRaises(ValueError):
                    self.viewer.set_filters(invalid)
            state = self.viewer.snapshot(query={'compare': ['1']})
            self.assertIn('ValueError', state['filters']['error'])
            self.assertEqual((state['rows'], state['comparison_rows'], state['filtered_bad']), (1, 1, 1))
            self.assertEqual(state['filtered'], [])

    def test_range_change_runs_solver_and_drop_skips_only_filtered_point(self):
        class Distances:
            title = '테스트 거리'

            def process(self, frame):
                if frame.tag_mac == 3:
                    return None
                return replace(frame, ranges_m=tuple(math.dist(p, (.1, .5)) for p in frame.positions_m))

        with patch.dict(self.modules, {'distances.py': ('거리', Distances)}):
            self.viewer.set_filters(['distances.py'])
            x, y, _ = self.publish()['result']
            self.assertAlmostEqual(x, .1)
            self.assertAlmostEqual(y, .5)
            self.assertIsNone(self.publish(3)['result'])
            state = self.viewer.snapshot(query={'tag': ['3']})
            self.assertEqual((state['rows'], state['filtered_rows'], state['filtered_bad']), (1, 0, 1))

    def test_csv_and_multitag_replay(self):
        with TemporaryDirectory() as directory:
            csv = Path(directory) / 'fix_test.csv'
            csv.write_text('wall,x,y\n100,1,2\n101,2,3\n', encoding='utf-8')
            viewer = WebViewer(CONFIG, filter_modules=self.modules, playback=LogPlayback(csv))
            query = {'filters': [json.dumps(['counter.py'])], 'all': ['1']}
            state = viewer.snapshot(1, query=query)
            self.assertEqual([p[1] for p in state['filtered']], [2, 4])
            self.assertEqual(state['filtered_twr'], [])
            with closing(Logger(directory, CONFIG)) as log:
                for mac in (2, 3, 2):
                    log.record_fix(100., 1, 0., 0., 1., [0.]*3, [-70.]*4, 0, 0, tag_mac=mac)
            viewer = WebViewer(CONFIG, filter_modules=self.modules, playback=LogPlayback(log.path))
            state = viewer.snapshot(0, query=query)
            self.assertEqual([p[1] for p in state['filtered']], [1, 2])
            self.assertEqual([p[1] for p in state['other_trails'][3]['filtered']], [1])
            state = viewer.snapshot(0, query=dict(query, tag=['3']))
            self.assertEqual(state['filtered'][0][1], 1)

    def test_control_origin_and_registry(self):
        with closing(WebViewer(CONFIG, port=0, controls=SimpleNamespace(), filter_modules=self.modules)) as viewer:
            viewer.start()
            url = f'http://127.0.0.1:{viewer.port}'

            def post(selection, origin=url):
                request = Request(url+'/filters', data=json.dumps(selection).encode(),
                                  headers={'Origin': origin, 'Content-Type': 'application/json'})
                with urlopen(request, timeout=3) as response:
                    return json.load(response)

            self.assertEqual(post(['counter.py'])['selection'], ['counter.py'])
            for origin, selection, status in [('http://other', [], 403), (url, ['unknown.py'], 400)]:
                with self.assertRaises(HTTPError) as caught:
                    post(selection, origin)
                self.assertEqual(caught.exception.code, status)
                caught.exception.close()
            self.assertEqual(viewer.filter_revision, 1)
            self.assertEqual(post([])['selection'], [])

    def test_recorded_switch_replay_rewind_and_recompute(self):
        tracker = Tracker(0., 0., CONFIG, lambda _: (1., 2.))
        args = SimpleNamespace(device_metadata=None, mode=None, quiet=True, port=0,
                               span=None, trail=400, true_xy=None)
        session = RealtimeSession(args, CONFIG, tracker, filter_modules=self.modules)
        with TemporaryDirectory() as directory:
            with closing(Logger(directory, CONFIG)) as log:
                session.logger = log
                for i in range(5):
                    if i in (0, 2, 4):
                        session.viewer.set_filters({0: ['counter.py'], 2: ['counter.py', 'kalman.py'], 4: []}[i])
                    tracker.fixes.append(((100.+i, i, 1., 2., 3., [0.]*3, [-70.]*4), None))
                    session.publish_fixes(show=False)
            viewer = WebViewer(CONFIG, filter_modules=self.modules, playback=LogPlayback(log.path))
            def read(t, selection):
                return viewer.snapshot(t, query={'filters': [json.dumps(selection)]})['filtered']
            self.assertEqual([p[1] for p in read(1, 'recorded')], [2, 3])
            self.assertEqual([p[1] for p in read(2, 'recorded')], [2])
            self.assertEqual(read(4, 'recorded'), [])
            for t in (3, 1, 1, 4):
                self.assertEqual([p[1] for p in read(t, ['counter.py'])], list(range(2, 3+t)))
            self.assertEqual([p[1] for p in read(4, ['kalman.py'])], [1]*5)
            self.assertNotIn('filtered', viewer.snapshot(4))
            self.assertNotIn('view', viewer.snapshot(4))
