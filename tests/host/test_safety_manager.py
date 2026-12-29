"""동일 Blink의 계산 결과, 8구역 전달과 출력 실패를 실장비 없이 확인한다."""

from collections import deque
from contextlib import closing, redirect_stderr
from io import StringIO
from math import cos, sin, radians
import json
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from display.base import FIXED_PATTERN
from display.controller import MatrixOutput, UNKNOWN
from host.classes.blink_pipeline import Blink, BlinkPipeline
from host.classes.process_runtime import ProcessRuntime
from host.classes.safety_manager import SafetyInput, SafetyManager
from host.classes.web_viewer import WebViewer
from host.classes.zone import zone_state
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


CONFIG = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=[]))


class SafetyTests(unittest.TestCase):
    def test_rotated_board_center_and_sectors(self):
        # Rotate the default board by +90 degrees and translate its center to (10, 20).
        board = {name: (10 - (y + .225), 20 + (x + .25))
                 for name, (x, y) in CONFIG.anchor_positions_m.items()}
        for angle, sector in ((0, 1), (45, 0), (90, 6), (135, 3),
                              (180, 4), (-135, 5), (-90, 7), (-45, 2)):
            with self.subTest(angle=angle):
                manager = SafetyManager(board)
                theta = radians(angle)
                frame = SafetyInput(2, 7, 10., (10 - sin(theta), 20 + cos(theta)), {}, None, None, None)
                observation = manager.locate(frame)
                self.assertAlmostEqual(observation[2][0], cos(theta))
                self.assertAlmostEqual(observation[2][1], sin(theta))
                manager.observe(observation)
                sectors, stale = manager.evaluate(10., zone_state(None, None)['axes_m'])
                expected = ['off'] * 8
                expected[sector] = 'red'
                self.assertEqual(sectors, tuple(expected))
                self.assertEqual(stale, ())

    def test_boundaries_speed_and_multitag_staleness(self):
        axes = zone_state(0., 10.)['axes_m']
        for radius, color in ((3., 'red'), (3.001, 'yellow'), (4.5, 'yellow'),
                              (4.501, 'green'), (6., 'green'), (6.001, 'off')):
            manager = SafetyManager(CONFIG.anchor_positions_m)
            manager.observe((2, 10., (radius, 0.)))
            self.assertEqual(manager.evaluate(10., axes)[0][1], color)
        manager = SafetyManager(CONFIG.anchor_positions_m)
        self.assertEqual(manager.evaluate(10., axes), (UNKNOWN, ()))
        manager.observe((2, 10., (6.5, 0.)))
        self.assertEqual(manager.evaluate(10., axes)[0][1], 'off')
        expanded = zone_state(10/3.6, 10.)['axes_m']
        self.assertEqual(manager.evaluate(10., expanded)[0][1], 'red')
        manager.observe((3, 10., (4., 0.)))
        manager.observe((4, 10., (0., -2.)))
        sectors, stale = manager.evaluate(10., axes)
        self.assertEqual(sectors[1], 'yellow')
        self.assertEqual(sectors[7], 'red')
        self.assertEqual(stale, ())
        manager.observe((3, 11., None))
        self.assertEqual(manager.evaluate(11.99, axes), (sectors, ()))
        self.assertEqual(manager.evaluate(12., axes), (sectors, (2, 3, 4)))
        manager.observe((3, 12.1, (1., 0.)))
        current, stale = manager.evaluate(12.1, axes)
        self.assertEqual(current[1], 'red')
        self.assertEqual(stale, (2, 4))

    def test_blink_result_is_joined_without_inference_replay_or_stale_position(self):
        with closing(WebViewer(CONFIG)) as viewer:
            network = Mock()
            network.runners = {'cnn': Mock(enabled=True)}
            inference = {'cnn': {'RX1': object()}}
            network.match.return_value = inference
            viewer.networks = network
            manager = Mock()
            manager.locate.side_effect = [(2, 10., (.1, .2)), (3, 10., None)]
            viewer.publish_detection = Mock()
            session = SimpleNamespace(config=CONFIG, viewer=viewer, safety=manager, quiet=True, performance=None,
                                      publish_one=Mock(side_effect=[{'result': (.1, .2, .3)}, {'result': None}]))
            pipe = BlinkPipeline(session)
            for anchor, speed in zip(('RX1', 'RX2', 'RX3'), (1., 3., 2.)):
                viewer._anchor_imu[anchor].append({'wall_s': 9.99, 'speed_mps': speed})
            raw = [{'wall_s': 10., 'xyz_mg': [0, 0, 1000]}]
            cir = {'blink_seq': 7, 'rx_ts40': 42, 'wall_s': 10.}
            viewer.publish_tag_batch = Mock(return_value=[dict(raw[0], speed_mps=1.25)])
            for mac in (2, 3):
                group = Blink(mac, 7, 1, wall=10., ready_ns=1, tag_samples=raw,
                              events=[(viewer.publish_tag_batch, (mac, 'RX1', raw))], cir=[('RX1', cir)],
                              solve=lambda wall: ((wall, 7, 9., 8., 7., (), []), None))
                pipe.outstanding[mac] = deque([1])
                pipe._run_blink(group)
            first, second = [call.args[0] for call in manager.locate.call_args_list]
            self.assertEqual((first.tag_mac, first.blink_seq, first.position_m), (2, 7, (.1, .2)))
            self.assertEqual((first.board_speed_mps, first.tag_speed_mps), (2., 1.25))
            self.assertIs(first.inference, inference)
            self.assertEqual((second.tag_mac, second.position_m), (3, None))
            network.match.assert_called_with(3, {'RX1': cir})
            self.assertEqual(network.submit.call_count, 2)
            self.assertEqual([call.args[0] for call in viewer.publish_detection.call_args_list],
                             [(2, 10., (.1, .2)), (3, 10., None)])

    def test_output_process_and_web_use_same_sectors(self):
        with closing(WebViewer(CONFIG, port=0, output_only=True)) as viewer, patch('display.controller.open_display') as factory:
            driver = factory.return_value
            self.addCleanup(viewer.matrix.close)
            driver.model = 'PI5'
            viewer.matrix.start()
            factory.assert_called_once_with()
            viewer.start()
            output = SimpleNamespace(session=SimpleNamespace(viewer=viewer))
            for _ in range(2):
                ProcessRuntime._publish(output, [('detection', (2, time.time(), (1., 0.)))])
            self.assertEqual(driver.update.call_count, 2)  # 시작 시 소등과 변경 1회
            expected = ('off', 'red') + ('off',) * 6
            driver.update.assert_called_with(expected)
            with urlopen(f'http://127.0.0.1:{viewer.port}/data?after=-1', timeout=3) as response:
                state = json.load(response)['led_matrix']
            self.assertEqual(state['sectors'], list(expected))
            self.assertEqual(state['error'], '')
            self.assertEqual(state['device'], 'PI5 출력 활성')
            viewer.matrix.close()
            driver.close.assert_called_once()

    def test_zone_control_and_stale_panel_without_a_new_blink(self):
        with closing(WebViewer(CONFIG, port=0, controls=SimpleNamespace(access_code="test"))) as viewer:
            viewer.start()
            url = f'http://127.0.0.1:{viewer.port}'

            def post(radii, origin=url):
                command = Request(url + '/zones', json.dumps(dict(radii_m=radii)).encode(),
                                  headers={'Origin': origin, 'Content-Type': 'application/json'})
                with urlopen(command, timeout=3) as response:
                    return json.load(response)

            with patch('host.classes.web_viewer.time.time', return_value=100.):
                viewer.publish_detection((2, 100., (4., 0.)))
                self.assertEqual(viewer.matrix.state['sectors'][1], 'yellow')
                for radii, origin, status in (([6, 2, 3], url, 400), ([7, 6, 5], 'http://other', 403)):
                    with self.assertRaises(HTTPError) as error:
                        post(radii, origin)
                    error.exception.close()
                    self.assertEqual(error.exception.code, status)
                self.assertEqual(viewer.zone_revision, 0)
                state = post([7, 6, 5])
                self.assertEqual(state['zones']['revision'], 1)
                self.assertEqual(state['led_matrix']['sectors'][1], 'red')
                self.assertEqual(viewer.snapshot()['zones']['radii_m'], [7, 6, 5])
                self.assertEqual(CONFIG.detection_radii_m, (6., 4.5, 3.))
            with patch('host.classes.web_viewer.time.time', return_value=102.):
                viewer._check_detection_timeout()
                state = post([3, 2, 1])
                self.assertEqual(state['led_matrix']['stale_macs'], [2])
                self.assertEqual(state['led_matrix']['sectors'][1], 'red')
                viewer.set_matrix({'auto': False})
                viewer.set_matrix({'sector': 1, 'color': 'green'})
                viewer.publish_detection((2, 102., (4., 0.)))
                self.assertEqual(viewer.matrix.state['sectors'][1], 'green')
                state = viewer.set_matrix({'auto': True})['led_matrix']
                self.assertEqual(state['stale_macs'], ())
                self.assertEqual(state['sectors'], ('off',)*8)

    def test_manual_matrix_and_auto_restore(self):
        controls = SimpleNamespace(access_code="test")
        with closing(WebViewer(CONFIG, port=0, controls=controls)) as viewer, patch('display.controller.open_display') as factory:
            driver = factory.return_value
            driver.model = 'PI4'
            self.addCleanup(viewer.matrix.close)
            viewer.matrix.start()
            viewer.start()
            url = f'http://127.0.0.1:{viewer.port}'

            def post(payload, origin=url):
                request = Request(url + '/led-matrix', json.dumps(payload).encode(),
                                  headers={'Content-Type': 'application/json', 'Origin': origin})
                with urlopen(request, timeout=3) as response:
                    return json.load(response)['led_matrix']

            viewer.publish_matrix(FIXED_PATTERN)
            with self.assertRaises(HTTPError) as error:
                post({'auto': False}, 'http://other')
            error.exception.close()
            self.assertEqual(error.exception.code, 403)
            with self.assertRaises(HTTPError) as error:
                post({'sector': 1, 'color': 'red'})
            error.exception.close()
            self.assertEqual(error.exception.code, 409)
            manual = post({'auto': False})
            self.assertFalse(manual['auto'])
            self.assertTrue(manual['connected'])
            self.assertEqual(manual['sectors'], ['off'] * 8)
            for i, color in enumerate(FIXED_PATTERN):
                state = post({'sector': i, 'color': color})
            driver.update.assert_called_with(FIXED_PATTERN)
            self.assertEqual(state['sectors'], list(FIXED_PATTERN))
            self.assertEqual(state['revision'], manual['revision'] + 8)
            previous = driver.update.call_count
            viewer.publish_matrix(('red',) * 8)
            self.assertEqual(driver.update.call_count, previous)
            self.assertEqual(viewer.snapshot()['led_matrix']['sectors'], FIXED_PATTERN)
            post({'clear': True})
            driver.update.assert_called_with(('off',) * 8)
            post({'auto': True})
            driver.update.assert_called_with(('red',) * 8)
            self.assertTrue(viewer.snapshot()['led_matrix']['auto'])

    def test_manual_preview_validation(self):
        panel = MatrixOutput()
        panel.control({'auto': False})
        for invalid in (None, {'auto': 1}, {'clear': 1}, {'sector': 8, 'color': 'red'},
                        {'sector': False, 'color': 'off'}, {'sector': 1, 'color': 'unknown'},
                        {'sector': 1, 'color': 'green', 'auto': False}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                panel.control(invalid)
        self.assertFalse(panel.state['connected'])
        self.assertEqual(panel.state['sectors'], ('off',) * 8)
        self.assertEqual(panel.control({'sector': 2, 'color': 'green'})['sectors'][2], 'green')

    def test_unsupported_and_disconnected_panel_leave_preview_available(self):
        with redirect_stderr(StringIO()):
            panel = MatrixOutput()
            with patch('display.detect_pi_model', side_effect=RuntimeError('미지원 호스트')):
                panel.start()
            self.assertEqual(panel.state['error'], '미지원 호스트')
            self.assertIsNone(panel.driver)
            with patch('display.detect_pi_model', return_value='PI4'), patch.dict('sys.modules', {'rgbmatrix': None}):
                panel.start()
            self.assertIn('rgbmatrix', panel.state['error'])
            with patch('display.controller.open_display') as factory:
                panel = MatrixOutput()
                panel.start()
                factory.return_value.update.side_effect = OSError('link lost')
                panel.update(FIXED_PATTERN)
                self.assertEqual(panel.state['error'], 'link lost')
                self.assertEqual(panel.state['sectors'], FIXED_PATTERN)
                self.assertIsNone(panel.driver)
                factory.return_value.close.assert_called_once()
