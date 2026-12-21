"""동일 Blink의 계산 결과, 6구역 전달과 출력 실패를 실장비 없이 확인한다."""

from collections import deque
from contextlib import closing, redirect_stderr
from io import StringIO
import json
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
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config


CONFIG = parse_run_config(dict(DEFAULT_RUN_CONFIG, neural_networks=[]))


class SafetyTests(unittest.TestCase):
    def test_placeholder_never_implies_safe(self):
        manager = SafetyManager()
        for mac, xy in ((2, (1., 0.)), (3, None), (2, (float('nan'), 1.))):
            frame = SafetyInput(mac, 7, 3., xy, {}, None, 2., 3.2)
            self.assertEqual(manager.evaluate(frame), UNKNOWN)
            self.assertEqual(manager.validate(frame), mac == 2 and xy[0] == 1.)
            self.assertGreater(manager.zones(frame)['axes_m'][0][0], 6.)

    def test_blink_result_is_joined_without_inference_replay_or_stale_position(self):
        with closing(WebViewer(CONFIG)) as viewer:
            network = Mock()
            network.runners = {'cnn': Mock(enabled=True)}
            inference = {'cnn': {'RX1': object()}}
            network.match.return_value = inference
            viewer.networks = network
            manager = Mock()
            manager.evaluate.return_value = FIXED_PATTERN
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
            first, second = [call.args[0] for call in manager.evaluate.call_args_list]
            self.assertEqual((first.tag_mac, first.blink_seq, first.position_m), (2, 7, (.1, .2)))
            self.assertEqual((first.board_speed_mps, first.tag_speed_mps), (2., 1.25))
            self.assertIs(first.inference, inference)
            self.assertEqual((second.tag_mac, second.position_m), (3, None))
            network.match.assert_called_with(3, {'RX1': cir})
            self.assertEqual(network.submit.call_count, 2)
            self.assertEqual(viewer.snapshot()['led_matrix']['sectors'], FIXED_PATTERN)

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
                ProcessRuntime._publish(output, [('matrix', FIXED_PATTERN)])
            self.assertEqual(driver.update.call_count, 2)  # 시작 시 소등과 변경 1회
            driver.update.assert_called_with(FIXED_PATTERN)
            with urlopen(f'http://127.0.0.1:{viewer.port}/data?after=-1', timeout=3) as response:
                state = json.load(response)['led_matrix']
            self.assertEqual(state['sectors'], list(FIXED_PATTERN))
            self.assertEqual(state['error'], '')
            self.assertEqual(state['device'], 'PI5 출력 활성')
            viewer.matrix.close()
            driver.close.assert_called_once()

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
            self.assertEqual(manual['sectors'], ['off'] * 6)
            for i, color in enumerate(FIXED_PATTERN):
                state = post({'sector': i, 'color': color})
            driver.update.assert_called_with(FIXED_PATTERN)
            self.assertEqual(state['sectors'], list(FIXED_PATTERN))
            self.assertEqual(state['revision'], manual['revision'] + 6)
            previous = driver.update.call_count
            viewer.publish_matrix(('red',) * 6)
            self.assertEqual(driver.update.call_count, previous)
            self.assertEqual(viewer.snapshot()['led_matrix']['sectors'], FIXED_PATTERN)
            post({'clear': True})
            driver.update.assert_called_with(('off',) * 6)
            post({'auto': True})
            driver.update.assert_called_with(('red',) * 6)
            self.assertTrue(viewer.snapshot()['led_matrix']['auto'])

    def test_manual_preview_validation(self):
        panel = MatrixOutput()
        panel.control({'auto': False})
        for invalid in (None, {'auto': 1}, {'clear': 1}, {'sector': 6, 'color': 'red'},
                        {'sector': False, 'color': 'off'}, {'sector': 1, 'color': 'unknown'},
                        {'sector': 1, 'color': 'green', 'auto': False}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                panel.control(invalid)
        self.assertFalse(panel.state['connected'])
        self.assertEqual(panel.state['sectors'], ('off',) * 6)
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
