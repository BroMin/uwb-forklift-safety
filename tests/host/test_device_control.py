import json
from types import SimpleNamespace
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from host.classes.device_control import DeviceControl
from host.classes.web_viewer import WebViewer


class DeviceControlTests(unittest.TestCase):
    def test_only_valid_tag_periods_reach_the_port(self):
        controller = DeviceControl()
        sent = []

        def reply(command):
            sent.append(command)
            port.observe('TAGCFG: ' + command.decode().strip().split(' ', 1)[1])
            return True

        with controller.connect('TAG', reply) as port:
            for period in (0, 10_001, '75', -1, 1.5, True):
                with self.assertRaises(ValueError):
                    controller.set(dict(role='TAG', imu=True, period_ms=period))
            for period, imu in ((1, False), (10_000, True)):
                desired = dict(imu=imu, period_ms=period)
                self.assertEqual(controller.set(dict(role='TAG', **desired)), desired)
                self.assertEqual(controller.snapshot(), {'TAG': desired})
        self.assertEqual(sent, [b'TAGCFG 0 1\r', b'TAGCFG 1 10000\r'])
        self.assertEqual(controller.snapshot(), {})

    def test_http_requires_the_viewer_origin_and_a_code_for_direct_network_control(self):
        controller = DeviceControl()
        config = SimpleNamespace(anchor_positions_m={'RX1': [0, 0]}, master='RX1')
        viewer = WebViewer(config, port=0, controls=controller)
        self.addCleanup(viewer.close)
        viewer.start()
        url = f'http://127.0.0.1:{viewer.port}/controls'
        body = json.dumps(dict(role='RX1', cir=False)).encode()
        sent = []

        def reply(command):
            sent.append(command)
            port.observe('CIR: 0')
            return True

        def request(host, origin, code=''):
            headers = {'Content-Type': 'application/json', 'Origin': origin, 'X-UWB-Control': code, 'Host': host}
            with urlopen(Request(url, data=body, headers=headers), timeout=3) as response:
                return json.load(response)

        with controller.connect('RX1', reply) as port:
            local = f'127.0.0.1:{viewer.port}'
            with self.assertRaises(HTTPError) as foreign:
                request(local, 'https://other.example')
            self.assertEqual(foreign.exception.code, 403)
            foreign.exception.close()
            with self.assertRaises(HTTPError) as missing:
                request('pi.local', 'http://pi.local')
            self.assertEqual(missing.exception.code, 403)
            missing.exception.close()
            self.assertEqual(sent, [])
            self.assertEqual(request(local, 'http://' + local), {'cir': False})
            self.assertEqual(request('pi.local', 'http://pi.local', controller.access_code), {'cir': False})
            self.assertEqual(sent, [b'CIR 0\r', b'CIR 0\r'])
