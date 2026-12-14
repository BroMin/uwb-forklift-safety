from contextlib import ExitStack
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch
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

    def test_cir_toggle_retries_and_accepts_the_echoed_usb_command(self):
        controller = DeviceControl()
        commands = []

        def send(command):
            commands.append(command)
            if len(commands) == 2:
                port.observe('CIR 0\rCIR: 0\r\n')
            return True

        with controller.connect('RX1', send) as port:
            with patch.object(port.condition, 'wait_for', side_effect=lambda matches, timeout: matches()):
                self.assertEqual(controller.set(dict(role='RX1', cir=False)), {'cir': False})
        self.assertEqual(commands, [b'CIR 0\r', b'CIR 0\r'])

    def test_global_cir_window_reaches_each_anchor_even_with_capture_off(self):
        controller = DeviceControl()
        commands = {}

        def open_port(name):
            def reply(command):
                commands[name] = command
                controller.ports[name].observe('CIRWIN 0 1016\rCIRWIN: 0 1016')
                return True
            return controller.connect(name, reply)

        with ExitStack() as stack:
            for name in ('RX1', 'RX2', 'RX3', 'RX4'):
                stack.enter_context(open_port(name)).observe('CIR: 0')
            with self.assertRaises(ValueError):
                controller.set(dict(role='CIR_WINDOW', before=32, after=1016))
            self.assertEqual(commands, {})
            self.assertEqual(controller.set(dict(role='CIR_WINDOW', before=0, after=1016)),
                             dict(before=0, after=1016))
            self.assertEqual(commands, dict.fromkeys(('RX1', 'RX2', 'RX3', 'RX4'), b'CIRWIN 0 1016\r'))
            self.assertEqual(controller.snapshot()['RX4'], dict(cir=False, before=0, after=1016))

    def test_wireless_tag_setting_waits_for_a_matching_blink_without_tag_j20(self):
        controller = DeviceControl(master='RX3')
        commands = []

        def send(command):
            commands.append(command)
            return True

        def receive_blink(condition, timeout):
            self.assertEqual(timeout, 26)
            self.assertFalse(condition())
            controller.observe_tag_period(11, 10000)
            self.assertFalse(condition())
            controller.observe_tag_period(42, 99)
            self.assertFalse(condition())
            controller.observe_tag_period(42, 10000)
            return condition()

        with controller.connect('RX3', send) as relay:
            controller.observe_tag_period(0, 75)
            self.assertEqual(controller.snapshot()['TAG_WIRELESS'], dict(anchor='RX3', period_ms=75))
            with (patch.object(relay.condition, 'wait_for', side_effect=receive_blink),
                  patch('host.classes.device_control.secrets.randbits', return_value=42)):
                self.assertEqual(controller.set(dict(role='TAG_WIRELESS', period_ms=10000)),
                                 dict(anchor='RX3', period_ms=10000))
            self.assertEqual(controller.snapshot()['TAG_WIRELESS']['period_ms'], 10000)
        self.assertEqual(commands, [b'TAGPERIOD 0000002A 10000\r'])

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
