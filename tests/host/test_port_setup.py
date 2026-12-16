"""J20 시작 명령과 실시간 보고를 같은 수신 루프에서 처리한다."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from host.classes.device_control import DeviceControl
from host.classes.performance_monitor import MonitorCommand
from host.classes.realtime_session import PortSetup, reader
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.sensors import SensorLog


class PortSetupTests(unittest.TestCase):
    def setUp(self):
        self.controls = DeviceControl(config=parse_run_config(DEFAULT_RUN_CONFIG))

    def test_missing_and_wrong_replies_do_not_block_blinks_or_advance_setup(self):
        stop = Event()
        commands = []
        blink = b'JS0000{"LSTN":[41,88,01,26,00,FF,FF,02,00,00,00],"TS40":"0x0102030405","O":0,"rsl":-60.0,"fsl":-61.0}\r\n'
        steps = iter([
            (b'PERF 0\r', b''),
            (b'PERF 0\r', b'PERF 0\rPERF: 0 PM2\r\n'),
            (b'CIR 1\r', blink + b'CIR: 0\r\nCIRWIN: 32 128\r\n'),
            (b'CIR 1\r', b''),
            (b'CIR 1\r', b'CIR 1\rCIR: 1\r\n'),
            (b'CIRWIN\r', b'CIRWIN: 32 128\r\n'),
            (b'IMURATE 400\r', b'IMURATE: 50\r\n'),
            (b'IMURATE 400\r', b'IMURATE: 400\r\n'),
            (b'SYNCM 0\r', b'SYNCM: 0\r\n'),
        ])
        tracker = Mock(master='RX1')
        clock = Mock(return_value=0)

        def read(size):
            step = next(steps, None)
            if not step:
                self.assertFalse(self.controls.ports['RX3'].starting)
                stop.set()
                return b''
            command, reply = step
            self.assertEqual(commands[-1], command)
            clock.return_value += 0.6
            return reply

        def write(command):
            commands.append(command)
            return len(command)

        port = Mock(in_waiting=4096, read=read, write=write)
        with (patch('host.classes.realtime_session.open_serial_port', return_value=port),
              patch('time.monotonic', clock), redirect_stdout(StringIO())):
            reader(SimpleNamespace(SerialException=OSError), 'COM3', 'RX3', tracker, stop, SensorLog(),
                   controls=self.controls)
        tracker.on_lstn.assert_called_once()
        self.assertEqual(len(commands), 10)
        self.assertEqual(commands[-1], b'CIR 0\r')
        self.assertTrue(port.close.called)

    def test_retry_limit_and_schedule_revision(self):
        send = Mock(return_value=True)
        with (self.controls.connect('RX1', send, starting=True) as channel,
              MonitorCommand('RX1', send, None) as ack,
              patch('time.monotonic', return_value=0) as clock, redirect_stderr(StringIO()) as errors):
            setup = PortSetup(self.controls, channel, ack, None, None)
            ack.observe('PERF: 0 PM2')
            for i in range(4):
                clock.return_value = i
                setup.poll()
            self.assertEqual([c.args[0] for c in send.call_args_list], [b'PERF 0\r'] + [b'CIR 1\r']*3 + [b'CIRWIN\r'])
            self.assertIn('CIR 1', errors.getvalue())
            setup.observe('CIRWIN: 32 128')
            setup.poll()
            setup.observe('IMURATE: 400')
            setup.poll()
            version = self.controls.schedule['revision']
            setup.observe(f'SCHED: {version - 1}')
            setup.poll()
            self.assertTrue(channel.starting)
            setup.observe(f'SCHED: {version}')
            setup.poll()
            self.assertFalse(channel.starting)
            self.assertTrue(self.controls.snapshot()['SCHEDULE']['accepted'])
