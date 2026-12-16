import unittest

from host.classes.device_control import DeviceControl
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.schedule import schedule_command


class ScheduleTests(unittest.TestCase):
    def test_capacity_and_guard(self):
        for n in (1, 2, 5, 10, 25):
            delays = {str(i+2): (i+1)*2000 for i in reversed(range(n))}
            cmd = schedule_command(9, 55, 200, delays)
            self.assertEqual(len(cmd.split()), 4+n)
            self.assertEqual(cmd.split()[4], b'2:2000')
        for period, hz, slots in [(20, 1344, {'2': 2000}), (35, 400, {'2': 2000}),
                                  (20, 50, {'2': 2000, '3': 3999}), (20, 50, {'2': 17001}),
                                  (20, 50, {'1': 2000}), (20, 50, {'02': 2000}),
                                  (55, 0, dict(delays, **{'27': 52000}))]:
            with self.assertRaises(ValueError):
                schedule_command(1, period, hz, slots)

    def test_master_and_air_confirmation_are_independent(self):
        controller = DeviceControl(config=parse_run_config(DEFAULT_RUN_CONFIG))

        def send(command):
            name, value, *_ = command.decode().split()
            channel.observe(f'{name}: {value}')
            return True

        with controller.connect('RX1', send) as channel:
            commands = list(controller.startup_commands('RX1'))
            self.assertEqual(commands[-1][0], schedule_command(**controller.schedule))
            channel.send(commands[-1][0])
            self.assertTrue(controller.snapshot()['SCHEDULE']['accepted'])
            result = controller.set(dict(role='SCHEDULE', period_ms=20, hz=400, delays={'3': 4000, '2': 2000}))
            self.assertTrue(result['accepted'])
            self.assertEqual(result['confirmed'], {})
            controller.observe_schedule(2, result['revision']-1, 400)
            controller.observe_schedule(3, result['revision'], 200)
            self.assertEqual(controller.snapshot()['SCHEDULE']['confirmed'], {'3': 200})
