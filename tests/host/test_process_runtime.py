"""멀티프로세스 모드의 공유 FIFO, 종료 배출과 계산 제어 회귀 시험."""

from dataclasses import replace
import multiprocessing as mp
import time
import unittest

from host.classes.blink_pipeline import Blink
from host.classes.blink_ring import BlinkRing
from host.classes.process_runtime import _compute, _worker
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.common.positioning import BlinkTiming
from host.realtime import build_parser


class ComputeProcessTests(unittest.TestCase):
    def test_commands_fifo_and_drain_in_spawned_process(self):
        ctx = mp.get_context('spawn')
        ring = BlinkRing(ctx, capacity=8, size=65536)
        self.addCleanup(ring.unlink)
        self.addCleanup(ring.close)
        cfg = replace(parse_run_config(DEFAULT_RUN_CONFIG), neural_networks=[], filters=['kalman.py'],
                      save_logs=False, uwb_performance_monitor=True, dynamic_delay_control=False)
        args = build_parser().parse_args(['--execution', 'processes'])
        reader, sender = ctx.Pipe(False)
        commands, settings = ctx.Pipe()
        commands.send((1, 'set_filters', ['unknown.py']))
        commands.send((2, 'set_filters', ['kalman.py']))
        commands.send((3, 'set_networks', []))
        commands.send((4, 'set_imu_filters', []))
        commands.send((5, 'zero_imu', {'target': 4}))
        commands.send((6, 'set_blink_skip', {'enabled': True}))
        commands.send((7, 'set_blink_skip', {'enabled': 0}))
        commands.send((8, 'set_blink_skip', {'enabled': False}))
        commands.send((9, 'set_positioning', dict(mode='2.5D', anchor_height_m=1.2,
                                                  tag_height_m=.98, height_side='below')))
        now = time.monotonic_ns()
        for mac in (3, 2, 3, 2):
            timing = BlinkTiming(1000, (1200, 1100, 1100, 1100), (0.,)*4, 4)
            solve = (255, timing, [-72.]*4, None, (now,)*4)
            ring.put(Blink(mac, 255, now, solve=solve, wall=time.time(), ready_ns=now), True)
        ring.put(None)
        worker = ctx.Process(target=_worker, args=(_compute, sender, (cfg, 0., 0., True), ring, settings, args))
        worker.start()
        sender.close()
        settings.close()
        replies, results, values = [], [], []
        try:
            while True:
                self.assertTrue(reader.poll(12), '계산 프로세스 응답 없음')
                kind, *data = reader.recv()
                if kind == 'error':
                    self.fail(data[0])
                if kind == 'done':
                    break
                if kind == 'reply':
                    if not replies:
                        self.assertFalse(data[2]['blink_skip']['enabled'])
                    replies.append(data[0])
                if kind == 'rows':
                    results.extend(data[0])
                    values.extend(data[1])
            worker.join(5)
            self.assertEqual(worker.exitcode, 0)
        finally:
            if worker.is_alive():
                worker.terminate()
                worker.join()
            worker.close()
            commands.close()
            reader.close()
        self.assertIsInstance(replies[0][-1], ValueError)
        self.assertTrue(all(row[-1] is None for row in replies[1:4]))
        self.assertIsInstance(replies[4][-1], ValueError)
        self.assertTrue(replies[5][3]['blink_skip']['enabled'])
        self.assertIsInstance(replies[6][-1], ValueError)
        self.assertFalse(replies[7][3]['blink_skip']['enabled'])
        self.assertEqual(replies[8][3]['positioning']['mode'], '2.5D')
        detections = [row[1] for row in results if row[0] == 'detection']
        self.assertEqual([mac for mac, _, _ in detections], [3, 2, 3, 2])
        self.assertTrue(all(point is not None for _, _, point in detections))
        results = [row for row in results if row[0] == 'fix']
        self.assertEqual([row[1] for row in results], [3, 2, 3, 2])
        self.assertTrue(all(row[2][8] == .98 and row[-1][-1]['result'][3] == .98 for row in results))
        self.assertTrue(all(row[-1][-1]['selection'] == ['kalman.py'] for row in results))
        self.assertEqual(sum(method == 'value' and data[0] == 'solve_us' for method, data in values), 4)
        self.assertEqual((ring.finished.value, ring.pending.value), (4, 0))
