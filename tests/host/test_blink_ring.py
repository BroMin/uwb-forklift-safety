"""생산자와 소비자 사이 공유 버퍼의 포화와 순환 검증."""

import multiprocessing as mp
from threading import Thread
import time
import unittest

from host.classes.blink_pipeline import Blink
from host.classes.blink_ring import BlinkRing


class RingTests(unittest.TestCase):
    def test_wraparound_and_no_overwrite(self):
        ring = BlinkRing(mp.get_context('spawn'), capacity=1, size=112)
        with self.assertRaises(TimeoutError):
            ring.get(.001)
        items = [bytes([i]) * (i % 50 + 1) for i in range(200)]
        def write():
            for item in items:
                ring.put(item, True)

        producer = Thread(target=write, daemon=True)
        producer.start()
        end = time.monotonic()+2
        while not ring.blocked.value and time.monotonic() < end:
            time.sleep(.001)
        self.assertTrue(ring.blocked.value)
        self.assertEqual([ring.get(2) for _ in items], items)
        producer.join(2)
        self.assertFalse(producer.is_alive())
        self.assertEqual((ring.peak.value, ring.pending.value), (1, 0))

    def test_independent_sensor_and_blink_share_order(self):
        ring = BlinkRing(mp.get_context('spawn'), capacity=1, size=65536)
        with self.assertRaises(ValueError):
            ring.put(bytes(65536))
        ring.put('imu')
        ring.put(Blink(3, 255, 0, cir=[('RX1', {'iq': bytes(8192)})]), True)
        self.assertEqual(ring.pending.value, 1)
        self.assertEqual(ring.get(), 'imu')
        self.assertEqual(ring.get().mac, 3)
        self.assertEqual(ring.pending.value, 0)
