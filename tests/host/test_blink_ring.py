"""생산자와 소비자 사이 공유 버퍼의 포화와 순환 검증."""

import multiprocessing as mp
from threading import Thread
import time
import unittest

from host.classes.blink_pipeline import Blink
from host.classes.blink_ring import BlinkRing


def _roundtrip(ring, count, sender):
    try:
        sender.send([ring.get(5) for _ in range(count)])
    finally:
        ring.close()
        sender.close()


class RingTests(unittest.TestCase):
    def make_ring(self, **kwargs):
        ring = BlinkRing(mp.get_context('spawn'), **kwargs)
        self.addCleanup(ring.unlink)
        self.addCleanup(ring.close)
        return ring

    def test_empty_reuses_start_and_cleanup_is_idempotent(self):
        ring = self.make_ring(size=128)
        for _ in range(100):
            ring.put('small')
            self.assertEqual(ring.get(), 'small')
            self.assertEqual((ring.head.value, ring.tail.value), (0, 0))
        ring.close()
        ring.close()
        ring.unlink()
        ring.unlink()

    def test_spawn_preserves_fifo(self):
        ctx = mp.get_context('spawn')
        ring = self.make_ring(size=512, capacity=3)
        reader, sender = ctx.Pipe(duplex=False)
        child = ctx.Process(target=_roundtrip, args=(ring, 100, sender))
        child.start()
        sender.close()
        try:
            items = [bytes([i]) * (i % 80 + 1) for i in range(100)]
            for item in items:
                ring.put(item, True)
            self.assertTrue(reader.poll(10))
            self.assertEqual(reader.recv(), items)
            child.join(10)
            self.assertEqual(child.exitcode, 0)
        finally:
            if child.is_alive():
                child.terminate()
                child.join()
            child.close()
            reader.close()

    def test_wrap_with_nonempty_queue(self):
        ring = self.make_ring(size=112)
        ring.put(b'a' * 20)
        ring.put(b'b' * 20)
        self.assertEqual(ring.get(), b'a' * 20)
        ring.put(b'c' * 20)
        self.assertGreater(ring.tail.value, ring.size)
        self.assertEqual(ring.get(), b'b' * 20)
        self.assertEqual(ring.get(), b'c' * 20)

    def test_wraparound_and_no_overwrite(self):
        ring = self.make_ring(capacity=1, size=112)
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
        ring = self.make_ring(capacity=1, size=65536)
        with self.assertRaises(ValueError):
            ring.put(bytes(65536))
        ring.put('imu')
        ring.put(Blink(3, 255, 0, cir=[('RX1', {'iq': bytes(8192)})]), True)
        self.assertEqual(ring.pending.value, 1)
        self.assertEqual(ring.get(), 'imu')
        self.assertEqual(ring.get().mac, 3)
        self.assertEqual(ring.pending.value, 0)
