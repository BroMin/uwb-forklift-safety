from base64 import b64encode
import multiprocessing as mp
import threading
import unittest
from multiprocessing import Pipe
from unittest.mock import Mock

import numpy as np

from host.networks.process import RemoteNetworks, serve_networks
from host.networks.runtime import Networks


class NetworkProcessTests(unittest.TestCase):
    def connect(self, files):
        parent, child = Pipe()
        thread = threading.Thread(target=serve_networks, args=(child, files), daemon=True)
        thread.start()
        self.addCleanup(parent.close)
        self.addCleanup(lambda: thread.join(2))
        return parent, thread

    def test_spawned_models_preserve_results_order_and_control(self):
        ctx = mp.get_context("spawn")
        files = ["cnn_nlos.py", "cae_nlos.py"]
        client, server = ctx.Pipe()
        worker = ctx.Process(target=serve_networks, args=(server, files))
        worker.start()
        server.close()
        try:
            self.assertTrue(client.poll(15))
            timing = Mock()
            remote = RemoteNetworks(files, timing, client)
            local = Networks(files)
            row = dict(wall_s=100., blink_seq=255, rx_ts40=98, sample_start=0, fp_index_q6=50 * 64,
                       iq48_base64=b64encode(bytes(50*6) + bytes.fromhex("ff0000000000") + bytes(99*6)).decode())
            with self.assertRaises(ValueError):
                remote.select(["unknown"])
            for runtime in (remote, local):
                runtime.select(["cae_nlos", "cnn_nlos"])
                runtime.submit(2, "RX1", row)
            received = remote.match(2, {"RX1": row})
            expected = local.match(2, {"RX1": row})
            self.assertEqual(list(received), ["cae_nlos", "cnn_nlos"])
            for name in received:
                self.assertNotIn("RX1", remote.match(3, {"RX1": row})[name])
                self.assertNotIn("RX1", remote.match(2, {"RX1": dict(row, rx_ts40=99)})[name])
                self.assertEqual(remote.status()[name]["completed"], 1)
                self.assertIsNotNone(remote.runners[name].mean_us())
                for key, values in expected[name]["RX1"].values.items():
                    actual = received[name]["RX1"].values[key]
                    np.testing.assert_allclose(actual, values, atol=1e-6)
                    self.assertFalse(actual.flags.writeable)
            self.assertTrue(timing.observe.called)
            remote.select(["cnn_nlos"])
            self.assertFalse(remote.match(2, {"RX1": row})["cae_nlos"])
            remote.submit(3, "RX2", dict(row, iq48_base64="!"))
            self.assertEqual(remote.status()["cnn_nlos"]["failed"], 1)
            remote.submit(3, "RX2", row)
            self.assertEqual(remote.status()["cnn_nlos"]["completed"], 2)
            remote.close()
            worker.join(5)
            self.assertEqual(worker.exitcode, 0)
        finally:
            client.close()
            if worker.is_alive():
                worker.terminate()
                worker.join()
            worker.close()

    def test_empty_catalog_and_close(self):
        pipe, thread = self.connect([])
        remote = RemoteNetworks([], None, pipe)
        self.assertEqual(remote.catalog, [])
        self.assertEqual(remote.status(), {})
        remote.submit(1, 'A', {})
        self.assertEqual(remote.match(1, {}), {})
        remote.close()
        remote.close()
        thread.join(2)
        self.assertFalse(thread.is_alive())

    def test_initialization_error(self):
        pipe, thread = self.connect(['missing_model.py'])
        with self.assertRaisesRegex(RuntimeError, 'missing_model'):
            RemoteNetworks([], None, pipe)
        thread.join(2)
        self.assertFalse(thread.is_alive())

    def test_eof_stops_worker(self):
        pipe, thread = self.connect([])
        pipe.recv()
        pipe.close()
        thread.join(2)
        self.assertFalse(thread.is_alive())

    def test_status_and_match_are_local(self):
        pipe = Mock()
        pipe.recv.return_value = dict(catalog=[], status={}, means={}, results=[], timings=[])
        remote = RemoteNetworks([], None, pipe)
        remote.status()
        remote.match(1, {})
        pipe.send.assert_not_called()


if __name__ == '__main__':
    unittest.main()
