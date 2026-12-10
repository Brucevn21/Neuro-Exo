"""Bridge request/reply format, against the simulated arm."""

import tempfile
import time
import unittest

from brain_bridge import handle
from controller import Runtime


class BridgeTests(unittest.TestCase):
    def test_requests_and_status_format(self):
        with tempfile.TemporaryDirectory() as logs:
            runtime = Runtime(logs)
            try:
                self.assertTrue(handle(runtime, "START assistive 2 40").startswith("ERR Fresh"))
                self.assertEqual(handle(runtime, "CONNECT sim"), "OK")
                time.sleep(0.3)
                ok, angle, *flags, cal_top, effort, result, message = handle(runtime, "STATUS").split(" ", 10)
                self.assertEqual((ok, flags[3], cal_top, result), ("OK", "1", "0", "-"))  # fresh, uncalibrated
                float(angle), float(effort)
                self.assertEqual(handle(runtime, "START neutral 2 5"), "OK")
                for _ in range(100):
                    if handle(runtime, "STATUS").split()[9] == "target_reached":
                        break
                    time.sleep(0.05)
                self.assertEqual(handle(runtime, "STATUS").split()[9], "target_reached")
                self.assertTrue(handle(runtime, "START bogus 1 1").startswith("ERR"))
                self.assertTrue(handle(runtime, "FOO").startswith("ERR unknown"))
            finally:
                runtime.close()

    def test_intent_is_read_once_over_tcp(self):
        import socket
        from brain_bridge import start_server
        with tempfile.TemporaryDirectory() as logs:
            runtime = Runtime(logs)
            server = start_server(runtime, 0)
            try:
                with socket.create_connection(server.server_address, timeout=5) as sock:
                    replies = sock.makefile()
                    ask = lambda: (sock.sendall(b"INTENT\n"), replies.readline().strip())[1]
                    self.assertEqual(ask(), "OK 0")
                    runtime.intent.set()  # the arm app's button
                    self.assertEqual(ask(), "OK 1")
                    self.assertEqual(ask(), "OK 0")  # reading cleared it
            finally:
                server.shutdown()
                server.server_close()
                runtime.close()


if __name__ == "__main__":
    unittest.main()
