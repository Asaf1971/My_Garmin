"""Tests for the isolated AMOLED UDP listener."""

import json
from pathlib import Path
import queue
import socket
import subprocess
import sys
import threading
import unittest


_SIMULATOR_DIR = Path(__file__).resolve().parents[1] / "amoled_Pysim"
sys.path.insert(0, str(_SIMULATOR_DIR))
import amoled_udp_listener as listener


class UdpListenerTests(unittest.TestCase):
    def test_validate_fields(self):
        message = {"seq": 7, "timestamp_ms": 1234,
                   "source": "AMOLED_UDP_TEST", "dummy": {"value": 42}}
        self.assertEqual(listener.parse_packet(json.dumps(message).encode()), message)
        for field, value in (("seq", True), ("timestamp_ms", -1),
                             ("source", "other"), ("dummy", None)):
            invalid = dict(message, **{field: value})
            with self.subTest(field=field), self.assertRaises(ValueError):
                listener.parse_packet(json.dumps(invalid).encode())

    def test_listener_reports_invalid_and_receives_valid_datagram(self):
        process = subprocess.Popen(
            [sys.executable, "-u", str(_SIMULATOR_DIR / "amoled_udp_listener.py"),
             "--port", "0"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        self.addCleanup(process.stdout.close)
        self.addCleanup(process.wait)
        self.addCleanup(process.terminate)
        lines = queue.Queue()
        threading.Thread(target=lambda: [lines.put(line) for line in process.stdout],
                         daemon=True).start()
        ready = lines.get(timeout=10)
        port = int(ready.strip().rsplit(":", 1)[1])
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(b"\xff", ("127.0.0.1", port))
            self.assertIn("invalid packet", lines.get(timeout=5))
            sender.sendto(b"[" * 2000, ("127.0.0.1", port))
            self.assertIn("invalid packet", lines.get(timeout=5))
            sender.sendto(
                b'{"seq":7,"timestamp_ms":1234,"source":"AMOLED_UDP_TEST",'
                b'"dummy":{"value":42}}', ("127.0.0.1", port),
            )
            result = lines.get(timeout=5)
        self.assertIn("127.0.0.1:", result)
        self.assertIn('"seq":7', result)
        self.assertIn('"timestamp_ms":1234', result)


if __name__ == "__main__":
    unittest.main()
