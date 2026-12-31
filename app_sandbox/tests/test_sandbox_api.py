"""HTTP API tests for the slimmed sandbox backend."""

import json
import tempfile
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path

from app_sandbox.core.sandbox_service import SandboxService
from app_sandbox.http_api import build_server

ROOT = Path(__file__).resolve().parents[2]
SAMPLE_MAP_DIR = ROOT / "app" / "savedMap"
ORIGIN = "http://127.0.0.1:8765"


class _FakeReceiver:
    def __init__(self, port=8765, timeout=3.0):
        self.running = False

    def start(self):
        self.running = True
        return True

    def stop(self):
        self.running = False

    def snapshot(self):
        return {"state": {"h": "GREEN", "v": "RED", "seq": 1}, "peer": "127.0.0.1",
                "age": 0.1, "packets": 1, "bad": 0, "stale": False, "error": None}


class SandboxApiTests(unittest.TestCase):
    def setUp(self):
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.root = Path(storage.name)
        service = SandboxService({"signal": {"port": 8765, "timeout": 3}},
                                 receiver_factory=_FakeReceiver)
        service.start()
        self.addCleanup(service.stop)
        self.server = build_server(
            0, host="127.0.0.1", maps_path=SAMPLE_MAP_DIR,
            store_dir=self.root / "violations", offline=True,
            signal_service=service, max_image_bytes=4096,
        )
        worker = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.03}, daemon=True
        )
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, *, origin=None, headers=None, body=None):
        headers = dict(headers or {})
        if origin:
            headers["Origin"] = origin
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            return response.status, response.getheader("Access-Control-Allow-Origin"), response.read()
        finally:
            connection.close()

    def test_health_reports_app_sandbox(self):
        status, allowed, body = self.request("GET", "/api/health", origin=ORIGIN)
        self.assertEqual((status, allowed), (200, ORIGIN))
        health = json.loads(body)
        self.assertTrue(health["ok"])
        self.assertEqual(health["service"], "app_sandbox")
        self.assertEqual(health["port"], self.server.server_port)
        self.assertTrue(health["signal_running"])
        self.assertEqual(health["max_records"], 30)

    def test_sandbox_map_and_state_are_served_with_cors(self):
        status, allowed, body = self.request("GET", "/api/sandbox/map", origin=ORIGIN)
        self.assertEqual((status, allowed), (200, ORIGIN))
        payload = json.loads(body)
        self.assertTrue(payload["image"].startswith("data:image/png;base64,"))
        self.assertGreater(len(payload["nodes"]), 0)

        status, allowed, body = self.request("GET", "/api/sandbox/state", origin=ORIGIN)
        self.assertEqual((status, allowed), (200, ORIGIN))
        state = json.loads(body)
        self.assertEqual(state["signal"]["h"], "red")
        self.assertEqual([item["id"] for item in state["cameras"]],
                         ["roadside-1", "roadside-2"])

        status, allowed, body = self.request(
            "OPTIONS", "/api/sandbox/map", origin=ORIGIN,
            headers={"Access-Control-Request-Method": "GET"},
        )
        self.assertEqual((status, allowed), (204, ORIGIN))

    def test_removed_vehicle_endpoints_are_gone(self):
        for path in ("/api/fleet", "/api/fleet/poses", "/api/fleet/cruise/state",
                     "/api/camera/stream", "/api/logs", "/api/control/state"):
            with self.subTest(path=path):
                status, _, _ = self.request("GET", path, origin=ORIGIN)
                self.assertEqual(status, 404)
        status, _, _ = self.request(
            "POST", "/api/fleet/cruise/start", origin=ORIGIN,
            headers={"Content-Type": "application/json"}, body="{}",
        )
        self.assertEqual(status, 404)

    def test_post_from_other_origin_is_rejected(self):
        status, allowed, _ = self.request(
            "POST", "/api/violations", origin="http://evil.example",
            headers={"Content-Type": "image/jpeg"}, body=b"x",
        )
        self.assertEqual((status, allowed), (403, None))


if __name__ == "__main__":
    unittest.main()
