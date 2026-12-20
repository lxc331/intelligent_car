import json
import tempfile
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path

from app_1_2.main import build_server


class BrowserApiTests(unittest.TestCase):
    def setUp(self):
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        root = Path(storage.name)
        settings = root / "settings.json"
        settings.write_text(json.dumps({
            "cars": [{"id": "CAR-1", "host": "192.0.2.1"}],
        }), encoding="utf-8")
        self.server = build_server(0, settings_path=settings, maps_path=root, offline=True)
        worker = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.03}, daemon=True
        )
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, *, origin, headers=None, body=None):
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            connection.request(method, path, body=body, headers={"Origin": origin, **(headers or {})})
            response = connection.getresponse()
            return response.status, response.getheader("Access-Control-Allow-Origin"), response.read()
        finally:
            connection.close()

    def test_static_dashboard_can_read_fleet_and_preflight_controls(self):
        origin = "http://127.0.0.1:8765"
        status, allowed, body = self.request("GET", "/api/fleet", origin=origin)
        self.assertEqual((status, allowed), (200, origin))
        self.assertEqual(json.loads(body)["vehicles"][0]["id"], "CAR-1")
        status, allowed, body = self.request(
            "OPTIONS", "/api/control/press", origin=origin,
            headers={
                "Access-Control-Request-Method": "POST",
                "Access-Control-Request-Headers": "content-type",
            },
        )
        self.assertEqual((status, allowed, body), (204, origin, b""))

    def test_post_from_other_origin_is_rejected_before_vehicle_dispatch(self):
        origin = "http://127.0.0.1:9000"
        status, allowed, _ = self.request(
            "POST", "/api/control/press", origin=origin,
            headers={"Content-Type": "text/plain"},
            body=json.dumps({"vehicle_id": "CAR-1", "action": "forward"}),
        )
        self.assertEqual((status, allowed), (403, None))

    def test_fleet_cruise_returns_four_blocked_results_when_backends_are_not_ready(self):
        origin = "http://127.0.0.1:8765"
        status, allowed, body = self.request(
            "POST", "/api/fleet/cruise/start", origin=origin,
            headers={"Content-Type": "application/json"},
            body=json.dumps({"request_id": "offline-test"}),
        )
        self.assertEqual((status, allowed), (409, origin))
        report = json.loads(body)
        self.assertFalse(report["ok"])
        self.assertEqual(report["state"], "blocked")
        self.assertEqual(report["request_id"], "offline-test")
        self.assertEqual([vehicle["number"] for vehicle in report["vehicles"]], [1, 2, 3, 4])
        self.assertTrue(all(not item["ready"] and not item["started"] for item in report["vehicles"]))

    def test_fleet_cruise_requires_a_request_id(self):
        status, _, _ = self.request(
            "POST", "/api/fleet/cruise/start", origin="http://127.0.0.1:8765",
            headers={"Content-Type": "application/json"}, body="{}",
        )
        self.assertEqual(status, 400)
