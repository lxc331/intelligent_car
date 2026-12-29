import json
import tempfile
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path

from app_1_2.main import build_server

ORIGIN = "http://127.0.0.1:8765"


class FakePower:
    def __init__(self, result=(True, "已下发关机指令")):
        self.result = result
        self.calls = []

    def shutdown(self, host, username, password, port):
        self.calls.append((host, username, port))
        return self.result


class PowerApiTests(unittest.TestCase):
    def setUp(self):
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        root = Path(storage.name)
        settings = root / "settings.json"
        settings.write_text(json.dumps({
            "cars": [
                {
                    "id": "CAR-1",
                    "name": "1 号车",
                    "host": "192.0.2.1",
                    "sta_host": "192.168.167.118",
                }
            ],
            "terminal": {"username": "pi", "port": 22},
        }), encoding="utf-8")
        self.server = build_server(0, settings_path=settings, maps_path=root, offline=True)
        self.server.services.power = FakePower()
        worker = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.03}, daemon=True
        )
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def post(self, payload, *, origin=ORIGIN):
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            headers = {"Content-Type": "application/json"}
            if origin is not None:
                headers["Origin"] = origin
            connection.request(
                "POST", "/api/vehicle/shutdown",
                body=json.dumps(payload), headers=headers,
            )
            response = connection.getresponse()
            return response.status, response.getheader("Access-Control-Allow-Origin"), response.read()
        finally:
            connection.close()

    def test_shutdown_uses_configured_vehicle_address_and_terminal(self):
        status, allowed, body = self.post({"vehicle_id": "CAR-1"})
        self.assertEqual((status, allowed), (200, ORIGIN))
        report = json.loads(body)
        self.assertTrue(report["ok"])
        self.assertEqual(report["vehicle_id"], "CAR-1")
        self.assertEqual(report["detail"], "已下发关机指令")
        self.assertEqual(self.server.services.power.calls, [("192.168.167.118", "pi", 22)])

    def test_shutdown_failure_returns_reason(self):
        self.server.services.power = FakePower((False, "无法连接 192.168.167.118：超时"))
        status, _, body = self.post({"vehicle_id": "CAR-1"})
        self.assertEqual(status, 409)
        report = json.loads(body)
        self.assertFalse(report["ok"])
        self.assertIn("无法连接", report["reason"])

    def test_shutdown_validates_vehicle_and_origin(self):
        status, _, _ = self.post({})
        self.assertEqual(status, 400)
        status, _, _ = self.post({"vehicle_id": "unknown"})
        self.assertEqual(status, 404)
        status, _, _ = self.post({"vehicle_id": "CAR-1"}, origin="http://127.0.0.1:9000")
        self.assertEqual(status, 403)
        self.assertEqual(self.server.services.power.calls, [])

    def test_shutdown_unavailable_in_offline_mode(self):
        self.server.services.power = None
        status, _, body = self.post({"vehicle_id": "CAR-1"})
        self.assertEqual(status, 503)
        self.assertIn("未启用", json.loads(body)["reason"])


if __name__ == "__main__":
    unittest.main()
