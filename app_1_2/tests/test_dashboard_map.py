"""Overview map loading with extended road-network fields (turn_to/pickup/dropoff)."""
import json
import tempfile
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path

from app_1_2.core.dashboard_map import load_dashboard_map
from app_1_2.core.road_network import parse_road_network
from app_1_2.main import build_server

ROOT = Path(__file__).resolve().parents[2]
SAMPLE_MAP = ROOT / "app" / "savedMap" / "sandbox_track_20261102" / "sandbox.json"


class RoadNetworkExtendedFieldsTests(unittest.TestCase):
    def test_turn_to_and_pickup_dropoff_are_accepted(self):
        network = parse_road_network(
            "waypoints:\n"
            "  - id: 1\n"
            "    pose: [0, 0]\n"
            "    to: [2]\n"
            "    turn_to: {2: left}\n"
            "    pickup_point: true\n"
            "  - id: 2\n"
            "    pose: [1, 0]\n"
            "    to: [1]\n"
            "    turn_to: {1: right}\n"
            "    dropoff_point: true\n"
        )
        self.assertEqual(network.turn(1, 2), "left")
        self.assertEqual(network.turn(2, 1), "right")
        self.assertTrue(network.node(1).pickup_point)
        self.assertTrue(network.node(2).dropoff_point)

    def test_invalid_turn_direction_is_rejected(self):
        with self.assertRaises(ValueError):
            parse_road_network(
                "waypoints:\n"
                "  - id: 1\n"
                "    pose: [0, 0]\n"
                "    to: [2]\n"
                "    turn_to: {2: up}\n"
            )


class OverviewMapEndpointTests(unittest.TestCase):
    def test_sample_project_loads_and_http_endpoint_returns_map(self):
        self.assertTrue(SAMPLE_MAP.is_file())
        direct = load_dashboard_map(SAMPLE_MAP)
        self.assertGreater(len(direct["nodes"]), 0)
        self.assertGreater(len(direct["edges"]), 0)

        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            settings = root / "settings.json"
            settings.write_text(json.dumps({"cars": [{"id": "CAR-1", "host": "192.0.2.1"}]}), encoding="utf-8")
            server = build_server(
                0, settings_path=settings,
                maps_path=SAMPLE_MAP.parents[1], offline=True,
            )
            worker = threading.Thread(
                target=server.serve_forever, kwargs={"poll_interval": 0.03}, daemon=True
            )
            worker.start()
            try:
                connection = HTTPConnection("127.0.0.1", server.server_port, timeout=5)
                try:
                    connection.request(
                        "GET", "/api/sandbox/map",
                        headers={"Origin": "http://127.0.0.1:8765"},
                    )
                    response = connection.getresponse()
                    body = response.read()
                    self.assertEqual(response.status, 200, body.decode("utf-8", "replace"))
                    payload = json.loads(body)
                    self.assertEqual(payload["project_id"], direct["project_id"])
                    self.assertTrue(payload["image"].startswith("data:image/png;base64,"))
                finally:
                    connection.close()
            finally:
                server.shutdown()
                worker.join(2)
                server.server_close()


if __name__ == "__main__":
    unittest.main()
