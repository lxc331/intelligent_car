"""Offline contract, freshness, concurrent streams and cleanup checks."""

from http.client import HTTPConnection
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from carapp.core.dashboard_camera import DashboardCameraHub
from carapp.core.dashboard_feed import DashboardFeed, DashboardPoseCache, load_vehicles, VEHICLE_IDS
from controller.fleet_http import FleetHTTPServer, WEB_ORIGINS


# SOI, SOF0 with a 1x1 frame, EOI. No decoder is required by these transport tests.
JPEG = b"\xff\xd8\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00\xff\xd9"
VEHICLES = [dict(id=key, number=i, name="%d 号车" % i, endpoint="127.0.0.1",
                 http_port=8080, ws_port=9090, topic="/image_raw")
            for i, key in enumerate(VEHICLE_IDS, 1)]


class PoseCacheTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.cache = DashboardPoseCache("sandbox", clock=lambda: self.now)

    def payload(self, **extra):
        return dict(project_id="sandbox", frame_id="map", vehicles=[
            dict(vehicle_id=VEHICLE_IDS[0], x=1., y=-2., yaw=7., age_ms=100., **extra)])

    def test_age_includes_fetch_time_and_expires_on_monotonic_clock(self):
        self.cache.update(self.payload(), 99.8)
        pose = self.cache.snapshot()["vehicles"][0]
        self.assertAlmostEqual(pose["age_ms"], 300.)
        self.assertAlmostEqual(pose["yaw"], math.atan2(math.sin(7.), math.cos(7.)))
        self.now += 1.7
        self.assertEqual(self.cache.snapshot()["vehicles"], [])
        self.assertEqual(self.cache.snapshot()["project_id"], "sandbox")

    def test_repeated_source_reads_do_not_refresh_observation(self):
        payload = self.payload()
        self.cache.update(payload, self.now)
        self.now += 1.
        payload["vehicles"][0]["age_ms"] += 1000
        self.cache.update(payload, self.now)
        self.now += 1.
        self.assertEqual(self.cache.snapshot()["vehicles"], [])

    def test_unavailable_source_clears_immediately(self):
        self.cache.update(self.payload(), self.now)
        self.cache.clear("断线")
        self.assertEqual(self.cache.snapshot()["vehicles"], [])
        self.assertEqual(self.cache.snapshot()["source_status"], "waiting")

    def test_wrong_project_frame_invalid_numbers_age_and_unknown_id_are_hidden(self):
        changes = [("project_id", "other"), ("frame_id", "odom"),
                   ("vehicles", [])]
        for key, value in changes:
            payload = self.payload()
            payload[key] = value
            self.cache.update(payload, self.now)
            self.assertEqual(self.cache.snapshot()["vehicles"], [])
        for key, value in [("x", True), ("y", float("nan")), ("yaw", float("inf")),
                           ("age_ms", -1), ("age_ms", 2000), ("x", 10 ** 500),
                           ("vehicle_id", "all"), ("vehicle_id", [])]:
            with self.subTest(key=key, value=value):
                payload = self.payload()
                payload["vehicles"][0][key] = value
                self.cache.update(payload, self.now)
                self.assertEqual(self.cache.snapshot()["vehicles"], [])

    def test_vehicle_filter_and_individual_expiry(self):
        payload = self.payload()
        payload["vehicles"].append(dict(vehicle_id=VEHICLE_IDS[1], x=0., y=0., yaw=0., age_ms=1800))
        self.cache.update(payload, self.now)
        self.assertEqual(len(self.cache.snapshot(VEHICLE_IDS[1])["vehicles"]), 1)
        self.now += .3
        self.assertEqual([p["vehicle_id"] for p in self.cache.snapshot()["vehicles"]], [VEHICLE_IDS[0]])
        with self.assertRaises(KeyError):
            self.cache.snapshot("all")

    def test_config_only_contains_two_stable_ids_and_preserves_user_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            text = json.dumps({"cars": [dict(id=VEHICLE_IDS[0], sta_host="10.0.0.4"),
                                        dict(id="car3", host="10.0.0.6")]})
            path.write_text(text, encoding="utf-8")
            vehicles = load_vehicles(path)
            self.assertEqual([v["id"] for v in vehicles], list(VEHICLE_IDS))
            self.assertEqual([v["number"] for v in vehicles], [1, 2])
            self.assertEqual(vehicles[0]["endpoint"], "10.0.0.4")
            self.assertEqual(path.read_text(encoding="utf-8"), text)


class CameraHubTests(unittest.TestCase):
    def setUp(self):
        self.hub = DashboardCameraHub(VEHICLES)
        self.addCleanup(self.hub.close)

    def test_start_is_idempotent_and_each_vehicle_has_one_upstream(self):
        factory = lambda *args, **kwargs: SimpleNamespace(
            start=lambda: None, stop=lambda: None, join=lambda **kw: None)
        with patch.object(self.hub, "_factory", side_effect=factory) as create:
            self.hub.start()
            self.hub.start()
            self.assertEqual(create.call_count, 2)

    def test_only_fresh_jpeg_is_accepted_and_clients_share_same_bytes(self):
        key = VEHICLE_IDS[0]
        self.hub._receive(key, time.monotonic(), JPEG, "png")
        self.assertFalse(self.hub.reachable(key))
        self.hub._receive(key, time.monotonic() - 2., JPEG, "jpeg")
        self.assertIsNone(self.hub.wait_frame(key, timeout=.01))
        self.hub._receive(key, time.monotonic(), JPEG, "jpeg")
        self.assertTrue(self.hub.reachable(key))
        one, two = self.hub.wait_frame(key), self.hub.wait_frame(key)
        self.assertIs(one[2], two[2])
        self.assertIsNone(self.hub.wait_frame(key, after=one[0], timeout=.01))

    def test_close_wakes_waiters_and_clears_old_frames(self):
        result = []
        thread = threading.Thread(target=lambda: result.append(self.hub.wait_frame(VEHICLE_IDS[0], timeout=10)))
        thread.start()
        self.hub.close()
        thread.join(timeout=.5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result, [None])
        self.assertFalse(self.hub.reachable(VEHICLE_IDS[0]))


class HTTPTests(unittest.TestCase):
    def setUp(self):
        self.hub = DashboardCameraHub(VEHICLES)
        self.feed = DashboardFeed(VEHICLES, self.hub, project_id="sandbox")
        self.server = FleetHTTPServer(("127.0.0.1", 0), self.feed, self.hub)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": .02}, daemon=True)
        self.thread.start()
        self.addCleanup(self.close_server)

    def close_server(self):
        self.server.shutdown()
        self.server.server_close()
        self.hub.close()
        self.thread.join(timeout=1.)

    def connect(self):
        return HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)

    def request(self, path, method="GET", headers=None):
        conn = self.connect()
        try:
            conn.request(method, path, headers=headers or {})
            response = conn.getresponse()
            data = response.read()
            return response.status, dict(response.getheaders()), json.loads(data) if data else None
        finally:
            conn.close()

    def test_fleet_fields_are_typed_and_include_only_cars_one_two(self):
        code, _headers, payload = self.request("/api/fleet")
        self.assertEqual(code, 200)
        self.assertEqual([v["id"] for v in payload["vehicles"]], list(VEHICLE_IDS))
        for vehicle in payload["vehicles"]:
            self.assertIs(type(vehicle["number"]), int)
            for field in ("online", "camera_reachable", "ros_reachable"):
                self.assertIs(type(vehicle[field]), bool)
        self.hub._receive(VEHICLE_IDS[0], time.monotonic(), JPEG, "jpeg")
        self.assertTrue(self.request("/api/fleet")[2]["vehicles"][0]["camera_reachable"])

    def test_both_origins_get_cors_on_success_error_and_preflight(self):
        for origin in WEB_ORIGINS:
            for path, expected in (("/api/fleet", 200), ("/api/fleet/poses", 200),
                                   ("/api/camera/stream", 400), ("/missing", 404)):
                code, headers, _ = self.request(path, headers={"Origin": origin})
                self.assertEqual(code, expected)
                self.assertEqual(headers["Access-Control-Allow-Origin"], origin)
            for path in ("/api/fleet", "/api/fleet/poses", "/api/camera/stream"):
                code, headers, _ = self.request(path, "OPTIONS", {
                    "Origin": origin, "Access-Control-Request-Method": "GET",
                    "Access-Control-Request-Headers": "Content-Type"})
                self.assertEqual(code, 204)
                self.assertEqual(headers["Access-Control-Allow-Origin"], origin)
                self.assertIn("GET", headers["Access-Control-Allow-Methods"])
                self.assertEqual(headers["Access-Control-Allow-Headers"], "Content-Type")
        self.assertNotIn("Access-Control-Allow-Origin", self.request("/api/fleet", headers={
            "Origin": "http://evil.example"})[1])

    def test_no_image_returns_503_json_with_cors_and_releases_client(self):
        origin = next(iter(WEB_ORIGINS))
        code, headers, payload = self.request("/api/camera/stream?vehicle_id=" + VEHICLE_IDS[0],
                                              headers={"Origin": origin})
        self.assertEqual(code, 503)
        self.assertIn("application/json", headers["Content-Type"])
        self.assertEqual(headers["Access-Control-Allow-Origin"], origin)
        self.assertIn("error", payload)
        self.assertEqual(self.hub.client_count(VEHICLE_IDS[0]), 0)

    def test_ids_and_readonly_boundary(self):
        for path, code in (("/api/camera/stream", 400),
                           ("/api/camera/stream?vehicle_id=all", 404),
                           ("/api/camera/stream?vehicle_id=", 400),
                           ("/api/fleet/poses?vehicle_id=a&vehicle_id=b", 400)):
            self.assertEqual(self.request(path)[0], code)
        for method in ("POST", "PUT", "PATCH", "DELETE"):
            self.assertEqual(self.request("/api/control/press", method)[0], 405)

    def test_two_streams_share_latest_frame_without_blocking_json_and_release_on_disconnect(self):
        key = VEHICLE_IDS[0]
        self.hub._receive(key, time.monotonic(), JPEG, "jpeg")
        connections = [self.connect(), self.connect()]
        try:
            for conn in connections:
                conn.request("GET", "/api/camera/stream?vehicle_id=" + key,
                             headers={"Origin": "http://127.0.0.1:8765"})
                response = conn.getresponse()
                self.assertEqual(response.status, 200)
                self.assertEqual(response.getheader("Content-Type"),
                                 "multipart/x-mixed-replace; boundary=frame")
                self.assertEqual(response.getheader("Access-Control-Allow-Origin"), "http://127.0.0.1:8765")
                self.assertEqual(response.readline(), b"--frame\r\n")
                self.assertEqual(response.readline(), b"Content-Type: image/jpeg\r\n")
                length = int(response.readline().split(b":")[1])
                self.assertEqual(response.readline(), b"\r\n")
                self.assertEqual(response.read(length), JPEG)
                self.assertEqual(response.read(2), b"\r\n")
                # A slower upstream still yields a fresh repeated frame at 20 fps.
                started_frame = time.monotonic()
                self.assertEqual(response.readline(), b"--frame\r\n")
                self.assertLess(time.monotonic() - started_frame, .3)
                response.close()
            started = time.monotonic()
            self.assertEqual(self.request("/api/fleet/poses")[0], 200)
            self.assertLess(time.monotonic() - started, .5)
        finally:
            for conn in connections:
                conn.close()
        deadline = time.monotonic() + 2.
        while self.hub.client_count(key) and time.monotonic() < deadline:
            self.hub._receive(key, time.monotonic(), JPEG, "jpeg")
            time.sleep(.05)
        self.assertEqual(self.hub.client_count(key), 0)


if __name__ == "__main__":
    unittest.main()
