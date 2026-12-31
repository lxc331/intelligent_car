import base64
import json
import tempfile
import threading
import unittest
from http.client import HTTPConnection
from pathlib import Path

from app_sandbox.core.violations import ViolationStore
from app_sandbox.http_api import build_server

JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 40
PNG = b"\x89PNG\r\n\x1a\n" + b"\x00" * 40
ORIGIN = "http://127.0.0.1:8765"


class ViolationStoreTests(unittest.TestCase):
    def setUp(self):
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.root = Path(storage.name)

    def test_store_persists_and_prunes_old_records(self):
        store = ViolationStore(self.root, max_records=2)
        first, _ = store.add(JPEG, {"violation_type": "闯红灯", "capture_id": "a"})
        second, _ = store.add(PNG, {"violation_type": "违停"})
        third, _ = store.add(JPEG, {"violation_type": "逆行"})
        self.assertEqual([item["id"] for item in store.list(10)], [third["id"], second["id"]])
        self.assertNotIn("vehicle", third)
        self.assertFalse((self.root / f"{first['id']}.jpg").exists())
        reloaded = ViolationStore(self.root, max_records=2)
        self.assertEqual([item["id"] for item in reloaded.list(10)], [third["id"], second["id"]])
        self.assertEqual(reloaded.get_image(second["id"])[0], PNG)
        self.assertEqual(reloaded.get_image(second["id"])[1], "image/png")

    def test_duplicate_capture_id_returns_existing_record(self):
        store = ViolationStore(self.root)
        first, duplicate = store.add(JPEG, {"capture_id": "same"})
        again, duplicate_again = store.add(JPEG, {"capture_id": "same"})
        self.assertFalse(duplicate)
        self.assertTrue(duplicate_again)
        self.assertEqual(first["id"], again["id"])
        self.assertEqual(len(store.list(10)), 1)

    def test_captured_at_accepts_iso_epoch_and_falls_back(self):
        store = ViolationStore(self.root)
        iso, _ = store.add(JPEG, {"captured_at": "2026-12-27T19:30:00+08:00"})
        epoch, _ = store.add(JPEG, {"captured_at": 1798370000000})
        invalid, _ = store.add(JPEG, {"captured_at": "not-a-time"})
        self.assertEqual(iso["captured_at"], "2026-12-27T19:30:00+08:00")
        self.assertRegex(epoch["captured_at"], r"^2026-12-\d\dT\d\d:\d\d:\d\d[+-]\d\d:\d\d$")
        self.assertTrue(invalid["captured_at"])


class ViolationApiTests(unittest.TestCase):
    def setUp(self):
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.store_dir = Path(storage.name) / "violations"
        self.server = build_server(
            0, host="127.0.0.1", maps_path=Path(storage.name) / "maps",
            store_dir=self.store_dir, max_image_bytes=4096, offline=True,
        )
        worker = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.03}, daemon=True
        )
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, *, body=None, headers=None):
        connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            connection.request(method, path, body=body, headers=headers or {})
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally:
            connection.close()

    def test_multipart_upload_list_image_and_cors(self):
        boundary = "----clawpi-test-boundary"
        parts = [
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"violation_type\"\r\n\r\n闯红灯\r\n".encode(),
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"location\"\r\n\r\nA 路口\r\n".encode(),
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"note\"\r\n\r\n路口东侧\r\n".encode(),
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"captured_at\"\r\n\r\n2026-12-27T19:30:00+08:00\r\n".encode(),
            (
                f"--{boundary}\r\nContent-Disposition: form-data; name=\"image\"; "
                "filename=\"shot.jpg\"\r\nContent-Type: image/jpeg\r\n\r\n"
            ).encode() + JPEG + b"\r\n",
            f"--{boundary}--\r\n".encode(),
        ]
        status, headers, body = self.request(
            "POST", "/api/violations", body=b"".join(parts),
            headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
        )
        self.assertEqual(status, 201, body)
        created = json.loads(body)
        self.assertTrue(created["ok"])
        record = created["record"]
        self.assertNotIn("vehicle", record)
        self.assertEqual(record["violation_type"], "闯红灯")
        self.assertEqual(record["location"], "A 路口")
        self.assertEqual(record["note"], "路口东侧")
        self.assertEqual(record["captured_at"], "2026-12-27T19:30:00+08:00")
        self.assertEqual(record["image_url"], f"/api/violations/{record['id']}/image")

        status, headers, body = self.request(
            "GET", "/api/violations?limit=5", headers={"Origin": ORIGIN}
        )
        self.assertEqual(status, 200)
        self.assertEqual(headers.get("Access-Control-Allow-Origin"), ORIGIN)
        listing = json.loads(body)
        self.assertEqual(listing["count"], 1)
        self.assertEqual(listing["items"][0]["id"], record["id"])

        status, headers, body = self.request("GET", record["image_url"])
        self.assertEqual(status, 200)
        self.assertEqual(headers.get("Content-Type"), "image/jpeg")
        self.assertEqual(body, JPEG)

        status, _, _ = self.request(
            "OPTIONS", "/api/violations", headers={
                "Origin": ORIGIN,
                "Access-Control-Request-Method": "POST",
                "Access-Control-Request-Headers": "content-type",
            },
        )
        self.assertEqual(status, 204)

    def test_json_base64_upload_and_capture_id_deduplication(self):
        payload = {
            "image_base64": "data:image/png;base64," + base64.b64encode(PNG).decode(),
            "type": "逆行",
            "place": "B 路段",
            "timestamp": 1798370000,
            "capture_id": "host-a-001",
        }
        body = json.dumps(payload).encode()
        status, _, raw = self.request(
            "POST", "/api/violations", body=body,
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(status, 201, raw)
        record = json.loads(raw)["record"]
        self.assertEqual(record["violation_type"], "逆行")
        self.assertEqual(record["location"], "B 路段")
        self.assertEqual(record["content_type"], "image/png")

        status, _, raw = self.request(
            "POST", "/api/violations", body=body,
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(status, 200, raw)
        self.assertTrue(json.loads(raw)["duplicate"])
        listing = json.loads(self.request("GET", "/api/violations")[2])
        self.assertEqual(listing["count"], 1)

    def test_raw_image_upload_uses_query_metadata(self):
        status, _, raw = self.request(
            "POST", "/api/violations?violation_type=%E8%BF%9D%E5%81%9C&location=%E5%81%9C%E8%BD%A6%E7%BA%BF&note=%E5%8D%A0%E7%94%A8%E8%BD%A6%E9%81%93",
            body=JPEG, headers={"Content-Type": "image/jpeg"},
        )
        self.assertEqual(status, 201, raw)
        record = json.loads(raw)["record"]
        self.assertEqual(record["violation_type"], "违停")
        self.assertEqual(record["location"], "停车线")
        self.assertEqual(record["note"], "占用车道")

    def test_rejects_invalid_uploads(self):
        status, _, _ = self.request(
            "POST", "/api/violations", body=b"not an image",
            headers={"Content-Type": "image/jpeg"},
        )
        self.assertEqual(status, 415)

        status, _, _ = self.request(
            "POST", "/api/violations",
            body=json.dumps({"type": "测试"}).encode(),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(status, 400)

        status, _, _ = self.request(
            "POST", "/api/violations",
            body=json.dumps({"image_base64": "@@@not-base64@@"}).encode(),
            headers={"Content-Type": "application/json"},
        )
        self.assertEqual(status, 400)

        status, _, _ = self.request(
            "POST", "/api/violations", body=b"hello",
            headers={"Content-Type": "text/plain"},
        )
        self.assertEqual(status, 415)

        status, _, _ = self.request(
            "POST", "/api/violations", body=JPEG,
            headers={"Content-Type": "image/jpeg", "Origin": "http://evil.example"},
        )
        self.assertEqual(status, 403)

        status, _, _ = self.request(
            "POST", "/api/violations", body=JPEG + b"\x00" * 4200,
            headers={"Content-Type": "image/jpeg"},
        )
        self.assertEqual(status, 413)

        status, _, _ = self.request("GET", "/api/violations/abcdef-123456/image")
        self.assertEqual(status, 404)

    def test_health_reports_receiver(self):
        status, _, raw = self.request("GET", "/api/health")
        self.assertEqual(status, 200)
        health = json.loads(raw)
        self.assertTrue(health["ok"])
        self.assertEqual(health["service"], "app_sandbox")
        self.assertEqual(health["port"], self.server.server_port)


if __name__ == "__main__":
    unittest.main()
