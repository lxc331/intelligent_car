import json
import tempfile
import unittest
from pathlib import Path

from app_sandbox.core.sandbox_service import SandboxService


class FakeReceiver:
    def __init__(self, port=8765, timeout=3.0):
        self.port = port
        self.timeout = timeout
        self.running = False

    def start(self):
        self.running = True
        return True

    def stop(self):
        self.running = False

    def snapshot(self):
        return {
            "state": {
                "h": "GREEN",
                "v": "RED",
                "phase": "南北通行",
                "mask_hex": "0x000C",
                "seq": 42,
                "countdown": 3,
            },
            "peer": "192.168.167.155",
            "age": 0.2,
            "seq": 42,
            "packets": 10,
            "bad": 0,
            "stale": False,
            "error": None,
        }


class SandboxServiceTests(unittest.TestCase):
    def test_reads_signal_broadcast_and_optional_camera_urls(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "cameras.json"
            config.write_text(
                json.dumps(
                    {
                        "cameras": [
                            {
                                "id": "left",
                                "name": "左侧",
                                "url": "http://192.168.1.20/stream",
                            },
                            {"id": "right", "name": "右侧", "url": ""},
                        ]
                    }
                ),
                encoding="utf-8",
            )
            service = SandboxService(
                {"signal": {"port": 8765, "timeout": 3}},
                camera_config=config,
                receiver_factory=FakeReceiver,
            )
            self.assertTrue(service.start())
            snapshot = service.snapshot()
            self.assertEqual(snapshot["signal"]["h"], "red")
            self.assertEqual(snapshot["signal"]["v"], "green")
            self.assertEqual(snapshot["signal"]["peer"], "192.168.167.155")
            self.assertEqual(snapshot["cameras"][0]["status"], "configured")
            self.assertEqual(snapshot["cameras"][1]["status"], "unconfigured")
            service.stop()


if __name__ == "__main__":
    unittest.main()
