import base64
import json
import queue
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from app_1_2.core.terminal_hub import TerminalHub


class FakeSSHSession:
    instances = []

    def __init__(self, known_hosts):
        self.known_hosts = known_hosts
        self.events = queue.Queue()
        self.connected = False
        self.sent = []
        self.dimensions = (100, 30)
        self.connect_calls = []
        self.instances.append(self)

    def connect(self, host, username, password="", port=22, profile_id=""):
        self.connect_calls.append((host, username, password, port, profile_id))
        self.events.put((0, "connected", {"host": host, "username": username}))

    def send(self, text):
        self.sent.append(text)
        return True

    def resize(self, columns, rows):
        self.dimensions = (columns, rows)

    def disconnect(self):
        self.connected = False

    def close(self):
        self.disconnect()

    def list_directory(self, path, scope="host", request_id=0):
        self.events.put(
            (
                0,
                "directory",
                {
                    "path": "/home/ubuntu",
                    "home": "/home/ubuntu",
                    "scope": scope,
                    "request_id": request_id,
                    "entries": [{"name": "ros2_ws", "is_dir": True}],
                },
            )
        )

    def read_file(self, path, scope="host", request_id=0):
        payload = base64.b64encode("hello from car".encode("utf-8")).decode("ascii")
        self.events.put(
            (
                0,
                "file",
                {
                    "path": path,
                    "scope": scope,
                    "request_id": request_id,
                    "size": 12,
                    "truncated": False,
                    "data": payload,
                },
            )
        )


class TerminalHubTests(unittest.TestCase):
    def setUp(self):
        FakeSSHSession.instances.clear()
        self.temp = tempfile.TemporaryDirectory()
        with patch("app_1_2.core.terminal_hub.SSHSession", FakeSSHSession):
            self.hub = TerminalHub(
                [
                    {
                        "vehicle_id": "CAR-1",
                        "host": "10.0.0.1",
                        "port": 22,
                        "username": "pi",
                    }
                ],
                known_hosts=Path(self.temp.name) / "known_hosts",
            )

    def tearDown(self):
        self.hub.stop()
        self.temp.cleanup()

    def test_each_vehicle_connects_independently_and_password_is_not_exposed(self):
        state = self.hub.connect("CAR-1", "pi", "secret", 22)
        deadline = time.monotonic() + 1
        while not self.hub.state("CAR-1")["connected"] and time.monotonic() < deadline:
            time.sleep(0.01)
            state = self.hub.state("CAR-1")
        self.assertTrue(state["connected"])
        self.assertNotIn("secret", json.dumps(state))

    def test_terminal_input_resize_and_container_command(self):
        self.hub.connect("CAR-1", "pi", "secret")
        deadline = time.monotonic() + 1
        while not self.hub.state("CAR-1")["connected"] and time.monotonic() < deadline:
            time.sleep(0.01)
        session = FakeSSHSession.instances[0]
        self.hub.send("CAR-1", "ls\r")
        self.hub.resize("CAR-1", 120, 40)
        self.hub.enter_container("CAR-1")
        self.assertEqual(session.sent[0], "ls\r")
        self.assertEqual(session.dimensions, (120, 40))
        self.assertIn("docker exec", session.sent[1])

    def test_directory_and_file_views_are_read_only(self):
        self.hub.connect("CAR-1", "pi", "secret")
        deadline = time.monotonic() + 1
        while not self.hub.state("CAR-1")["connected"] and time.monotonic() < deadline:
            time.sleep(0.01)
        listing = self.hub.list_directory("CAR-1", "~", "host")
        self.assertEqual(listing["entries"][0]["name"], "ros2_ws")
        preview = self.hub.read_file("CAR-1", "/tmp/a.txt", "host")
        self.assertFalse(preview["binary"])
        self.assertEqual(preview["text"], "hello from car")

    def test_service_start_uses_local_password_for_automatic_ssh(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch("app_1_2.core.terminal_hub.SSHSession", FakeSSHSession):
                hub = TerminalHub(
                    [
                        {
                            "vehicle_id": "CAR-1",
                            "host": "10.0.0.1",
                            "port": 22,
                            "username": "pi",
                        }
                    ],
                    known_hosts=Path(directory) / "known_hosts",
                    password_provider=lambda: "from-file",
                )
                try:
                    hub.start()
                    deadline = time.monotonic() + 1
                    while not hub.state("CAR-1")["connected"] and time.monotonic() < deadline:
                        time.sleep(0.01)
                    state = hub.state("CAR-1")
                    self.assertTrue(state["connected"])
                    self.assertTrue(state["auto_connect"])
                    self.assertTrue(state["password_available"])
                    self.assertNotIn("from-file", json.dumps(state))
                    self.assertEqual(
                        FakeSSHSession.instances[-1].connect_calls[-1][2],
                        "from-file",
                    )
                finally:
                    hub.stop()


if __name__ == "__main__":
    unittest.main()
