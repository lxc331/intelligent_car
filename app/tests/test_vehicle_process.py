"""Offline tests for the color-tracking process controller."""
import shlex
import time
import unittest
from unittest.mock import patch

from carapp.core.vehicle_process import (
    ColorTrackProcessService, RemoteProcessError, START_SCRIPT, STOP_SCRIPT,
    STATUS_SCRIPT, _container_command, parse_process_status)


def wait_until(check, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(.01)
    return False


class FakeConnection:
    def __init__(self):
        self.running = False
        self.commands = []
        self.closed = False

    def run(self, script, timeout=15):
        self.commands.append(script)
        if "STARTED=" in script:
            self.running = True
            return "STARTED=123\n"
        if "kill -KILL" in script:
            self.running = False
            return "STOPPED\n"
        if "RUNNING=%s" in script:
            return "RUNNING=456,\n" if self.running else "STOPPED\n"
        raise AssertionError("unexpected script")

    def close(self):
        self.closed = True


class ChannelDropsAfterStop(FakeConnection):
    def run(self, script, timeout=15):
        if "kill -KILL" in script:
            self.commands.append(script)
            self.running = False
            raise RemoteProcessError("channel closed")
        return super().run(script, timeout)


class ProcessStatusTests(unittest.TestCase):
    def test_status_uses_plain_shell_without_ros_initialization(self):
        self.assertEqual(shlex.split(_container_command(STATUS_SCRIPT)), [
            "sudo", "-n", "docker", "exec", "-u", "ubuntu", "ClawPi",
            "sh", "-c", STATUS_SCRIPT,
        ])
        self.assertIn("pgrep -f", STATUS_SCRIPT)
        self.assertNotIn("source ", STATUS_SCRIPT)
        for action in (START_SCRIPT, STOP_SCRIPT):
            self.assertIn("source /opt/ros/humble/setup.bash", _container_command(action))

    def test_status_parser_accepts_colored_process_output(self):
        self.assertEqual(parse_process_status("\x1b[32mRUNNING=17,23,\x1b[0m\n"),
                         (True, (17, 23)))
        self.assertEqual(parse_process_status("banner\nSTOPPED\n"), (False, ()))

    def test_status_parser_rejects_missing_or_invalid_state(self):
        with self.assertRaises(RemoteProcessError):
            parse_process_status("no status")
        with self.assertRaises(RemoteProcessError):
            parse_process_status("RUNNING=bad")

    def test_start_only_runs_the_recognition_node_not_the_hardware_launch(self):
        self.assertIn("ros2 run example color_track_pick", START_SCRIPT)
        self.assertNotIn("ros2 launch example color_track_pick.launch.py", START_SCRIPT)
        self.assertIn("[c]olor_track_pick.launch.py", STOP_SCRIPT)


class ProcessToggleTests(unittest.TestCase):
    def setUp(self):
        self.connection = FakeConnection()
        self.logs = []
        self.service = ColorTrackProcessService(
            "192.0.2.10", "pi", profile_id="HW-TEST", label="测试车",
            log=self.logs.append, connection_factory=lambda: self.connection)

    def tearDown(self):
        self.service.close()

    def test_refresh_throttled_for_ten_seconds_but_explicit_refresh_is_immediate(self):
        with patch("carapp.core.vehicle_process.time.monotonic", return_value=100.) as now:
            self.assertTrue(self.service.request_refresh())
            now.return_value = 109.99
            self.assertFalse(self.service.request_refresh())
            now.return_value = 110.
            self.assertTrue(self.service.request_refresh())
            self.assertTrue(self.service.request_refresh(interval=0))

    def test_toggle_starts_then_stops_and_verifies_real_process_state(self):
        self.assertTrue(self.service.request_refresh(interval=0))
        self.assertTrue(wait_until(lambda: self.service.snapshot()["known"]))
        self.assertFalse(self.service.snapshot()["running"])

        self.assertTrue(self.service.request_toggle())
        self.assertTrue(wait_until(
            lambda: not self.service.snapshot()["busy"] and
                    self.service.snapshot()["running"]))
        self.assertTrue(any("STARTED=" in command for command in self.connection.commands))

        self.assertTrue(self.service.request_toggle())
        self.assertTrue(wait_until(
            lambda: not self.service.snapshot()["busy"] and
                    not self.service.snapshot()["running"]))
        self.assertTrue(any("kill -KILL" in command for command in self.connection.commands))
        self.assertTrue(any("已开启" in text for text in self.logs))
        self.assertTrue(any("已关闭" in text for text in self.logs))

    def test_toggle_is_rejected_while_busy(self):
        self.service.request_toggle()
        self.assertFalse(self.service.request_toggle())

    def test_verified_stop_succeeds_when_command_channel_closes(self):
        self.service.close()
        self.connection = ChannelDropsAfterStop()
        self.connection.running = True
        self.service = ColorTrackProcessService(
            "192.0.2.10", "pi", profile_id="HW-TEST", label="测试车",
            log=self.logs.append, connection_factory=lambda: self.connection)
        self.assertTrue(self.service.request_toggle())
        self.assertTrue(wait_until(
            lambda: not self.service.snapshot()["busy"] and
                    not self.service.snapshot()["running"]))
        self.assertFalse(self.service.snapshot()["error"])
        self.assertTrue(any("已关闭" in text for text in self.logs))


if __name__ == "__main__":
    unittest.main()
