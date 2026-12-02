"""Top-bar placement and state display for the native vision process switch."""
import copy
import tkinter as tk
import types
import unittest
from unittest.mock import Mock

from carapp.config import DEFAULTS
from carapp.model.state import CarState
from carapp.ui.topbar import TopBar


class NativeVisionButtonTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.geometry("1000x180")
        self.state = CarState()
        self.native_state = {
            "known": False, "running": False, "busy": False, "error": ""}
        self.toggle = Mock()
        app = types.SimpleNamespace(
            cfg=copy.deepcopy(DEFAULTS),
            traffic_light=types.SimpleNamespace(toggle=Mock()),
            stop_all_motion=Mock(),
            native_vision_state=lambda: dict(self.native_state),
            toggle_native_vision=self.toggle,
        )
        self.bar = TopBar(self.root, app)
        self.bar.pack(fill="x")

    def tearDown(self):
        self.root.destroy()

    def test_button_is_left_of_traffic_switch_and_invokes_toggle(self):
        self.bar.update_state(self.state.snapshot())
        self.root.update()
        native = self.bar.btn_native_vision
        traffic = self.bar.btn_traffic_light
        self.assertLess(native.winfo_rootx(), traffic.winfo_rootx())
        self.assertIn("状态未知", native.cget("text"))
        native.invoke()
        self.toggle.assert_called_once()

    def test_button_uses_verified_running_busy_and_error_states(self):
        for state, expected, disabled in (
                ({"known": True, "running": False, "busy": False, "error": ""}, "关闭", False),
                ({"known": True, "running": True, "busy": False, "error": ""}, "开启", False),
                ({"known": True, "running": True, "busy": True, "error": ""}, "切换中", True),
                ({"known": False, "running": False, "busy": False, "error": "SSH timeout"}, "异常", False)):
            with self.subTest(expected=expected):
                self.native_state = state
                self.bar.update_state(self.state.snapshot())
                button = self.bar.btn_native_vision
                self.assertIn(expected, button.cget("text"))
                self.assertEqual(str(button.cget("state")), "disabled" if disabled else "normal")


if __name__ == "__main__":
    unittest.main()
