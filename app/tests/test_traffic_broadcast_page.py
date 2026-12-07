# -*- coding: utf-8 -*-
"""红绿灯广播展示页的离线验证：不占真实端口、不连小车、不发任何控制指令。"""
import copy
import tkinter as tk
import types
import unittest
from unittest.mock import Mock

from carapp.config import DEFAULTS
from carapp.core.signal_receiver import DEFAULT_PORT
from carapp.features.traffic_broadcast import (OFF_COLOR, TrafficBroadcastFeature,
                                               lamp_state)
from carapp.ui import theme


class FakeReceiver:
    def __init__(self, state=None, running=False, error=None, start_ok=True,
                 age=.4, stale=False):
        self.port = DEFAULT_PORT
        self.running = running
        self.last_error = error
        self.start_ok = start_ok
        self.starts = 0
        self.stops = 0
        self.state = state
        self.age = age
        # 与真实接收器一致：没有报文时一定是 stale。
        self.stale = stale if state is not None else True
        self.packets = 1 if state else 0

    def start(self):
        self.starts += 1
        if self.start_ok:
            self.running = True
            self.last_error = None
        return self.start_ok

    def stop(self):
        self.stops += 1
        self.running = False

    def snapshot(self):
        return dict(state=self.state,
                    peer="192.168.150.1" if self.state else None,
                    age=None if self.state is None else self.age,
                    seq=(self.state or {}).get("seq", 0),
                    packets=self.packets, bad=0, stale=self.stale,
                    error=self.last_error)


class TrafficBroadcastPageTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.listen_state = {"enabled": False}
        self.ctx = types.SimpleNamespace(
            cfg=copy.deepcopy(DEFAULTS), log=Mock(),
            signal_listening_enabled=lambda: self.listen_state["enabled"],
            set_signal_listening_enabled=lambda enabled: self.listen_state.update(
                enabled=bool(enabled)))
        self.feature = TrafficBroadcastFeature(self.ctx)
        self.feature.build(self.root)
        self.root.update()

    def tearDown(self):
        self.feature.on_close()
        self.root.destroy()

    def listen(self, state=None, **options):
        fake = FakeReceiver(state, **options)
        self.feature._make_receiver = lambda: fake
        self.feature.listen_var.set(True)
        self.feature.toggle()
        self.root.update()
        self.feature.on_tick({})
        return fake

    def fill(self, key, index):
        return self.feature.canvas.itemcget(self.feature._lamp_ids[key][index], "fill")

    def text(self, key):
        return self.feature.canvas.itemcget(self.feature._value_ids[key], "text")

    def countdown(self, key):
        return self.feature.canvas.itemcget(self.feature._countdown_ids[key], "text")

    def countdown_color(self, key):
        return self.feature.canvas.itemcget(self.feature._countdown_ids[key], "fill")

    def test_listener_switch_starts_receiver_and_enables_checkpoint_gate(self):
        fake = FakeReceiver()
        self.feature._make_receiver = lambda: fake
        self.feature.on_activate()
        self.assertEqual(fake.starts, 0)
        self.assertFalse(self.listen_state["enabled"])

        self.feature.listen_var.set(True)
        self.feature.toggle()
        self.assertEqual(fake.starts, 1)
        self.assertTrue(fake.running)
        self.assertTrue(self.listen_state["enabled"])
        self.assertIn("监听 UDP %d" % DEFAULT_PORT, self.feature.status.cget("text"))

        self.feature.listen_var.set(False)
        self.feature.toggle()
        self.assertEqual(fake.stops, 1)
        self.assertFalse(fake.running)
        self.assertFalse(self.listen_state["enabled"])

    def test_closing_stops_the_receiver_and_disables_checkpoints(self):
        fake = self.listen()
        self.assertEqual(fake.starts, 1)
        self.assertTrue(fake.running)
        self.assertTrue(self.listen_state["enabled"])
        self.feature.on_close()
        self.assertEqual(fake.stops, 1)
        self.assertFalse(fake.running)
        self.assertFalse(self.listen_state["enabled"])

    def test_red_and_green_lamps_follow_the_broadcast(self):
        self.listen(dict(h="red", v="green", seq=7, mask_hex="0x21",
                         phase="直行红灯", countdown=12))
        self.assertEqual(self.fill("h", 0), OFF_COLOR)
        self.assertEqual(self.fill("h", 1), OFF_COLOR)
        self.assertEqual(self.fill("h", 2), theme.OK)
        self.assertEqual(self.fill("v", 0), theme.ERR)
        self.assertEqual(self.text("h"), "绿灯")
        self.assertEqual(self.text("v"), "红灯")
        self.assertEqual(self.countdown("h"), "12 秒")
        self.assertEqual(self.countdown("v"), "15 秒")
        self.assertEqual(self.countdown_color("h"), theme.OK)
        self.assertEqual(self.countdown_color("v"), theme.ERR)
        detail = self.feature.detail.cget("text")
        self.assertIn("序号 7", detail)
        self.assertIn("0x21", detail)
        self.assertIn("直行绿灯", detail)

    def test_unrecognised_colour_leaves_the_lamps_dark(self):
        self.listen(dict(h="blue", v=None))
        self.assertEqual([self.fill("h", index) for index in range(3)], [OFF_COLOR] * 3)
        self.assertEqual(self.text("h"), "未知")
        self.assertEqual(self.text("v"), "未知")

    def test_stale_broadcast_keeps_the_last_colours_but_warns(self):
        self.listen(dict(h="red", v="green", seq=3, countdown=5),
                    age=5.2, stale=True)
        self.assertEqual(self.fill("h", 2), theme.OK)
        self.assertIn("超时", self.text("h"))
        self.assertEqual(self.countdown("h"), "5 秒（已超时）")
        self.assertEqual(self.countdown("v"), "8 秒（已超时）")
        detail = self.feature.detail.cget("text")
        self.assertIn("广播已超时", detail)
        self.assertIn("5.2 s 前", detail)

    def test_waiting_text_before_any_packet(self):
        self.listen()
        self.assertIn("等待路侧广播", self.feature.detail.cget("text"))
        self.assertEqual(self.text("h"), "未知")
        self.assertEqual(self.countdown("h"), "")
        self.assertEqual(self.feature.status.cget("fg"), theme.WARN)

    def test_invalid_countdown_is_not_guessed(self):
        self.listen(dict(h="red", v="green", countdown="not-a-number"))
        self.assertEqual(self.countdown("h"), "")
        self.assertEqual(self.countdown("v"), "")

    def test_countdown_is_always_displayed_as_an_integer(self):
        self.listen(dict(h="red", v="green", countdown=5.2))
        self.assertEqual(self.countdown("h"), "6 秒")
        self.assertEqual(self.countdown("v"), "9 秒")

    def test_vertical_red_countdown_adds_three_seconds_when_horizontal_is_green(self):
        self.listen(dict(h="red", v="green", countdown=5))
        self.assertEqual(self.text("h"), "绿灯")
        self.assertEqual(self.countdown("h"), "5 秒")
        self.assertEqual(self.text("v"), "红灯")
        self.assertEqual(self.countdown("v"), "8 秒")

    def test_horizontal_red_countdown_adds_three_seconds_when_vertical_is_green(self):
        self.listen(dict(h="green", v="red", countdown=5))
        self.assertEqual(self.text("h"), "红灯")
        self.assertEqual(self.countdown("h"), "8 秒")
        self.assertEqual(self.text("v"), "绿灯")
        self.assertEqual(self.countdown("v"), "5 秒")

    def test_bind_failure_is_reported_and_can_be_retried(self):
        fake = FakeReceiver(start_ok=False, error="绑定端口 8765 失败：address already in use")
        self.feature._make_receiver = lambda: fake
        self.feature.listen_var.set(True)
        self.feature.toggle()
        self.root.update()
        self.feature.on_tick({})
        self.assertIn("监听失败", self.feature.status.cget("text"))
        self.assertFalse(fake.running)
        self.assertFalse(self.listen_state["enabled"])
        self.assertFalse(self.feature.listen_var.get())
        fake.start_ok = True
        self.feature.listen_var.set(True)
        self.feature.toggle()
        self.assertEqual(fake.starts, 2)
        self.assertTrue(fake.running)
        self.assertTrue(self.listen_state["enabled"])

    def test_manual_stop_is_not_restarted_by_returning_to_the_page(self):
        fake = self.listen()
        self.feature.listen_var.set(False)
        self.feature.toggle()
        self.assertFalse(fake.running)
        self.feature.on_activate()
        self.assertEqual(fake.starts, 1)

    def test_port_and_timeout_come_from_settings_with_a_safe_fallback(self):
        self.ctx.cfg["signal"] = {"port": 9000, "timeout": 1.5}
        receiver = self.feature._make_receiver()
        self.assertEqual((receiver.port, receiver.timeout), (9000, 1.5))
        self.ctx.cfg["signal"] = {"port": "abc", "timeout": "x"}
        receiver = self.feature._make_receiver()
        self.assertEqual((receiver.port, receiver.timeout), (DEFAULT_PORT, 3.))


class LampStateTests(unittest.TestCase):
    def test_known_aliases_and_unknown_values(self):
        for value in ("red", "RED", "红灯", "r"):
            self.assertEqual(lamp_state(value), "red")
        for value in ("green", "Green", "绿灯", "g"):
            self.assertEqual(lamp_state(value), "green")
        for value in ("yellow", "amber", "黄灯", "y"):
            self.assertEqual(lamp_state(value), "yellow")
        for value in ("", None, "blue", 0):
            self.assertEqual(lamp_state(value), "")


if __name__ == "__main__":
    unittest.main()
