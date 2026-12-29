# -*- coding: utf-8 -*-
"""离线验证直接接管插件；不启动 Tk、网络车端或真实底盘。

语义：Android 取得租约前，电脑端当前与排队中的巡航均被取消且必须确认已停车；
租约期间用 ``ai_takeover`` hold 锁住电脑端发车；释放租约只归还操作权限，
不会恢复原巡航，电脑端必须重新点击“开始导航”。
"""

import json
import os
import unittest
import urllib.error
import urllib.request
from unittest import mock

from carapp.core.cruise_state import CruiseStateMachine, IDLE, RUNNING, PRIORITY_TRAFFIC_LIGHT
from carapp.core.vehicle_tasks import VehicleTaskRegistry
from carapp.plugins.ai_takeover import (
    AiTakeoverController, TakeoverError, AiTakeoverHttpServer,
    DEFAULT_HOST, DEFAULT_PORT, DEFAULT_TOKEN, DEFAULT_TTL_MS,
    MAX_TTL_MS, MIN_TTL_MS, SOURCE, start_plugin,
)


class FakeClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class FakeSession:
    def __init__(self):
        self.state = dict(
            connected=True, running=True, ready=True, owned=True,
            busy=False, operation="", motion_active=False,
            goal_state="idle", detail="",
        )
        self.cancel_calls = 0

    def snapshot(self):
        return dict(self.state)

    def request_cancel(self, *, stop=False):
        self.cancel_calls += 1
        self.state.update(goal_state="canceled", motion_active=False)
        return True


class FakeTask:
    """真实任务的行为替身：登记取消后要等界面心跳才真正停车。"""

    def __init__(self, vehicle_id, clock):
        self.vehicle_id = vehicle_id
        self.session = FakeSession()
        self.cruise = CruiseStateMachine(clock=clock)
        self.cancel_requests = 0
        self.accept_cancel = True
        self._cancel_pending = False

    def active(self):
        return bool(self.session.state["motion_active"])

    def cancel_for_takeover(self):
        self.cancel_requests += 1
        if not self.accept_cancel:
            return False
        self._cancel_pending = True
        return True

    def apply_pending(self):
        if not self._cancel_pending:
            return
        self._cancel_pending = False
        self.cruise.end()
        self.session.request_cancel()


class FakeNavigation:
    key = "navigation"

    def __init__(self, vehicle_id="car1", clock=None):
        self.ctx = type("Context", (), {"active_vehicle_id": vehicle_id})()
        self.clock = clock or FakeClock()
        self.registry = VehicleTaskRegistry(
            lambda vid: FakeTask(vid, self.clock), key="navigation")
        self._nav = self.registry
        self._task_registries = {"navigation": self.registry}

    def task(self, vehicle_id="car1"):
        return self.registry.get(vehicle_id)

    def start_cruise(self, vehicle_id="car1"):
        task = self.task(vehicle_id)
        task.session.state.update(motion_active=True, goal_state="navigating")
        task.cruise.begin()
        return task

    def tick(self):
        """模拟界面心跳：只执行已经登记的取消，不会自动暂停或恢复。"""
        for _vid, task in self.registry.items():
            task.apply_pending()


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.navigation = FakeNavigation(clock=self.clock)

        def sleep(seconds):
            self.clock.now += seconds
            self.navigation.tick()

        self.controller = AiTakeoverController(
            self.navigation, clock=self.clock, sleep=sleep,
            acquire_timeout=0.25, release_timeout=0.2)

    def test_idle_takeover_locks_launch_without_canceling_anything(self):
        task = self.navigation.task()
        lease = self.controller.acquire("plan-idle")
        self.assertEqual(lease["phase"], "active")
        self.assertFalse(lease["cruising"])
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertEqual(task.cancel_requests, 0)
        self.assertEqual(task.session.cancel_calls, 0)

        released = self.controller.release(lease["takeover_id"])
        self.assertEqual(released["phase"], "released")
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.cancel_calls, 0)

    def test_cruise_is_canceled_and_stopped_before_lease_becomes_active(self):
        task = self.navigation.start_cruise()
        lease = self.controller.acquire("plan-1")
        self.assertEqual(lease["phase"], "active")
        self.assertTrue(lease["cruising"])
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.session.state["motion_active"])
        self.assertEqual(task.cruise.phase, IDLE)
        self.assertEqual(task.cancel_requests, 1)
        self.assertEqual(task.session.cancel_calls, 1)

    def test_acquire_timeout_keeps_hold_and_never_grants_lease(self):
        task = self.navigation.start_cruise()

        def idle_sleep(seconds):
            # 界面心跳不运行：取消只登记、车还没停。
            self.clock.now += seconds

        controller = AiTakeoverController(
            self.navigation, clock=self.clock, sleep=idle_sleep,
            acquire_timeout=0.25)
        with self.assertRaises(TakeoverError) as caught:
            controller.acquire("plan-slow")
        self.assertEqual(caught.exception.status, 504)
        self.assertEqual(caught.exception.code, "takeover_timeout")
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertTrue(task.session.state["motion_active"])
        active = controller.status()["active"]
        self.assertIsNotNone(active)
        self.assertEqual(active["phase"], "aborting")

        # 心跳恢复后才真正停车，插件下一次重试确认后释放 hold。
        self.navigation.tick()
        self.clock.now += 0.51
        controller.tick()
        self.assertIsNone(controller.status()["active"])
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.state["goal_state"], "canceled")

    def test_release_returns_permission_without_resuming_or_canceling(self):
        task = self.navigation.start_cruise()
        lease = self.controller.acquire("plan-1")
        released = self.controller.release(lease["takeover_id"])
        self.assertEqual(released["phase"], "released")
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.session.state["motion_active"])
        self.assertEqual(task.session.cancel_calls, 1)
        self.assertEqual(task.cancel_requests, 1)
        self.assertNotEqual(task.cruise.phase, RUNNING)

    def test_expired_lease_aborts_navigation_and_never_auto_resumes(self):
        task = self.navigation.start_cruise()
        lease = self.controller.acquire("plan-expire")
        self.clock.now += DEFAULT_TTL_MS / 1000.0 + 0.01
        self.controller.tick()
        self.assertIsNone(self.controller.status()["active"])
        self.assertEqual(task.session.cancel_calls, 1)
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.session.state["motion_active"])
        with self.assertRaises(TakeoverError) as caught:
            self.controller.renew(lease["takeover_id"])
        self.assertEqual(caught.exception.status, 410)

    def test_renew_extends_deadline_and_abort_cancels_navigation(self):
        task = self.navigation.start_cruise()
        lease = self.controller.acquire("plan-renew")
        self.clock.now += 5.0
        renewed = self.controller.renew(lease["takeover_id"], ttl_ms=5000)
        self.assertEqual(renewed["expires_in_ms"], 5000)
        self.clock.now += 5.01
        self.controller.tick()
        self.assertIsNone(self.controller.status()["active"])
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.cruise.holding(SOURCE))

    def test_second_plan_is_rejected_while_lease_is_active(self):
        self.navigation.start_cruise()
        first = self.controller.acquire("plan-a")
        self.assertEqual(first["phase"], "active")
        with self.assertRaises(TakeoverError) as caught:
            self.controller.acquire("plan-b")
        self.assertEqual(caught.exception.status, 409)
        self.assertEqual(caught.exception.code, "takeover_busy")

    def test_same_plan_acquire_is_idempotent_while_active(self):
        self.navigation.start_cruise()
        first = self.controller.acquire("plan-a", ttl_ms=5000)
        second = self.controller.acquire("plan-a", ttl_ms=8000)
        self.assertEqual(first["takeover_id"], second["takeover_id"])
        self.assertEqual(second["ttl_ms"], 8000)
        self.assertEqual(self.controller.status()["active"]["expires_in_ms"], 8000)

    def test_invalid_plan_and_ttl_are_rejected(self):
        for bad in ("", "../x", "a b", "x" * 129, None, 1):
            with self.assertRaises(TakeoverError) as caught:
                self.controller.acquire(bad)
            self.assertEqual(caught.exception.status, 400)
        for bad in (True, 0, MIN_TTL_MS - 1, MAX_TTL_MS + 1, 1.5):
            with self.assertRaises(TakeoverError) as caught:
                self.controller.acquire("ok", bad)
            self.assertEqual(caught.exception.code, "invalid_ttl")

    def test_unknown_ids_and_malformed_requests_are_rejected(self):
        for call in (
            lambda: self.controller.renew("missing"),
            lambda: self.controller.release("missing"),
            lambda: self.controller.abort("missing"),
        ):
            with self.assertRaises(TakeoverError) as caught:
                call()
            self.assertEqual(caught.exception.status, 404)
        with self.assertRaises(TakeoverError) as caught:
            self.controller.renew(None)
        self.assertEqual(caught.exception.status, 400)

    def test_traffic_hold_does_not_block_takeover_and_is_preserved(self):
        task = self.navigation.start_cruise()
        task.cruise.request("traffic_light", "红灯", PRIORITY_TRAFFIC_LIGHT)
        lease = self.controller.acquire("plan-wait")
        self.assertEqual(lease["phase"], "active")
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.session.state["motion_active"])
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertTrue(task.cruise.holding("traffic_light"))

        released = self.controller.release(lease["takeover_id"])
        self.assertEqual(released["phase"], "released")
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertTrue(task.cruise.holding("traffic_light"))
        self.assertNotEqual(task.cruise.phase, RUNNING)
        self.assertEqual(task.session.state["goal_state"], "canceled")

    def test_acquire_rejects_when_multiple_navigation_tasks_occupy_motion(self):
        self.navigation.start_cruise("car1")
        self.navigation.start_cruise("car2")
        with self.assertRaises(TakeoverError) as caught:
            self.controller.acquire("plan-1")
        self.assertEqual(caught.exception.code, "multiple_cruising")
        self.assertIsNone(self.controller.status()["active"])

    def test_acquire_when_not_connected_still_locks_launch(self):
        task = self.navigation.task()
        task.session.state.update(connected=False, running=False, goal_state="idle")
        lease = self.controller.acquire("plan-readonly")
        self.assertEqual(lease["phase"], "active")
        self.assertTrue(task.cruise.holding(SOURCE))
        self.controller.release(lease["takeover_id"])
        self.assertFalse(task.cruise.holding(SOURCE))

    def test_close_aborts_active_lease_and_clears_only_our_hold(self):
        task = self.navigation.start_cruise()
        self.controller.acquire("plan-close")
        task.cruise.request("traffic_light", "红灯", PRIORITY_TRAFFIC_LIGHT)
        self.controller.close()
        self.assertIsNone(self.controller.status()["active"])
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertTrue(task.cruise.holding("traffic_light"))
        self.assertEqual(task.session.state["goal_state"], "canceled")

    def test_unreadable_snapshot_is_rejected_without_claiming_control(self):
        task = self.navigation.start_cruise()
        original = task.session.snapshot

        def broken_snapshot():
            raise OSError("state unreadable")

        task.session.snapshot = broken_snapshot
        try:
            with self.assertRaises(TakeoverError) as caught:
                self.controller.acquire("plan-broken")
        finally:
            task.session.snapshot = original
        self.assertEqual(caught.exception.status, 503)
        self.assertEqual(caught.exception.code, "state_unavailable")
        self.assertFalse(task.cruise.blocked)
        self.assertEqual(task.cancel_requests, 0)
        self.assertIsNone(self.controller.status()["active"])

    def test_missing_task_registry_is_rejected_without_claiming_control(self):
        self.navigation.start_cruise()
        self.navigation._nav = None
        self.navigation._task_registries = {}
        with self.assertRaises(TakeoverError) as caught:
            self.controller.acquire("plan-no-registry")
        self.assertEqual(caught.exception.status, 503)
        self.assertEqual(caught.exception.code, "state_unavailable")
        self.assertIsNone(self.controller.status()["active"])

    def test_unconfirmed_cancel_keeps_hold_and_retries_until_stopped(self):
        task = self.navigation.start_cruise()
        lease = self.controller.acquire("plan-cancel-retry")
        task.accept_cancel = False
        # 模拟异常：租约有效期间车辆又出现运动。abort 必须重新确认停车。
        task.session.state.update(motion_active=True, goal_state="navigating")
        with self.assertRaises(TakeoverError) as caught:
            self.controller.abort(lease["takeover_id"], "test")
        self.assertEqual(caught.exception.code, "cancel_unconfirmed")
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertTrue(task.session.state["motion_active"])
        self.assertEqual(self.controller.status()["active"]["phase"], "aborting")

        # 重试已受理，但界面心跳还没执行：仍不得释放 hold。
        task.accept_cancel = True
        self.clock.now += 0.51
        self.controller.tick()
        self.assertTrue(task.cruise.holding(SOURCE))
        self.assertEqual(task.session.state["goal_state"], "navigating")
        self.assertEqual(self.controller.status()["active"]["phase"], "aborting")

        # 心跳确认停车后，下一次重试探明已停稳，才释放 hold 并结束租约。
        self.navigation.tick()
        self.clock.now += 0.51
        self.controller.tick()
        self.assertFalse(task.cruise.holding(SOURCE))
        self.assertIsNone(self.controller.status()["active"])
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertEqual(task.session.cancel_calls, 2)

    def test_idle_takeover_release_does_not_leave_cancel_for_next_route(self):
        lease = self.controller.acquire("plan-idle-race")
        self.controller.release(lease["takeover_id"])
        task = self.navigation.start_cruise()
        self.navigation.tick()
        self.assertTrue(task.session.state["motion_active"])
        self.assertEqual(task.session.state["goal_state"], "navigating")
        self.assertEqual(task.session.cancel_calls, 0)
        self.assertEqual(task.cancel_requests, 0)
        self.assertEqual(task.cruise.phase, RUNNING)


class PluginStartupTests(unittest.TestCase):
    def app(self):
        app = type("FakeApp", (), {})()
        app.features = [FakeNavigation()]
        app.messages = []
        app.log = app.messages.append
        return app

    def test_starts_by_default_with_builtin_lab_settings(self):
        app = self.app()
        with mock.patch.dict(os.environ, {"CARPILOT_TAKEOVER_PORT": "0"}, clear=True):
            plugin = start_plugin(app)
        self.assertIsNotNone(plugin)
        try:
            self.assertTrue(plugin.started)
            self.assertEqual(DEFAULT_HOST, "127.0.0.1")
            self.assertEqual(DEFAULT_PORT, 7900)
            self.assertEqual(DEFAULT_TOKEN, "1234123412341234")
            self.assertEqual(len(DEFAULT_TOKEN), 16)
            self.assertEqual(plugin.server.address[0], DEFAULT_HOST)
            self.assertIn("已启用", app.messages[-1])
        finally:
            plugin.close()

    def test_explicit_disable_skips_startup_silently(self):
        app = self.app()
        for value in ("0", "false", "OFF", "no"):
            with mock.patch.dict(os.environ, {
                    "CARPILOT_TAKEOVER_ENABLED": value,
                    "CARPILOT_TAKEOVER_PORT": "0"}, clear=True):
                self.assertIsNone(start_plugin(app))
        self.assertEqual(app.messages, [])

    def test_environment_token_port_and_host_override_defaults(self):
        app = self.app()
        with mock.patch.dict(os.environ, {
                "CARPILOT_TAKEOVER_TOKEN": "custom-lab-token-123",
                "CARPILOT_TAKEOVER_HOST": "127.0.0.1",
                "CARPILOT_TAKEOVER_PORT": "0"}, clear=True):
            plugin = start_plugin(app)
        self.assertIsNotNone(plugin)
        try:
            self.assertEqual(plugin.server.address[0], "127.0.0.1")
            self.assertGreater(plugin.server.address[1], 0)
        finally:
            plugin.close()

    def test_short_or_non_ascii_token_is_rejected(self):
        for token in ("short", "0123456789abcdef" + "中"):
            app = self.app()
            with mock.patch.dict(os.environ, {
                    "CARPILOT_TAKEOVER_TOKEN": token,
                    "CARPILOT_TAKEOVER_PORT": "0"}, clear=True):
                self.assertIsNone(start_plugin(app))
            self.assertIn("未启动", app.messages[-1])

    def test_token_starts_ephemeral_server_and_close_stops_it(self):
        app = self.app()
        with mock.patch.dict(os.environ, {
                "CARPILOT_TAKEOVER_TOKEN": "0123456789abcdef-test",
                "CARPILOT_TAKEOVER_HOST": "127.0.0.1",
                "CARPILOT_TAKEOVER_PORT": "0"}, clear=True):
            plugin = start_plugin(app)
        self.assertIsNotNone(plugin)
        try:
            self.assertTrue(plugin.started)
            self.assertGreater(plugin.address[1], 0)
            self.assertIn("已启用", app.messages[-1])
        finally:
            plugin.close()
        self.assertFalse(plugin.started)


class HttpAdapterTests(unittest.TestCase):
    TOKEN = "0123456789abcdef-test-token"

    def setUp(self):
        self.clock = FakeClock()
        self.navigation = FakeNavigation(clock=self.clock)

        def sleep(seconds):
            self.clock.now += seconds
            self.navigation.tick()

        self.controller = AiTakeoverController(
            self.navigation, clock=self.clock, sleep=sleep)
        self.server = AiTakeoverHttpServer(
            self.controller, token=self.TOKEN, host="127.0.0.1", port=0)
        self.server.start()
        self.base = "http://127.0.0.1:%d" % self.server.address[1]

    def tearDown(self):
        self.server.stop()

    def request(self, path, payload=None, token=TOKEN):
        headers = {"Content-Type": "application/json"}
        if token is not None:
            headers["Authorization"] = "Bearer " + token
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(self.base + path, data=data, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=2) as response:
                return response.status, json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read().decode("utf-8"))

    def test_auth_required_for_health_and_mutation(self):
        status, body = self.request("/v1/health", token=None)
        self.assertEqual(status, 401)
        self.assertEqual(body["code"], "unauthorized")
        status, _body = self.request("/v1/takeover/acquire", {"plan_id": "p1"}, token="bad")
        self.assertEqual(status, 401)
        status, body = self.request("/v1/health")
        self.assertEqual(status, 200)
        self.assertEqual(body["service"], "carpilot-takeover-plugin")
        self.assertIsNone(body["active"])

    def test_http_round_trip_cancels_and_does_not_resume(self):
        task = self.navigation.start_cruise()
        status, body = self.request("/v1/takeover/acquire", {"plan_id": "p1", "ttl_ms": 12000})
        self.assertEqual(status, 200)
        lease = body["takeover"]
        self.assertEqual(lease["phase"], "active")
        self.assertEqual(lease["vehicle_id"], "car1")
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.session.state["motion_active"])
        status, body = self.request("/v1/takeover/renew", {"takeover_id": lease["takeover_id"]})
        self.assertEqual(status, 200)
        status, body = self.request("/v1/takeover/release", {"takeover_id": lease["takeover_id"]})
        self.assertEqual(status, 200)
        self.assertEqual(body["takeover"]["phase"], "released")
        self.assertEqual(task.session.state["goal_state"], "canceled")
        self.assertFalse(task.cruise.holding(SOURCE))

    def test_http_bad_json_and_cancel_alias(self):
        status, body = self.request("/v1/takeover/acquire", {"plan_id": "p1"})
        self.assertEqual(status, 200)
        lease = body["takeover"]
        status, body = self.request("/v1/takeover/cancel", {"takeover_id": lease["takeover_id"]})
        self.assertEqual(status, 200)
        self.assertEqual(body["takeover"]["phase"], "aborted")
        # 不是合法 JSON 对象。
        req = urllib.request.Request(self.base + "/v1/takeover/acquire", data=b"[]",
                                     headers={"Authorization": "Bearer " + self.TOKEN})
        with self.assertRaises(urllib.error.HTTPError) as caught:
            urllib.request.urlopen(req, timeout=2)
        self.assertEqual(caught.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
