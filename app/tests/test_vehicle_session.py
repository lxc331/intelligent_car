"""L2 会话层：状态机、指令隔离、身份准入、工厂装配（全部离线）。"""
import time
import unittest

from carapp.core.vehicle_factory import VehicleSessionFactory, resolve_endpoint
from carapp.core.vehicle_session import (CONNECTING, DEGRADED, ONLINE, STOPPED,
                                         VehicleSession, compute_status)


def wait_until(check, timeout=3.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check():
            return True
        time.sleep(.01)
    return False


class FakeBridge:
    def __init__(self, host, port, on_message=None, on_status=None, log=None, label=None):
        self.host, self.port, self.label = host, port, label
        self.on_message, self.on_status, self.log = on_message, on_status, log
        self.published = []
        self.subscriptions = []
        self.started = self.stopped = False
        self.accept = True

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def publish(self, topic, msg):
        if not self.accept:
            return False
        self.published.append((topic, msg))
        return True

    def subscribe(self, topic, throttle_ms=0, message_type=None):
        self.subscriptions.append((topic, throttle_ms, message_type))
        return True

    def stats(self):
        return {"last_message_age": 0.5, "messages": 7, "reconnects": 1}


class FakeCamera:
    def __init__(self, host, port, topic, mode, frames, log=None, width=0, quality=75):
        self.args = (host, port, topic, mode)
        self.topic = topic
        self.width = width
        self.quality = quality
        self.frames = frames
        self.connected = False
        self.size = None
        self.last_frame_at = 0.0
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def stop_record(self):
        pass

    def fps(self):
        return 12.5


class Harness:
    """一个会话 + 它用到的假桥/假相机，方便断言。"""

    def __init__(self, profile_id="HW-10CCA58E", host="192.168.167.118", **kwargs):
        self.bridges = []
        self.cameras = []

        def bridge_factory(*args, **kw):
            bridge = FakeBridge(*args, **kw)
            self.bridges.append(bridge)
            return bridge

        def camera_factory(*args, **kw):
            camera = FakeCamera(*args, **kw)
            self.cameras.append(camera)
            return camera

        stream = kwargs.pop("stream", True)
        self.session = VehicleSession(
            profile_id, host, name=kwargs.pop("name", "1 号车"),
            bridge_factory=bridge_factory, camera_factory=camera_factory, **kwargs)
        # 默认模拟"这台车正在被显示"：只有持有画面租约的会话才会建视频流。
        if stream:
            self.session.acquire_stream("test")

    @property
    def bridge(self):
        return self.bridges[0]

    @property
    def camera(self):
        return self.cameras[0]

    def go_online(self):
        self.session.start()
        self.bridge.on_status(True, "ws")
        self.camera.connected = True
        self.camera.size = (640, 480)
        self.camera.last_frame_at = time.monotonic()
        # 连接建立瞬间会先发三脚零速（安全兜底），本类只关心之后的指令，
        # 该行为由 test_remote_control 的专门用例覆盖。
        self.bridge.published.clear()


class StatusTests(unittest.TestCase):
    def test_pure_status_rules(self):
        self.assertEqual(compute_status(started=False, ws_connected=True,
                                        cam_connected=True)[0], STOPPED)
        self.assertEqual(compute_status(started=True, ws_connected=False,
                                        cam_connected=False)[0], CONNECTING)
        self.assertEqual(compute_status(started=True, ws_connected=True,
                                        cam_connected=True)[0], ONLINE)
        status, reason = compute_status(started=True, ws_connected=True, cam_connected=False)
        self.assertEqual(status, DEGRADED)
        self.assertIn("画面", reason)
        status, reason = compute_status(started=True, ws_connected=True, cam_connected=True,
                                        identity_ok=False)
        self.assertEqual(status, DEGRADED)
        self.assertIn("身份", reason)

    def test_session_progresses_to_online(self):
        h = Harness()
        h.session.start()
        self.assertEqual(h.session.snapshot()["status"], CONNECTING)
        h.bridge.on_status(True, "ws")
        self.assertEqual(h.session.snapshot()["status"], DEGRADED)  # 只有 ROS，没画面
        h.camera.connected = True
        h.camera.size = (640, 480)
        h.camera.last_frame_at = time.monotonic()
        self.assertEqual(h.session.snapshot()["status"], ONLINE)

    def test_stop_returns_to_stopped(self):
        h = Harness()
        h.go_online()
        h.session.stop()
        snap = h.session.snapshot()
        self.assertEqual(snap["status"], STOPPED)
        self.assertFalse(snap["ws_connected"])


class CommandTests(unittest.TestCase):
    def test_publish_reaches_only_own_bridge(self):
        a = Harness(profile_id="HW-A", host="192.168.167.118")
        b = Harness(profile_id="HW-B", host="192.168.167.136")
        a.go_online()
        b.go_online()
        a.session.publish_twist(.1, 0., .2)
        self.assertEqual(len(a.bridge.published), 1)
        self.assertEqual(b.bridge.published, [])
        topic, msg = a.bridge.published[0]
        self.assertEqual(topic, "/controller/cmd_vel")
        self.assertEqual(msg["linear"]["x"], .1)
        self.assertEqual(msg["angular"]["z"], .2)

    def test_fast_manual_commands_and_limit(self):
        h = Harness()
        h.go_online()
        for speed in (.20, .25, .35):
            self.assertTrue(h.session.publish_twist(speed))
            self.assertEqual(h.bridge.published[-1][1]['linear']['x'], speed)
        self.assertFalse(h.session.publish_twist(.351))
        self.assertFalse(h.session.publish_twist(0., -.351))
        self.assertFalse(h.session.publish_twist(.25, .25))
        self.assertEqual(len(h.bridge.published), 3)

    def test_over_limit_and_invalid_are_rejected(self):
        h = Harness()
        h.go_online()
        self.assertFalse(h.session.publish_twist(.5, 0., 0.))
        self.assertFalse(h.session.publish_twist(0., 0., 2.))
        self.assertFalse(h.session.publish_twist(float("nan"), 0., 0.))
        self.assertEqual(h.bridge.published, [])

    def test_stop_base_sends_three_zeros(self):
        h = Harness()
        h.go_online()
        h.session.stop_base()
        self.assertEqual(len(h.bridge.published), 3)
        for _topic, msg in h.bridge.published:
            self.assertEqual(msg["linear"], {"x": 0.0, "y": 0.0, "z": 0.0})

    def test_commands_refused_after_stop(self):
        h = Harness()
        h.go_online()
        h.session.stop()
        self.assertFalse(h.session.publish_twist(.1, 0., 0.))

    def test_identity_mismatch_blocks_commands(self):
        h = Harness(identity_provider=lambda: {"ok": True, "identity": "HW-00000000"})
        h.session.start()
        h.bridge.on_status(True, "ws")
        self.assertTrue(wait_until(lambda: h.session.identity_ok is False))
        h.bridge.published.clear()          # 忽略连接瞬间的安全零速
        self.assertFalse(h.session.publish_twist(.1, 0., 0.))
        self.assertEqual(h.bridge.published, [])
        self.assertEqual(h.session.snapshot()["status"], DEGRADED)

    def test_unverified_identity_does_not_block(self):
        h = Harness()  # 没有 provider：现场没配密码时仍要能开
        h.go_online()
        self.assertIsNone(h.session.identity_ok)
        self.assertTrue(h.session.publish_twist(.1, 0., 0.))


class IsolationTests(unittest.TestCase):
    def test_odom_updates_only_its_own_state(self):
        a = Harness(profile_id="HW-A", host="10.0.0.1")
        b = Harness(profile_id="HW-B", host="10.0.0.2")
        a.go_online()
        b.go_online()
        a.bridge.on_message("/odom", {"pose": {"pose": {
            "position": {"x": 1.5, "y": -2.0},
            "orientation": {"z": 0.0, "w": 1.0}}}})
        self.assertEqual(a.session.state.get("pose")[:2], (1.5, -2.0))
        self.assertIsNone(b.session.state.get("pose"))

    def test_realtime_handlers_receive_only_their_session(self):
        got_a, got_b = [], []
        a = Harness(profile_id="HW-A", host="10.0.0.1")
        b = Harness(profile_id="HW-B", host="10.0.0.2")
        a.session.set_realtime_handlers({"/scan_raw": lambda msg, ts: got_a.append(msg)})
        b.session.set_realtime_handlers({"/scan_raw": lambda msg, ts: got_b.append(msg)})
        a.go_online()
        b.go_online()
        a.bridge.on_message("/scan_raw", {"ranges": [1.0]})
        self.assertEqual(len(got_a), 1)
        self.assertEqual(got_b, [])

    def test_ui_callback_carries_session_and_topic(self):
        seen = []
        h = Harness(on_message=lambda s, t, m, ts: seen.append((s.id, t, m)))
        h.go_online()
        h.bridge.on_message("/ros_robot_controller/battery", {"voltage": 7400})
        self.assertEqual(seen[0][0], "HW-10CCA58E")
        self.assertEqual(seen[0][1], "/ros_robot_controller/battery")
        self.assertEqual(h.session.state.get("battery_mv"), 7400)

    def test_broken_message_does_not_raise(self):
        h = Harness()
        h.go_online()
        h.bridge.on_message("/odom", {"pose": {}})
        h.bridge.on_message("/odom", None)
        h.bridge.on_message("/ros_robot_controller/battery", {"voltage": "abc"})
        self.assertIsNone(h.session.state.get("pose"))


class LifecycleTests(unittest.TestCase):
    def test_restart_camera_swaps_stream_only(self):
        h = Harness()
        h.go_online()
        old_bridge = h.bridge
        self.assertTrue(h.session.restart_camera("/line_following/image_result"))
        self.assertIs(h.session.bridge, old_bridge)          # ROS 不动
        self.assertTrue(h.cameras[0].stopped)                # 旧流停掉
        self.assertTrue(h.cameras[1].started)                # 新流启动
        self.assertEqual(h.cameras[1].args[2], "/line_following/image_result")
        self.assertEqual(h.session.camera_topic, "/line_following/image_result")

    def test_start_is_idempotent(self):
        h = Harness()
        h.session.start()
        generation = h.session.generation
        h.session.start()
        self.assertEqual(h.session.generation, generation)

    def test_subscribes_odom_and_battery_on_connect(self):
        h = Harness()
        h.session.start()
        h.bridge.on_status(True, "ws")
        topics = [item[0] for item in h.bridge.subscriptions]
        self.assertEqual(topics, ["/odom", "/ros_robot_controller/battery"])

    def test_snapshot_exposes_metrics(self):
        h = Harness()
        h.go_online()
        snap = h.session.snapshot()
        self.assertEqual(snap["id"], "HW-10CCA58E")
        self.assertEqual(snap["messages"], 7)
        self.assertEqual(snap["reconnects"], 1)
        self.assertEqual(snap["cam_size"], (640, 480))


class FactoryTests(unittest.TestCase):
    def test_endpoint_from_old_and_new_shapes(self):
        old = {"id": "X", "host": "10.0.0.1", "sta_host": "10.0.0.2"}
        new = {"id": "Y", "endpoints": {"sta": "10.0.0.3", "wired": "10.0.0.4"}}
        self.assertEqual(resolve_endpoint(old, "sta"), "10.0.0.2")
        self.assertEqual(resolve_endpoint(new, "sta"), "10.0.0.3")
        self.assertEqual(resolve_endpoint(new, "wired"), "10.0.0.4")
        self.assertEqual(resolve_endpoint(new, "wifi"), "")

    def test_create_wires_profile_fields(self):
        factory = VehicleSessionFactory(calibration_for=lambda pid: {"servo": {"ids": pid}})
        session = factory.create({"id": "HW-A", "name": "1 号车", "sta_host": "10.0.0.9"},
                                 transport="sta")
        self.assertEqual(session.id, "HW-A")
        self.assertEqual(session.name, "1 号车")
        self.assertEqual(session.host, "10.0.0.9")
        self.assertEqual(session.calibration["servo"]["ids"], "HW-A")

    def test_missing_endpoint_raises(self):
        factory = VehicleSessionFactory()
        with self.assertRaises(ValueError):
            factory.create({"id": "HW-A"}, transport="sta")

    def test_missing_id_raises(self):
        factory = VehicleSessionFactory()
        with self.assertRaises(ValueError):
            factory.create({"sta_host": "10.0.0.9"}, transport="sta")


if __name__ == "__main__":
    unittest.main()
