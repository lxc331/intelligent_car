# -*- coding: utf-8 -*-
"""CruiseInterlock（大屏红绿灯检查点 + 视觉雷达联合避障门控）专项测试。"""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "app"))

from app_1_2.core.cruise_interlock import CruiseInterlock  # noqa: E402
from app_1_2.core.cruise_route import launch_payload, load_route, loop_options  # noqa: E402
from carapp.core.navigation_remote import NavigationRemote  # noqa: E402


class FakeWorker:
    def __init__(self, detector, settings, controller):
        self.detector = detector
        self.settings = settings
        self.controller = controller
        self._running = False
        self.submitted = []

    def start(self):
        self._running = True

    @property
    def running(self):
        return self._running

    def stop(self, timeout=0.5):
        self._running = False

    def submit(self, payload, mode, timestamp):
        self.submitted.append((payload, mode, timestamp))

    def snapshot(self):
        return self.controller.get("frame")


class FakeBridge:
    def __init__(self, host, port=9090, on_message=None, log=None, label=None):
        self.host = host
        self.port = port
        self.on_message = on_message
        self.label = label
        self.started = False
        self.stopped = False
        self.subscriptions = []

    def start(self):
        self.started = True

    def subscribe(self, topic, throttle_ms=0, *, message_type=None):
        self.subscriptions.append((topic, throttle_ms, message_type))

    def unsubscribe(self, topic):
        self.subscriptions = [s for s in self.subscriptions if s[0] != topic]

    def stop(self):
        self.stopped = True


class FakeCameraHub:
    def __init__(self):
        import queue
        self.q = queue.Queue(maxsize=2)
        self.unsubscribed = []

    def subscribe(self, vehicle_id):
        self.camera_vehicle = vehicle_id
        return self.q

    def unsubscribe(self, vehicle_id, q):
        self.unsubscribed.append((vehicle_id, q))


def make_scan(distance=0.5, seq=1):
    count = 360
    inc = 2 * math.pi / count
    ranges = [8.0] * count
    for i in range(count):
        ang = -math.pi + i * inc
        deg = math.degrees(math.remainder(ang, math.tau))
        if abs(deg) <= 10.0:
            ranges[i] = float(distance)
    return {
        "header": {"frame_id": "lidar_frame", "stamp": {"sec": 10 + seq, "nanosec": 0}},
        "angle_min": -math.pi,
        "angle_increment": inc,
        "range_min": 0.05,
        "range_max": 12.0,
        "ranges": ranges,
    }


class CruiseInterlockTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.route = load_route()

    def setUp(self):
        self.now = [100.0]
        self.clock = lambda: self.now[0]
        self.plan = self.route.plan(self.route.gate_by_label(51))
        # #300 是红绿灯检查点：把假定位放在 #300 处便于测试检查点门控
        self.gate300 = self.route.project.network.node(300).pose[:2]

    def make_interlock(self, **overrides):
        params = dict(
            vehicle_id="CAR-2", number=2, host="192.0.2.2", speed=0.25,
            nav_cfg={"joint_avoid": {"enabled": False}},
            fleet_cfg={"traffic_enabled": True},
            signal_snapshot=lambda: self.signal,
            bridge_factory=FakeBridge,
            worker_factory=None,
            clock=self.clock,
        )
        params.update(overrides)
        return CruiseInterlock(**params)

    def set_broadcast(self, lamp_h, countdown=20, stale=False):
        # receiver.snapshot()['state'] 是原始报文，TrafficCheckpointObserver 内部会做红绿互换
        self.signal = {"state": {"h": lamp_h, "v": lamp_h, "countdown": countdown},
                       "age": 0.1, "stale": stale, "error": ""}

    def test_traffic_explicitly_disabled_does_not_intervene(self):
        self.set_broadcast("green", 20)  # 互换后红灯
        interlock = self.make_interlock(fleet_cfg={"traffic_enabled": False})
        interlock.prepare(self.route, self.plan)
        for _ in range(10):
            self.now[0] += 0.2
            interlock.tick({"pose": [self.gate300[0], self.gate300[1], 0.0], "pose_age": 0.05}, {})
        interlock.close()
        view = interlock.motion_interlock()
        self.assertFalse(view["enabled"])
        self.assertFalse(view["blocked"])

    def test_traffic_checkpoint_red_holds_and_green_releases_with_real_lease(self):
        interlock = self.make_interlock(nav_cfg={
            "traffic_checkpoint": {"enabled": True, "settle_seconds": 0.0, "approach_distance": 0.2},
            "joint_avoid": {"enabled": False},
        })
        # 原始 h="green" 经 corrected_lamp_message 互换后为红灯
        self.set_broadcast("green", 15)
        interlock.prepare(self.route, self.plan)
        pose = [self.gate300[0], self.gate300[1], 0.0]
        for _ in range(5):
            self.now[0] += 0.1
            interlock.tick({"pose": pose, "pose_age": 0.05, "loop": {"distance": 6.2}}, {})

        remote = NavigationRemote("192.0.2.2", "pi", motion_interlock=interlock.motion_interlock)
        remote._motion_allowed = True
        remote._clock_offset = 0.0
        lease = remote._intent()
        self.assertTrue(lease["paused"])
        self.assertTrue(lease["traffic_enabled"])
        self.assertIsNone(lease["traffic_speed_limit"])
        self.assertIn("停车", lease["pause_reason"])

        # 原始 h="red" 互换后为绿灯，倒计时充足（>2 s）可放行
        self.set_broadcast("red", 20)
        for _ in range(6):
            self.now[0] += 0.1
            interlock.tick({"pose": pose, "pose_age": 0.05, "loop": {"distance": 6.2}}, {})
        lease2 = remote._intent()
        self.assertFalse(lease2["paused"])
        interlock.close()

    def test_traffic_checkpoint_blocks_when_broadcast_missing_at_stop_line(self):
        self.signal = {"state": None, "stale": True, "age": None, "error": "timeout"}
        interlock = self.make_interlock(nav_cfg={
            "traffic_checkpoint": {"enabled": True, "settle_seconds": 0.0},
            "joint_avoid": {"enabled": False},
        })
        interlock.prepare(self.route, self.plan)
        pose = [self.gate300[0], self.gate300[1], 0.0]
        for _ in range(5):
            self.now[0] += 0.1
            interlock.tick({"pose": pose, "pose_age": 0.05, "loop": {"distance": 6.2}}, {})
        self.assertTrue(interlock.motion_interlock()["blocked"])
        interlock.close()

    def test_rotated_labels_and_stations_match_start_gate(self):
        for gate_label in (51, 300):
            plan = self.route.plan(self.route.gate_by_label(gate_label))
            self.assertEqual(plan.labels[0], gate_label)
            self.assertEqual(plan.labels[-1], gate_label)
            self.assertEqual(len(plan.labels), len(self.route.labels))
            self.assertEqual(plan.drawn_line[0], self.route.project.network.node(gate_label).pose[:2])
            opts, signals = loop_options(self.route.project.network, plan)
            self.assertEqual(opts, {"laps": 0})
            self.assertEqual(len(signals[0]), 3)  # #300/#276/#249 三个红绿灯站点
            self.assertAlmostEqual(signals[1], self.route.length, places=3)

    def test_joint_avoid_gate_emits_cone_and_slowdown_into_lease_and_cleans_up(self):
        self.signal = {"state": {}, "stale": True}
        ctrl = {"frame": {
            "objects": [SimpleNamespace(label="red_cone")],
            "received_at": self.clock(), "error": "",
        }}
        camera_hub = FakeCameraHub()

        def worker_factory(detector, settings):
            return FakeWorker(detector, settings, ctrl)

        interlock = self.make_interlock(
            nav_cfg={"joint_avoid": {
                "enabled": True, "cone_frames": 3, "cone_hold": 1.5,
                "radar_distance": 0.57, "slow_distance": 0.9, "radar_confirm": 0.2,
                "linear_speed": 0.1, "angular_speed": 0.55,
            }},
            fleet_cfg={"traffic_enabled": False, "joint_avoid_enabled": True},
            camera_hub=camera_hub,
            worker_factory=worker_factory,
        )
        interlock.prepare(self.route, self.plan)
        self.assertTrue(interlock._bridge.started)
        self.assertEqual(interlock._bridge.subscriptions[0][0], "/scan_raw")
        interlock.begin_cruise()  # 桌面 begin_cruise 里启动 cone_worker

        # 模拟车载相机推流（CameraHub 格式 (timestamp, payload, mode)）
        interlock._camera_queue.put_nowait((self.clock(), b"jpeg-bytes", "jpeg"))

        session = {"running": True, "motion_active": True, "goal_state": "navigating",
                   "busy": False, "joint_avoid": {}}
        for i in range(6):
            ctrl["frame"]["received_at"] = self.clock()
            interlock._on_bridge_message("/scan_raw", make_scan(0.45, seq=i + 1))
            interlock.tick({"pose": list(self.plan.start_pose), "pose_age": 0.05,
                            "loop": {"distance": 0.1}}, session)
            self.now[0] += 0.1

        view = interlock.motion_interlock()
        self.assertIsNotNone(view["joint_cone"], "视觉+雷达门控确认后应下发 joint_cone 给车端")
        self.assertIsNotNone(view["speed_limit"])
        self.assertLess(view["speed_limit"], 0.25)
        snap = interlock.snapshot()
        self.assertTrue(snap["cone_worker_running"])
        self.assertTrue(snap["joint_avoid"].get("cone_visible"))
        self.assertTrue(snap["joint_avoid"].get("radar_fresh"))

        # 用真实 NavigationRemote._intent 验证写入租约的 joint_cone 格式合法
        remote = NavigationRemote("192.0.2.2", "pi", motion_interlock=interlock.motion_interlock)
        remote._motion_allowed = True
        remote._clock_offset = 0.0
        lease = remote._intent()
        self.assertIn("joint_cone", lease)
        self.assertEqual(lease["traffic_enabled"], True)
        self.assertIsNotNone(lease["traffic_speed_limit"])

        # 车端执行完联合避障回到 navigating，门控冷却/完成状态清理
        interlock.tick({"pose": list(self.plan.start_pose)}, dict(session, goal_state="joint_avoid"))
        interlock.tick({"pose": list(self.plan.start_pose)},
                       dict(session, goal_state="joint_resuming", motion_active=True))
        interlock.close()
        self.assertTrue(interlock._bridge.stopped if interlock._bridge else True)
        self.assertTrue(camera_hub.unsubscribed)
        self.assertFalse(interlock.motion_interlock()["joint_cone"])

    # ---------------------------------------------------------------- 新增完整迁移链路测试
    def test_ready_blockers_distinguish_recoverable_and_hard_blocks(self):
        interlock = self.make_interlock(fleet_cfg={"traffic_enabled": False},
                                       control_state=lambda: {"connected": True, "hold": None})
        interlock.prepare(self.route, self.plan)
        snap = {"connected": True, "running": True, "ready": True}
        self.assertEqual(interlock.ready_blockers(snap, {"pose_age": 0.1}), ["雷达数据未就绪"])
        # 雷达数据未就绪是可恢复阻塞：车端已自行停车，PC 不取消
        cancel, _ = interlock.cancel_if_not_ready(snap, {"pose_age": 0.1})
        self.assertFalse(cancel)

        # 车端定位未就绪同样是可恢复阻塞
        snap_not_ready = dict(snap, ready=False, ready_reasons=["scan"])
        self.assertFalse(interlock.cancel_if_not_ready(snap_not_ready, {})[0])

        # 补一帧新鲜雷达后，仅 SSH 断开属于硬阻塞，必须取消
        interlock._on_bridge_message("/scan_raw", make_scan(0.8, seq=99))
        self.assertEqual(interlock.ready_blockers(snap, {}), [])
        cancel, why = interlock.cancel_if_not_ready(dict(snap, connected=False), {})
        self.assertTrue(cancel)
        self.assertIn("SSH 已断开", why)

        # 网页手动控车占用底盘也是硬阻塞
        interlock._motion_in_use = lambda: True
        cancel, why = interlock.cancel_if_not_ready(snap, {})
        self.assertTrue(cancel)
        self.assertIn("其他功能正在占用底盘", why)
        interlock.close()

    def test_on_status_goal_seen_and_checkpoint_protection_like_sandbox(self):
        interlock = self.make_interlock(nav_cfg={
            "traffic_checkpoint": {"enabled": True, "settle_seconds": 0.0},
            "joint_avoid": {"enabled": False},
        })
        self.set_broadcast("green", 15)  # 红灯
        interlock.prepare(self.route, self.plan)
        interlock.begin_cruise()

        # 本次目标还没被车端接取：残留的 idle/canceled 不结束巡航
        self.assertEqual(interlock.on_status({"goal_state": "idle"})["action"], "none")
        self.assertEqual(interlock.on_status({"goal_state": "canceled"})["action"], "none")
        self.assertEqual(interlock.snapshot()["cruise_phase"], "running")

        # 红灯停车（paused + checkpoint.blocked）：保持 _sandbox_running=True，不触发避障策略
        pose = [self.gate300[0], self.gate300[1], 0.0]
        for _ in range(5):
            self.now[0] += 0.1
            interlock.observe_status({"pose": pose, "pose_age": 0.05, "goal_state": "navigating",
                                      "loop": {"distance": 6.2}})
            interlock.tick({"pose": pose, "pose_age": 0.05, "goal_state": "navigating",
                            "loop": {"distance": 6.2}},
                           {"goal_state": "navigating", "running": True, "motion_active": True},
                           process_status=False)
        act = interlock.on_status({"goal_state": "paused", "avoid": {}})
        self.assertEqual(act["action"], "none")
        self.assertTrue(interlock._sandbox_running)
        self.assertEqual(interlock.policy.state, "idle")

        # 本次目标真正接取后进入 aborted：返回 ended 且巡航状态机结束
        act = interlock.on_status({"goal_state": "aborted", "detail": "偏离路径"})
        self.assertEqual(act["action"], "ended")
        self.assertEqual(act["phase"], "aborted")
        self.assertEqual(interlock.snapshot()["cruise_phase"], "idle")
        interlock.close()

    def test_visual_traffic_light_removed_and_motion_hold_still_works(self):
        # 文件与接口已移除；即便配置里残留 visual_traffic_light=True 也不会实例化视觉红绿灯
        core_dir = Path(__file__).resolve().parents[1] / "core"
        self.assertFalse((core_dir / "cruise_traffic_light.py").exists())
        interlock = self.make_interlock(
            fleet_cfg={"traffic_enabled": False, "visual_traffic_light": True},
        )
        self.assertFalse(hasattr(interlock, "set_visual_traffic_light"))
        self.assertFalse(hasattr(interlock, "_visual_light"))
        self.assertNotIn("visual_traffic_light", interlock.snapshot())

        interlock.prepare(self.route, self.plan)
        view = interlock.motion_interlock()
        self.assertFalse(view["enabled"])
        self.assertFalse(view["blocked"])
        self.assertIsNone(view["speed_limit"])

        # motion_hold（gate_hold）通过非交通中断占位把车暂停，限速置空（不受影响）
        interlock.cruise.begin()
        interlock.cruise.request("meeting", "会车让行")
        hold = interlock.gate_hold()
        self.assertTrue(hold["blocked"])
        self.assertEqual(hold["reason"], "会车让行")

        remote = NavigationRemote("192.0.2.2", "pi",
                                  motion_interlock=interlock.motion_interlock,
                                  motion_hold=interlock.gate_hold)
        remote._motion_allowed = True
        remote._clock_offset = 0.0
        lease = remote._intent()
        self.assertTrue(lease["paused"])
        self.assertEqual(lease["pause_reason"], "会车让行")
        self.assertTrue(lease["traffic_enabled"])
        self.assertIsNone(lease["traffic_speed_limit"])
        interlock.close()

    def test_signal_listening_toggle_recovers_observer_dynamically(self):
        self.set_broadcast("green", 15)
        interlock = self.make_interlock(nav_cfg={
            "traffic_checkpoint": {"enabled": True, "settle_seconds": 0.0},
            "joint_avoid": {"enabled": False},
        }, fleet_cfg={"traffic_enabled": False})
        interlock.prepare(self.route, self.plan)
        self.assertIsNone(interlock._observer)
        pose = [self.gate300[0], self.gate300[1], 0.0]
        # 默认关闭时不产生检查点限速/停车
        interlock.update_traffic_checkpoint({"pose": pose, "pose_age": 0.1})
        self.assertFalse(interlock.motion_interlock()["blocked"])
        # 运行中打开广播监听开关：与桌面 update_traffic_checkpoint 一样自动重建 observer
        interlock.traffic_enabled = True
        for _ in range(6):
            self.now[0] += 0.1
            interlock.update_traffic_checkpoint(
                {"pose": pose, "pose_age": 0.05, "loop": {"distance": 6.2}})
        self.assertTrue(interlock.motion_interlock()["blocked"])
        interlock.close()

    def test_launch_payload_centerline_check_blocks_obstacle_crossing_connector(self):
        from carapp.core.navigation_path import world_to_grid

        grid = self.route.project.localization.grid
        plan = self.plan
        # 正常 #51 起点：通过中心线检查
        ok = launch_payload(plan, plan.start_pose, grid=grid)
        self.assertEqual(len(ok.points), len(plan.points))

        # 构造合成占用栅格：在定位与起点之间的接入段中点放一个占用格 -> 必须取消发车
        sx, sy, syaw = plan.points[0]
        px, py = sx + 0.08, sy - 0.06
        mx, my = (px + sx) / 2.0, (py + sy) / 2.0
        col, row = world_to_grid(grid, mx, my)
        g2 = dict(grid, data=list(grid["data"]))
        g2["data"][int(row) * g2["width"] + int(col)] = 100
        with self.assertRaises(ValueError) as ctx:
            launch_payload(plan, (px, py, syaw), grid=g2)
        self.assertIn("发车前检查失败", str(ctx.exception))

    def test_car_terminal_state_immediately_clears_interlock_and_cruise_phase(self):
        interlock = self.make_interlock(nav_cfg={
            "traffic_checkpoint": {"enabled": True, "settle_seconds": 0.0},
            "joint_avoid": {"enabled": False},
        })
        self.set_broadcast("green", 15)  # 互换后红灯
        interlock.prepare(self.route, self.plan)
        interlock.begin_cruise()
        self.assertEqual(interlock.snapshot()["cruise_phase"], "running")
        pose = [self.gate300[0], self.gate300[1], 0.0]
        session = {"running": True, "motion_active": True, "goal_state": "navigating"}
        for _ in range(5):
            self.now[0] += 0.1
            interlock.tick({"pose": pose, "pose_age": 0.05, "loop": {"distance": 6.2}}, session)
        self.assertTrue(interlock.motion_interlock()["blocked"])

        # 车端进入终态：即使还没 close，motion_interlock 也必须立即不再下发阻塞
        interlock.tick({"pose": pose}, {"goal_state": "aborted", "running": True})
        view = interlock.motion_interlock()
        self.assertFalse(view["enabled"])
        self.assertFalse(view["blocked"])
        self.assertIsNone(view["joint_cone"])
        self.assertIsNone(view["speed_limit"])
        self.assertEqual(interlock.snapshot()["cruise_phase"], "idle")
        interlock.close()


class CruiseNavigationConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.route = load_route()

    def test_desktop_navigation_config_used_and_no_visual_light_kwargs(self):
        import json
        from app_1_2.core.fleet import FleetRepository
        from app_1_2.core.fleet_cruise import FleetCruiseService, _LaunchContext

        repo = FleetRepository(
            Path(r"D:/intelligent_car/app_1_2/data/settings.json"),
            Path(r"D:/intelligent_car/app_1_2/data"),
        )
        svc = FleetCruiseService(repo)
        try:
            # 桌面 app/config/settings.json 中 joint_avoid 为 linear_speed=0.12, angular_speed=0.65
            desk = json.loads(Path(r"D:/intelligent_car/app/config/settings.json").read_text(encoding="utf-8"))
            self.assertEqual(svc._navigation["joint_avoid"]["linear_speed"],
                             desk["navigation"]["joint_avoid"]["linear_speed"])
            self.assertEqual(svc._navigation["joint_avoid"]["angular_speed"],
                             desk["navigation"]["joint_avoid"]["angular_speed"])
            self.assertFalse(hasattr(svc, "_traffic_cfg"))
            self.assertFalse(hasattr(svc, "_raw_cfg"))

            ctx = svc._context(self.route, self.route.project.upload(), 0.2)
            ctx = _LaunchContext(**{**ctx.__dict__, "route": self.route})
            kwargs_list = []

            class CaptureFactory:
                def __call__(self, **kwargs):
                    kwargs_list.append(kwargs)
                    raise RuntimeError("stop after capture")

            svc._interlock_factory = CaptureFactory()
            for v in svc._vehicles[:2]:
                with self.assertRaises(RuntimeError):
                    svc.create_interlock(v, ctx)
            self.assertEqual(len(kwargs_list), 2)
            for kwargs in kwargs_list:
                for removed in ("traffic_cfg", "raw_cfg", "control_hub", "traffic_light_factory"):
                    self.assertNotIn(removed, kwargs)
                self.assertEqual(kwargs["nav_cfg"]["joint_avoid"]["linear_speed"], 0.12)
                # ready_blockers 仍需 control_state / motion_in_use 判断 ROS 连接和底盘占用
                self.assertIn("motion_in_use", kwargs)
        finally:
            svc.shutdown()


if __name__ == "__main__":
    unittest.main()
