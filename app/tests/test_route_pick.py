"""巡航途中「检测小方块 → 停车夹取 → 继续剩余路线」的离线验证。

不连车：色块判定、连续帧确认、标定查找、租约暂停字段、状态机占位都在纯数据层验证。
"""
import copy
import threading
import time
import types
import unittest
from unittest.mock import patch

from carapp.config import DEFAULTS
from carapp.core import nav_pick
from carapp.core.block_watch import BLOCK_DEFAULTS, BlockWatch, block_reject, match_block
from carapp.core.cruise_state import (INTERRUPTED, PRIORITY_PICK, RESUMING, RUNNING,
                                      CruiseStateMachine)
from carapp.core.navigation_remote import NavigationRemote
from carapp.core.pick_reference import find_calibration, frame_topic_ok, preparation_pose
from carapp.features.navigation import NavigationTask
from carapp.features.tracking_pick import TrackingPickControls


def blob(**changes):
    base = dict(x=.5, y=.62, width=.06, height=.06, area=.004, bbox=[.47, .59, .53, .65])
    base.update(changes)
    return base


class BlockFilterTests(unittest.TestCase):
    def test_centred_square_in_front_is_accepted(self):
        self.assertTrue(match_block(blob()))

    def test_shape_size_and_position_limits_reject_decoys(self):
        cases = {
            # 细长的红灯条 / 大片红色遮挡物 / 太小的远处反光
            "长条": blob(width=.2, height=.02, area=.004),
            "太大": blob(area=.3, width=.4, height=.4),
            "太小": blob(area=.0005),
            # 画面顶部（不是车前地面）/ 侧面（不在正前方）
            "太远": blob(y=.2),
            "侧面": blob(x=.95),
        }
        for name, sample in cases.items():
            with self.subTest(name):
                self.assertFalse(match_block(sample))

    def test_missing_or_broken_values_are_not_a_block(self):
        for sample in (None, {}, blob(width=0), blob(height=-1), blob(area="x")):
            self.assertFalse(match_block(sample))

    def test_reject_reason_explains_why_the_car_did_not_stop(self):
        self.assertEqual(block_reject(blob()), "")
        self.assertIn("长宽比", block_reject(blob(width=.2, height=.02)))
        self.assertIn("面积太小", block_reject(blob(area=.0005)))
        self.assertIn("离得太远", block_reject(blob(y=.2)))
        self.assertIn("正前方", block_reject(blob(x=.95)))
        self.assertIn("没有目标", block_reject(None))


class _FakeTracker:
    """替身：只回放调用方塞进去的快照，不起线程。"""

    def __init__(self):
        self.frames = []
        self.started = self.stopped = 0
        self.resets = 0
        self.alive = False

    def start(self):
        self.started += 1
        self.alive = True

    def is_alive(self):
        return self.alive

    def stop(self):
        self.stopped += 1

    def reset(self, *_args):
        self.resets += 1

    def submit(self, payload):
        pass

    def snapshot(self):
        return dict(self.frames[0]) if self.frames else {"frame_id": 0, "target": None}


class BlockWatchTests(unittest.TestCase):
    def setUp(self):
        self.tracker = _FakeTracker()
        self.watch = BlockWatch(frames=3, tracker=self.tracker)
        self.watch.start()

    def test_needs_consecutive_new_frames(self):
        for frame in (1, 2):
            self.tracker.frames = [{"frame_id": frame, "target": blob()}]
            self.assertIsNone(self.watch.poll(), "第 %d 帧不该确认" % frame)
        self.tracker.frames = [{"frame_id": 3, "target": blob()}]
        self.assertEqual(self.watch.poll()["area"], .004)

    def test_same_frame_is_not_counted_twice(self):
        self.tracker.frames = [{"frame_id": 7, "target": blob()}]
        self.watch.poll()
        self.watch.poll()
        self.tracker.frames = [{"frame_id": 8, "target": blob()}]
        self.assertIsNone(self.watch.poll(), "同一帧重复读取不能凑数")

    def test_a_bad_frame_resets_the_streak(self):
        for frame in (1, 2):
            self.tracker.frames = [{"frame_id": frame, "target": blob()}]
            self.watch.poll()
        self.tracker.frames = [{"frame_id": 3, "target": blob(area=.3)}]   # 大片红色遮挡
        self.assertIsNone(self.watch.poll())
        self.tracker.frames = [{"frame_id": 4, "target": blob()}]
        self.assertIsNone(self.watch.poll(), "断掉的连续帧必须重新计数")

    def test_confirmed_block_fires_once_then_recounts(self):
        self.tracker.frames = [{"frame_id": 1, "target": blob()}]
        self.watch.poll(); self.watch.poll()
        self.tracker.frames = [{"frame_id": 2, "target": blob()}]
        self.watch.poll()
        self.tracker.frames = [{"frame_id": 3, "target": blob()}]
        self.assertIsNotNone(self.watch.poll())
        self.tracker.frames = [{"frame_id": 4, "target": blob()}]
        self.assertIsNone(self.watch.poll(), "确认后要重新攒帧，不能每帧都触发")

    def test_stopped_watch_ignores_frames_but_keeps_its_thread(self):
        self.watch.stop()
        self.tracker.frames = [{"frame_id": 9, "target": blob()}]
        self.assertIsNone(self.watch.poll())
        # 追踪线程不销毁：第二段巡航直接复用，重启 Thread 会抛异常。
        self.watch.start()
        self.assertEqual(self.tracker.started, 1)


class PickReferenceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = copy.deepcopy(DEFAULTS)
        self.car = dict(self.cfg["car"], profile_id="HW-TEST", host="10.0.0.5")
        self.cfg["cars"] = [dict(id="HW-TEST", host="10.0.0.5", sta_host="192.168.1.5")]
        self.cal = dict(x=.5, y=.8, width=.2, host="HW-TEST", color="red",
                        pose={"pitch": 1300, "yaw": 1500, "arm": 1700},
                        version=2, contact_confirmed=True)

    def _put(self, key, value):
        self.cfg["tracking_pick"]["calibrations"][key] = value

    def test_calibration_is_found_by_profile_then_by_endpoint(self):
        self._put("192.168.1.5:red", self.cal)
        self.assertEqual(find_calibration(self.cfg, self.car, "red")["y"], .8)

    def test_legacy_address_host_is_migrated_to_the_car_identity(self):
        legacy = dict(self.cal, host="192.168.1.5")
        self._put("HW-TEST:red", legacy)
        found = find_calibration(self.cfg, self.car, "red")
        self.assertEqual(found["host"], "HW-TEST")

    def test_missing_calibration_returns_none(self):
        self.assertIsNone(find_calibration(self.cfg, self.car, "blue"))

    def test_preparation_pose_uses_the_car_override(self):
        pose = preparation_pose(self.cfg, self.car)
        self.assertIn("pitch", pose)
        self.cfg["tracking_pick"].setdefault("preparation_poses", {})["HW-TEST"] = {"arm": 1650}
        self.assertEqual(preparation_pose(self.cfg, self.car)["arm"], 1650)


class MotionHoldIntentTests(unittest.TestCase):
    def test_hold_pauses_the_lease_without_touching_traffic_settings(self):
        hold = dict(blocked=True, reason="发现正方形色块，停车夹取")
        remote = NavigationRemote("unused.invalid", "user", motion_hold=lambda: hold)
        intent = remote._intent()
        self.assertTrue(intent["paused"])
        self.assertEqual(intent["pause_reason"], hold["reason"])
        # 车端只有 traffic_enabled 为真时才认这次暂停，但不能再顺带限速。
        self.assertTrue(intent["traffic_enabled"])
        self.assertIsNone(intent["traffic_speed_limit"])

    def test_traffic_reason_wins_when_both_hold(self):
        interlock = dict(enabled=True, blocked=True, reason="红灯停车")
        hold = dict(blocked=True, reason="夹取")
        remote = NavigationRemote("unused.invalid", "user",
                                  motion_interlock=lambda: interlock, motion_hold=lambda: hold)
        self.assertEqual(remote._intent()["pause_reason"], "红灯停车")

    def test_released_hold_leaves_no_pause_field(self):
        state = dict(blocked=False, reason="")
        remote = NavigationRemote("unused.invalid", "user", motion_hold=lambda: state)
        self.assertNotIn("paused", remote._intent())
        state.update(blocked=True, reason="夹取")
        self.assertTrue(remote._intent()["paused"])

    def test_hold_callback_failure_fails_closed(self):
        remote = NavigationRemote("unused.invalid", "user",
                                  motion_hold=lambda: (_ for _ in ()).throw(ValueError("x")))
        intent = remote._intent()
        self.assertTrue(intent["paused"])
        self.assertIn("失败", intent["pause_reason"])


class NavPickTests(unittest.TestCase):
    def test_missing_calibration_refuses_before_touching_the_car(self):
        calls = []
        ctx = types.SimpleNamespace(
            state_for=lambda vid: types.SimpleNamespace(get=lambda *a: None),
            publish_servo=lambda *a, **k: calls.append("servo"),
            publish_twist=lambda *a, **k: calls.append("twist"),
            stop_base=lambda *a, **k: calls.append("stop"))
        cfg = copy.deepcopy(DEFAULTS)
        cfg["tracking_pick"]["calibrations"] = {}
        ok, detail = nav_pick.run_pick(ctx, "v1", cfg, cfg["car"], "red",
                                       tracker=types.SimpleNamespace(reset=lambda *a: None))
        self.assertFalse(ok)
        self.assertIn("标定", detail)
        self.assertEqual(calls, [], "没有标定时一条指令都不该发")


class CruiseGateTests(unittest.TestCase):
    """NavigationTask 上的状态机：开始巡航、被夹取占位、结束清理。"""

    def setUp(self):
        self.notices = []
        self.cfg = copy.deepcopy(DEFAULTS)
        self.cfg["navigation"]["route_pick"]["enabled"] = True
        self.ctx = types.SimpleNamespace(
            cfg=self.cfg, active_vehicle_id="v1",
            config_for=lambda vid: self.cfg,
            state_for=lambda vid: types.SimpleNamespace(get=lambda *a: None),
            stop_base=lambda *a, **k: True,
            publish_twist=lambda *a, **k: True,
            publish_servo=lambda *a, **k: True)
        self.feature = types.SimpleNamespace(ctx=self.ctx)
        self.task = NavigationTask(self.feature, "v1")
        self.task._notice = lambda text, error=False: self.notices.append(text)
        # 巡航中的常态：车端目标已接上。
        self.task._last_goal_state = "navigating"

    def test_a_stale_idle_status_does_not_end_the_cruise(self):
        """下发后车端 state.json 还停在上一轮 idle：不能据此结束巡航态。"""
        self.task.begin_cruise()
        self.task.sandbox.on_status(dict(goal_state="idle"))
        self.assertEqual(self.task.cruise.phase, RUNNING)
        self.assertTrue(self.task.block_watch._started, "检测线程不能被旧状态停掉")
        self.task.sandbox.on_status(dict(goal_state="navigating"))
        self.task.sandbox.on_status(dict(goal_state="succeeded"))
        self.assertEqual(self.task.cruise.phase, "idle")

    def test_begin_and_end_cruise_track_the_gate(self):
        self.task.begin_cruise()
        self.assertEqual(self.task.cruise.phase, RUNNING)
        self.task.end_cruise()
        self.assertEqual(self.task.cruise.phase, "idle")
        self.assertFalse(self.task.gate_hold()["blocked"])

    def test_pick_hold_pauses_navigation_then_releases(self):
        self.task._watch = lambda: types.SimpleNamespace(start=lambda: None, stop=lambda: None)
        self.task.begin_cruise()
        self.task._begin_pick(blob())
        hold = self.task.gate_hold()
        self.assertTrue(hold["blocked"])
        self.assertIn("色块", hold["reason"])
        self.task._supervise_cruise()                 # 推进状态机：running -> interrupted
        self.assertEqual(self.task.cruise.phase, INTERRUPTED)
        self.assertTrue(any("检测到正方形色块" in text for text in self.notices))

    def test_successful_pick_releases_the_hold_so_the_route_continues(self):
        watch = types.SimpleNamespace(start=lambda: None, stop=lambda: None,
                                      tracker=types.SimpleNamespace(reset=lambda: None),
                                      poll=lambda: blob())
        self.task._watch = lambda: watch
        self.task._wait_paused = lambda *a, **k: True
        self.task._wait_pick_ready = lambda *a, **k: True
        self.task.begin_cruise()
        with patch.object(nav_pick, "run_pick", return_value=(True, "动作完成（请确认是否夹住）")):
            self.task._supervise_cruise()
            for _ in range(200):
                if not self.task._picking:
                    break
                time.sleep(.01)
            self.task._supervise_cruise()      # 夹取线程的提示由主线程统一播报
        self.assertFalse(self.task._picking)
        self.assertFalse(self.task.gate_hold()["blocked"], "夹取成功后必须解除占位让导航继续")
        self.assertGreater(self.task._pick_until, 0., "夹完要冷却一段，避免原地反复夹取")
        self.assertTrue(any("继续巡航" in text for text in self.notices))

    def test_failed_pick_releases_the_hold_and_skips_retrying(self):
        """夹取失败也要撤销占位：留着它会让巡航永久 interrupted、连检测都停。"""
        watch = types.SimpleNamespace(start=lambda: None, stop=lambda: None,
                                      tracker=types.SimpleNamespace(reset=lambda: None),
                                      poll=lambda: blob())
        self.task._watch = lambda: watch
        self.task._wait_paused = lambda *a, **k: True
        self.task._wait_pick_ready = lambda *a, **k: True
        self.task.begin_cruise()
        with patch.object(nav_pick, "run_pick", return_value=(False, "目标丢失")):
            self.task._supervise_cruise()
            for _ in range(200):
                if not self.task._picking:
                    break
                time.sleep(.01)
            self.task._supervise_cruise()
        self.assertFalse(self.task.gate_hold()["blocked"], "失败也要撤销暂停，车继续剩余路线")
        self.assertEqual(self.task.cruise.phase, RUNNING, "状态机不能卡在 interrupted")
        self.assertTrue(self.task._pick_failed, "同一次巡航不再重试")
        self.assertTrue(any("自动夹取未完成" in text for text in self.notices))
        self.assertTrue(any("继续剩余路线" in text for text in self.notices))

    def test_no_pick_while_a_red_light_holds_the_route(self):
        self.task._watch = lambda: types.SimpleNamespace(start=lambda: None, stop=lambda: None,
                                                         poll=lambda: blob())
        self.ctx.motion_interlock = lambda: dict(enabled=True, blocked=True, reason="红灯停车")
        self.task.begin_cruise()
        self.task._supervise_cruise()
        self.assertFalse(self.task._picking, "红灯时不能驱动底盘去夹取")
        self.assertFalse(self.task.gate_hold()["blocked"])

    def test_a_failed_pick_is_not_retried_in_the_same_cruise(self):
        """现场 3 秒内触发两次：失败后再看到方块也不能原地反复停车。"""
        self.task._watch = lambda: types.SimpleNamespace(
            start=lambda: None, stop=lambda: None,
            sample=lambda: (blob(), ""), poll=lambda: blob())
        self.task.begin_cruise()
        self.task._pick_problem = lambda: ""
        self.task._pick_failed = True
        self.task._supervise_cruise()
        self.assertFalse(self.task._picking)
        self.task.begin_cruise()                  # 重新开始导航后复位
        self.assertFalse(self.task._pick_failed)

    def test_end_cruise_cancels_a_pick_in_flight(self):
        self.task._watch = lambda: types.SimpleNamespace(start=lambda: None, stop=lambda: None)
        self.task.begin_cruise()
        self.task._begin_pick(blob())
        cancelled = []
        self.task._pick_slot["runner"] = types.SimpleNamespace(cancel=lambda: cancelled.append(True))
        self.task.end_cruise()
        self.assertEqual(cancelled, [True])
        self.assertFalse(self.task._picking)


class SharedRuleTests(unittest.TestCase):
    """「夹取」页和导航途中自动夹取共用同一份标定/姿态规则。

    两边曾经各写一份：规则一旦有一处取值不同，同一份标定就会在其中一边被
    判成「姿态已变化」，现场只表现为「点了没反应」。
    """

    def setUp(self):
        self.cfg = copy.deepcopy(DEFAULTS)
        self.cfg["car"] = {"profile_id": "HW-TEST", "host": "10.0.0.9"}
        self.color = self.cfg["tracking_pick"]["color"]
        pose = preparation_pose(self.cfg, self.cfg["car"])
        self.cfg["tracking_pick"]["calibrations"]["HW-TEST:" + self.color] = dict(
            x=.5, y=.62, width=.06, host="HW-TEST", color=self.color,
            pose=pose, version=2, contact_confirmed=True)
        # 只取页面控件的纯规则方法：不建 Tk、不启线程。
        self.controls = object.__new__(TrackingPickControls)
        self.controls.ctx = types.SimpleNamespace(cfg=self.cfg)
        self.controls.cfg = self.cfg["tracking_pick"]
        self.controls.owner = types.SimpleNamespace(task_config=lambda: self.cfg)

    def test_page_and_navigation_read_the_same_calibration(self):
        page = self.controls.calibration()
        nav = find_calibration(self.cfg, self.cfg["car"], self.color)
        self.assertIsNotNone(page)
        self.assertEqual(page, nav)
        self.assertEqual(self.controls.key(), "HW-TEST:" + self.color)
        self.assertEqual(self.controls.car_identity(), "HW-TEST")

    def test_page_and_navigation_compute_the_same_preparation_pose(self):
        self.assertEqual(self.controls.pose(),
                         preparation_pose(self.cfg, self.cfg["car"]))


class PickPreconditionTests(unittest.TestCase):
    """导航途中夹取的前置检查：与「一键追踪夹取」的 require_camera() 等价。"""

    def setUp(self):
        self.cfg = copy.deepcopy(DEFAULTS)
        self.cfg["navigation"]["route_pick"]["enabled"] = True
        self.camera = types.SimpleNamespace(topic="/image_raw")
        self.bridge = types.SimpleNamespace(connected=True)
        self.ctx = types.SimpleNamespace(
            cfg=self.cfg, active_vehicle_id="v1",
            config_for=lambda vid: self.cfg,
            state_for=lambda vid: types.SimpleNamespace(get=lambda *a: None),
            camera_for=lambda vid: self.camera,
            bridge_for=lambda vid: self.bridge,
            stop_base=lambda *a, **k: True,
            publish_twist=lambda *a, **k: True,
            publish_servo=lambda *a, **k: True)
        self.task = NavigationTask(types.SimpleNamespace(ctx=self.ctx), "v1")
        self.task._notice = lambda *a, **k: None

    def test_only_raw_frames_reach_the_watcher(self):
        submitted = []
        self.task.block_watch = types.SimpleNamespace(
            submit=lambda payload: submitted.append(payload), start=lambda: None)
        self.task.cruise.begin()

        self.camera.topic = "/line_following/image_result"
        self.task.accept_frame(1., b"annotated", "jpeg")
        self.assertEqual(submitted, [], "带标注/压缩流不能用于颜色伺服")

        self.camera.topic = "/image_raw"
        self.task.accept_frame(1., b"raw", "jpeg")
        self.assertEqual(submitted, [b"raw"])

    def test_problem_names_the_reason_instead_of_failing_silently(self):
        self.assertEqual(self.task._pick_problem(), "")
        self.camera.topic = "/line_following/image_result"
        self.assertIn("/image_raw", self.task._pick_problem())
        self.camera.topic = "/image_raw"
        self.bridge.connected = False
        self.assertIn("未连接", self.task._pick_problem())

    def test_cruise_does_not_begin_a_pick_while_frames_are_unusable(self):
        self.task._watch = lambda: types.SimpleNamespace(start=lambda: None, stop=lambda: None)
        self.camera.topic = "/line_following/image_result"
        self.task.begin_cruise()
        self.task._last_goal_state = "navigating"
        self.task._supervise_cruise()
        self.assertFalse(self.task._picking, "画面不可用时不能停车去夹")

    def test_frames_keep_coming_while_the_gate_is_interrupted(self):
        """状态机被占位时识别线程也要继续收帧，否则诊断会说「画面里没目标」。"""
        submitted = []
        self.task.block_watch = types.SimpleNamespace(
            submit=lambda payload: submitted.append(payload), start=lambda: None)
        self.task.cruise.begin()
        self.task.cruise.request("pick", "停车夹取", PRIORITY_PICK)
        self.task.cruise.step()
        self.assertEqual(self.task.cruise.phase, INTERRUPTED)
        self.task.accept_frame(1., b"raw", "jpeg")
        self.assertEqual(submitted, [b"raw"])

    def test_an_interrupted_gate_still_writes_diagnostic_logs(self):
        """以前占位会让 _supervise_cruise 直接早退，现场一条日志都没有。"""
        logs = []
        self.ctx.log = logs.append
        self.task._watch = lambda: types.SimpleNamespace(
            start=lambda: None, sample=lambda: (blob(), ""))
        self.task.begin_cruise()
        self.task.cruise.request("pick", "停车夹取", PRIORITY_PICK)
        self.task.cruise.step()
        self.task._block_log_at = 0.
        self.task._supervise_cruise()
        self.assertTrue(any("巡航夹取" in line for line in logs))
        self.assertTrue(any("占位暂停" in line for line in logs),
                        "日志要说清为什么这个方块没有被触发")


class PickOdometryTests(unittest.TestCase):
    """夹取的位姿要跟导航用同一来源：MapModel 的定位，而不是只看 /odom。

    现场日志「里程计无数据或过期，禁止自动接近」就是只读 state["pose"] 造成的：
    导航页显示的位姿来自 TF/AMCL 合成，state 里那条 /odom 未必在更新。
    """

    def setUp(self):
        self.cfg = copy.deepcopy(DEFAULTS)
        self.state = {"pose": None, "pose_seen_at": 0.}
        self.ctx = types.SimpleNamespace(
            cfg=self.cfg, active_vehicle_id="v1", config_for=lambda vid: self.cfg,
            state_for=lambda vid: types.SimpleNamespace(
                get=lambda key, default=None: self.state.get(key, default)),
            camera_for=lambda vid: types.SimpleNamespace(topic="/image_raw"),
            bridge_for=lambda vid: types.SimpleNamespace(connected=True),
            stop_base=lambda *a, **k: True, publish_twist=lambda *a, **k: True,
            publish_servo=lambda *a, **k: True)
        self.task = NavigationTask(types.SimpleNamespace(ctx=self.ctx), "v1")

    def test_fresh_map_pose_is_used_even_when_odom_is_empty(self):
        self.task.model = types.SimpleNamespace(
            snapshot=lambda: dict(pose=(1., 2., .3), pose_age=.2, pose_stale=False))
        odom = self.task._pick_odometry()
        self.assertEqual(odom["pose"], (1., 2., .3))
        self.assertLess(time.monotonic() - odom["seen_at"], 1.5,
                        "折算出来的时间戳必须是 monotonic，否则会被判过期")

    def test_stale_map_pose_falls_back_to_session_odometry(self):
        self.task.model = types.SimpleNamespace(
            snapshot=lambda: dict(pose=(9., 9., 0.), pose_age=30., pose_stale=True))
        self.state.update(pose=(.5, -.5, .1), pose_seen_at=time.monotonic())
        odom = self.task._pick_odometry()
        self.assertEqual(odom["pose"], (.5, -.5, .1))

    def test_no_pose_anywhere_reports_none(self):
        self.task.model = types.SimpleNamespace(
            snapshot=lambda: dict(pose=None, pose_age=None, pose_stale=False))
        self.assertIsNone(self.task._pick_odometry())

    def test_a_known_pose_is_reused_after_localization_goes_quiet(self):
        """暂停后 TF 刷新变慢：沿用最后一次位姿，别判成「没有里程计」。"""
        self.task._pick_pose, self.task._pick_pose_at = (1., 2., .3), time.monotonic()
        self.task.model = types.SimpleNamespace(
            snapshot=lambda: dict(pose=None, pose_age=None, pose_stale=True))
        odom = self.task._pick_odometry()
        self.assertEqual(odom["pose"], (1., 2., .3))

    def test_pick_waits_briefly_for_a_fresh_frame(self):
        """相机刚断流就开夹取只会白费一次机会：等新帧，等不到才放弃。"""
        self.task._picking = True
        stale = types.SimpleNamespace(
            tracker=types.SimpleNamespace(snapshot=lambda: dict(seen_at=0., target=None)))
        self.task._watch = lambda: stale
        self.task.model = types.SimpleNamespace(
            snapshot=lambda: dict(pose=(1., 2., .3), pose_age=.1, pose_stale=False))
        self.assertFalse(self.task._wait_pick_ready(.2))

        fresh = types.SimpleNamespace(tracker=types.SimpleNamespace(
            snapshot=lambda: dict(seen_at=time.monotonic(), target=blob())))
        self.task._watch = lambda: fresh
        self.assertTrue(self.task._wait_pick_ready(.2))


if __name__ == "__main__":
    unittest.main()
