import json
import math
import socket
import tempfile
import threading
import time
import unittest
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from app_1_2.core.cruise_peer import normalize_origin
from app_1_2.core.cruise_route import DEFAULT_ROUTE, launch_payload, load_route
from app_1_2.core.fleet import FleetRepository
from app_1_2.core.fleet_cruise import FleetCruiseService

from carapp.core.loop_route import LoopRoute
from carapp.core.navigation_session import NavigationSession

ORIGIN = "http://127.0.0.1:8765"
# 测试里用很短的稳定窗口跑通流程；正式默认见 fleet_cruise._LaunchContext（3 s 最短收敛 + 2 s 稳定窗口）。
FAST_LOCALIZE = {
    "localize_settle_seconds": 0.05,
    "localize_stable_seconds": 0.05,
    "localize_min_samples": 2,
    "start_retry_interval": 0.05,
}


def wait_for(predicate, timeout=10.0, interval=0.05):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(interval)
    return predicate()


class FakeNavigationRemote:
    """代替 SSH 导航适配器：记录调用，并模拟车端导航状态机。"""

    created = []

    def __init__(self, host, username, password="", port=22, profile_id="", known_hosts=None,
                 connection_guard=None, motion_interlock=None, motion_hold=None):
        self.host = host
        self.username = username
        self.password = password
        self.port = port
        self.known_hosts = known_hosts
        self.motion_interlock = motion_interlock
        self.motion_hold = motion_hold
        self.fail_connect = False
        self.abort_after = None
        self.bundles = []
        self.seeds = []
        self.follow = None
        self.revoked = 0
        self.closed = False
        self.status_calls = 0
        self._connected = False
        self.running = False
        self.localized = False
        self.pose = None
        self.goal_state = "idle"
        self.detail = ""
        self.loop = None
        FakeNavigationRemote.created.append(self)

    @property
    def connected(self):
        return self._connected and not self.closed

    def connect(self):
        if self.fail_connect:
            raise RuntimeError("无法连接 %s：timed out" % self.host)
        self._connected = True
        return {"connected": True, "detail": "导航检查完成"}

    def start(self, bundle, speed=0.06, avoid=None):
        self.bundles.append({"bundle": bundle, "speed": speed, "avoid": avoid})
        self.running = True
        return {"running": True, "ready": False}

    def status(self):
        self.status_calls += 1
        if self.goal_state == "navigating":
            self.nav_status_calls = getattr(self, "nav_status_calls", 0) + 1
        if (self.goal_state == "navigating" and self.abort_after is not None
                and self.nav_status_calls >= self.abort_after):
            self.goal_state = "aborted"
            self.detail = "导航失败：前方通路被阻挡"
        return {
            "connected": True,
            "running": self.running,
            "ready": bool(self.running and self.localized),
            "localized": self.localized,
            "pose": self.pose,
            "pose_age": 0.05 if self.pose else 9.9,
            "goal_state": self.goal_state,
            "detail": self.detail,
            "loop": self.loop,
            "ready_reasons": [] if self.localized else ["localized"],
        }

    def initial_pose(self, x, y, yaw):
        self.seeds.append((x, y, yaw))
        self.localized = True
        self.pose = (x, y, yaw)
        return {"running": True, "localized": True, "ready": True}

    def follow_path(self, points, *, project_id, intent_epoch=None, pass_cost=253,
                    verify_path=False, turn_profile=None, laps=None, loop_start=0):
        LoopRoute(points, turn_profile, laps, loop_start)
        self.follow = {
            "points": tuple(points), "project_id": project_id, "pass_cost": pass_cost,
            "verify_path": verify_path, "turn_profile": turn_profile,
            "laps": laps, "loop_start": loop_start,
        }
        self.goal_state = "navigating"
        self.nav_status_calls = 0
        self.detail = "正在沿已验证道路路径行驶"
        self.loop = {"laps": 0, "completed": 1, "current": 2, "progress": 0.25,
                     "distance": 3.1, "length": 12.499}
        return {"running": True, "accepted": True, "goal_state": "navigating"}

    def cancel(self):
        self.goal_state = "canceled"
        self.detail = "导航已取消"
        return {"running": True, "canceled": True, "goal_state": "canceled"}

    def stop(self):
        self.running = False
        self.goal_state = "canceled"
        return {"connected": True, "running": False, "owned": False, "ready": False,
                "goal_state": "canceled", "motion_stopped": True}

    def request_cancel(self):
        self.revoked += 1
        return True

    def capture_intent(self):
        return 0

    def close(self):
        self.closed = True


def fast_session(remote):
    return NavigationSession(remote, heartbeat_interval=0.05)


class FakeLegacyPeer:
    """旧车巡航后端（app_3_4）的假 HTTP 服务，只处理 3、4 号车。"""

    def __init__(self):
        self.requests = []
        self.mode = "ok"
        self.state_payload = {
            "ok": True, "state": "idle", "speed": 0.25,
            "vehicles": [
                {"number": 3, "vehicle_id": "OLD-3", "name": "3 号车", "state": "idle",
                 "state_label": "待机", "ready": True, "started": False, "reason": "待机",
                 "gate": None, "loop": None},
                {"number": 4, "vehicle_id": "OLD-4", "name": "4 号车", "state": "idle",
                 "state_label": "待机", "ready": True, "started": False, "reason": "待机",
                 "gate": None, "loop": None},
            ],
        }
        self.start_payload = {
            "ok": True, "state": "accepted", "speed": 0.25,
            "reason": "3、4 号车巡航启动请求已受理（0.25 m/s）",
            "vehicles": [
                {"number": 3, "vehicle_id": "OLD-3", "name": "3 号车", "state": "connecting",
                 "state_label": "连接车端", "ready": True, "started": False, "accepted": True,
                 "reason": "已受理，正在启动巡航"},
                {"number": 4, "vehicle_id": "OLD-4", "name": "4 号车", "state": "connecting",
                 "state_label": "连接车端", "ready": True, "started": False, "accepted": True,
                 "reason": "已受理，正在启动巡航"},
            ],
        }
        self.stop_payload = {
            "ok": True, "state": "stopping",
            "reason": "已下发停止指令，3、4 号车正在停车并结束导航",
            "vehicles": [
                {"number": 3, "state": "stopping", "state_label": "正在停止", "ready": True,
                 "started": False, "reason": "正在停止巡航"},
                {"number": 4, "state": "stopping", "state_label": "正在停止", "ready": True,
                 "started": False, "reason": "正在停止巡航"},
            ],
        }
        peer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _reply(self, status, payload):
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                peer.requests.append(("GET", self.path, None))
                if peer.mode == "missing" or self.path != "/api/fleet/cruise/state":
                    self._reply(404, {"error": "接口不存在"})
                    return
                self._reply(200, peer.state_payload)

            def do_POST(self):
                length = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
                peer.requests.append(("POST", self.path, body))
                if peer.mode == "missing":
                    self._reply(404, {"error": "接口不存在"})
                    return
                if self.path == "/api/fleet/cruise/start":
                    self._reply(202 if peer.start_payload.get("ok") else 409, peer.start_payload)
                elif self.path == "/api/fleet/cruise/stop":
                    self._reply(200, peer.stop_payload)
                else:
                    self._reply(404, {"error": "接口不存在"})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.origin = "http://127.0.0.1:%d" % self.server.server_port
        self.worker = threading.Thread(target=self.server.serve_forever,
                                       kwargs={"poll_interval": 0.03}, daemon=True)
        self.worker.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join(2)

    def received(self, method, path):
        return [body for verb, target, body in self.requests if verb == method and target == path]


class CruiseRouteTests(unittest.TestCase):
    def test_bundled_route_builds_a_closed_loop(self):
        route = load_route()
        self.assertEqual(route.name, "小车路线_4版")
        self.assertTrue(route.archive.samefile(DEFAULT_ROUTE))
        self.assertEqual(route.archive.name, "小车路线_4版.json")
        self.assertEqual(route.project_id, "28c3627578fc")
        self.assertAlmostEqual(route.length, 12.393, delta=0.01)
        self.assertEqual(route.points[0][:2], route.points[-1][:2])
        self.assertLess(abs(math.remainder(route.points[0][2] - route.points[-1][2], math.tau)),
                        math.radians(15))
        self.assertEqual(len(route.profile), len(route.points) - 1)
        self.assertEqual(len(route.gates), 18)
        LoopRoute(route.points, route.profile, 0)

    def test_route_anchors_follow_current_network_nodes(self):
        from carapp.core.road_smoothing import MAX_NODE_GAP

        route = load_route()
        network = route.project.network
        self.assertAlmostEqual(route.length, sum(
            math.dist(a[:2], b[:2]) for a, b in zip(route.points, route.points[1:])), places=6)
        for gate in route.gates:
            node_xy = network.node(gate.label).pose[:2]
            self.assertLessEqual(math.dist(route.points[gate.index][:2], node_xy), MAX_NODE_GAP)
        # 1、2 号车默认起点均落在存档起点 #51 的最新节点坐标上。
        self.assertAlmostEqual(route.gate_for(0.0).as_dict()["label"], 51)
        for label in (51, 300):
            gate = route.gate_by_label(label)
            node_xy = network.node(label).pose[:2]
            self.assertLess(math.dist(route.points[gate.index][:2], node_xy), 1e-4)

        # 把存档 stroke 坐标整体偏移 8 cm（模拟路网节点移动前的旧打点），结果应保持不变。
        base = json.loads(DEFAULT_ROUTE.read_text(encoding="utf-8"))
        shifted = dict(base, stroke=[[x + 0.08, y - 0.06] for x, y in base["stroke"]])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "shifted.json"
            path.write_text(json.dumps(shifted), encoding="utf-8")
            rebuilt = load_route(path)
        self.assertEqual(rebuilt.points, route.points)
        self.assertAlmostEqual(rebuilt.length, route.length, places=6)

        missing = dict(base, labels=[base["labels"][0], 999999] + base["labels"][2:])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "missing-node.json"
            path.write_text(json.dumps(missing), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_route(path)

    def test_default_gates_put_the_two_cars_on_opposite_straights(self):
        route = load_route()
        first = route.gate_for(0.0)
        second = route.gate_for(route.length / 2)
        self.assertEqual(first.label, 51)
        self.assertEqual(second.label, 300)
        self.assertTrue(first.straight and second.straight)
        self.assertAlmostEqual(first.station, 0.0, delta=1e-6)
        self.assertAlmostEqual(second.station, route.length / 2, delta=0.2)
        self.assertLess(first.heading_change, math.radians(12))
        self.assertLess(second.heading_change, math.radians(12))

    def test_rotated_plan_starts_at_gate_and_stays_closed(self):
        route = load_route()
        gate = route.gate_for(route.length / 2)
        plan = route.plan(gate)
        self.assertEqual(len(plan.points), len(route.points))
        self.assertEqual(plan.points[0], plan.points[-1])
        self.assertEqual(plan.start_pose, route.points[gate.index])
        self.assertEqual(len(plan.profile), len(plan.points) - 1)
        self.assertEqual(plan.profile, route.profile[gate.index:] + route.profile[:gate.index])
        LoopRoute(plan.points, plan.profile, 0)
        self.assertEqual(route.gate_by_label(51).label, 51)
        with self.assertRaises(ValueError):
            route.gate_by_label(999999)

    def test_launch_payload_adds_connector_only_when_needed(self):
        route = load_route()
        plan = route.plan(route.gate_for(0.0))
        aligned = launch_payload(plan, plan.start_pose)
        self.assertEqual(aligned.loop_start, 0)
        self.assertEqual(aligned.laps, 0)
        self.assertEqual(len(aligned.points), len(plan.points))
        self.assertEqual(aligned.profile, plan.profile)

        offset = (plan.start_pose[0] + 0.05, plan.start_pose[1] - 0.05,
                  plan.start_pose[2] + 0.3)
        moved = launch_payload(plan, offset)
        self.assertGreater(moved.loop_start, 0)
        self.assertEqual(len(moved.points), moved.loop_start + len(plan.points))
        self.assertTrue(moved.profile.startswith("?" * moved.loop_start))
        self.assertEqual(moved.points[0][:2], (offset[0], offset[1]))
        LoopRoute(moved.points, moved.profile, 0, moved.loop_start)

        with self.assertRaises(ValueError):
            launch_payload(plan, (plan.start_pose[0] + 0.5, plan.start_pose[1], plan.start_pose[2]))
        with self.assertRaises(ValueError):
            launch_payload(plan, None)

    def test_launch_payload_matches_desktop_connector_rules(self):
        route = load_route()
        plan = route.plan(route.gate_by_label(51))
        # 位姿距起点 4 cm、朝向差约 6°：接入段首点严格等于实时定位（含 yaw），
        # 第二点到起点之间的 yaw 按桌面 _launch_points 用当前定位朝向插值。
        sx, sy, syaw = plan.start_pose
        live = (sx + 0.03, sy - 0.025, syaw - 0.1)
        launch = launch_payload(plan, live)
        self.assertEqual(launch.points[0], live)
        self.assertEqual(launch.points[launch.loop_start], plan.points[0])
        self.assertEqual(launch.loop_start + len(plan.points), len(launch.points))
        self.assertEqual(launch.profile[:launch.loop_start], "?" * launch.loop_start)
        self.assertTrue(launch.profile[launch.loop_start:] == plan.profile)
        LoopRoute(launch.points, launch.profile, 0, launch.loop_start)

        # 首尾朝向跨越 ±π 时不应误判为接近 0（abs(remainder) 在边界一致），
        # 偏差 0.03 m / 0.06 rad 不超过阈值时不加接入段。
        exact = launch_payload(plan, (sx, sy, syaw + 0.01))
        self.assertEqual(exact.loop_start, 0)
        self.assertEqual(exact.note, "首点已对齐当前定位")

    def test_invalid_archives_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            base = json.loads(DEFAULT_ROUTE.read_text(encoding="utf-8"))
            opened = dict(base, stroke=base["stroke"][:-1], labels=base["labels"][:-1])
            path = root / "open.json"
            path.write_text(json.dumps(opened), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_route(path)
            other = dict(base, kind="stroke")
            path = root / "stroke.json"
            path.write_text(json.dumps(other), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_route(path)
            with self.assertRaises(ValueError):
                load_route(root / "missing.json")


class FakeInterlock:
    """测试用轻量联锁：不启动真实 YOLO / rosbridge，只记录生命周期并暴露开关。"""

    instances = []

    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.traffic_enabled = bool(kwargs.get("fleet_cfg", {}).get("traffic_enabled", False))
        self.joint_avoid_enabled = True
        self.prepared = []
        self.ticks = 0
        self.begun = False
        self.deactivated = False
        self.closed = False
        self.engaged = None
        self.monitors_started = False
        self.blockers = []
        self.cancel_not_ready = (False, "")
        self.next_action = {"action": "none"}
        FakeInterlock.instances.append(self)

    def prepare(self, route, plan):
        self.prepared.append((route.name, plan.gate.label))

    def begin_cruise(self):
        self.begun = True

    def deactivate(self):
        self.deactivated = True

    def set_engaged(self, engaged):
        self.engaged = bool(engaged)

    def start_monitors(self):
        self.monitors_started = True

    def stop_traffic_checkpoint(self, **_kwargs):
        pass

    def ready_blockers(self, session_snapshot=None, status=None):
        return list(self.blockers)

    def cancel_if_not_ready(self, session_snapshot=None, status=None):
        if not self.blockers:
            return self.cancel_not_ready
        if all(str(b).startswith(("车端定位未就绪", "雷达数据未就绪")) for b in self.blockers):
            return False, "；".join(self.blockers)
        return True, "；".join(self.blockers)

    def gate_hold(self):
        return {"blocked": False, "reason": ""}

    def motion_interlock(self):
        return {"enabled": False, "blocked": False, "speed_limit": None}

    def observe_status(self, result, received_at=None):
        goal = str((result or {}).get("goal_state") or "")
        if goal in ("accepted", "planning", "navigating", "paused", "blocked", "canceling"):
            self._goal_seen_local = True
        elif goal in ("succeeded", "aborted", "error", "canceled", "idle") and getattr(self, "_goal_seen_local", False):
            self._goal_seen_local = False
            return {"action": "ended", "phase": goal, "reason": (result or {}).get("detail", "")}
        return {"action": "none"}

    def tick(self, status, session_snapshot, process_status=True, **_kwargs):
        self.ticks += 1
        if self.next_action and self.next_action.get("action") != "none":
            return self.next_action
        if process_status:
            return self.observe_status(dict(status or {}, goal_state=(status or {}).get("goal_state") or (session_snapshot or {}).get("goal_state")))
        return {"action": "none"}

    def snapshot(self):
        return {"mock": True, "ticks": self.ticks}

    def close(self):
        self.closed = True


class FleetCruiseServiceTests(unittest.TestCase):
    def setUp(self):
        FakeNavigationRemote.created = []
        FakeInterlock.instances = []
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.root = Path(storage.name)
        self.write_settings({})
        self.service = self.make_service()

    def write_settings(self, extra):
        settings = {
            "cars": [
                {"id": "CAR-1", "name": "1 号车", "host": "192.0.2.1"},
                {"id": "CAR-2", "name": "2 号车", "host": "192.0.2.2"},
            ],
            "navigation": {"speed": 0.25, "corner_radius": 0.05, "sandbox_pass_cost": 254},
            "terminal": {"port": 22, "username": "pi"},
        }
        settings.update(extra)
        fleet_cfg = dict(FAST_LOCALIZE)
        fleet_cfg.update(settings.get("fleet_cruise") or {})
        settings["fleet_cruise"] = fleet_cfg
        path = self.root / "settings.json"
        path.write_text(json.dumps(settings), encoding="utf-8")
        self.settings_path = path

    def make_service(self, **kwargs):
        repository = FleetRepository(self.settings_path, self.root)
        kwargs.setdefault("remote_factory", FakeNavigationRemote)
        kwargs.setdefault("session_factory", fast_session)
        kwargs.setdefault("password_reader", lambda: "secret")
        kwargs.setdefault("interlock_factory", FakeInterlock)
        kwargs.setdefault("native_vision_stopper", lambda *args, **kw: {
            "was_running": False, "running": False, "pids_before": ()})
        kwargs.setdefault("log", lambda text: None)
        return FleetCruiseService(repository, **kwargs)

    def wait_state(self, state, timeout=10.0):
        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == state, timeout),
                        self.service.snapshot())

    def test_start_accepts_both_clawpi_cars_and_reaches_infinite_cruise(self):
        result = self.service.start("req-1")
        self.assertTrue(result["ok"])
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["task_id"], "req-1")
        self.assertEqual([item["number"] for item in result["vehicles"]], [1, 2, 3, 4])
        self.assertEqual([item["gate"]["label"] for item in result["vehicles"][:2]], [51, 51])
        self.assertEqual([item["reason"] for item in result["vehicles"][2:]], ["旧车巡航后端待接入"] * 2)
        self.assertFalse(result["vehicles"][2]["ready"])
        self.assertEqual(result["route"]["name"], "小车路线_4版")
        self.assertAlmostEqual(result["route"]["length"], 12.393, delta=0.01)
        self.assertEqual(result["route"]["laps"], 0)

        self.wait_state("cruising")
        snapshot = self.service.snapshot()
        self.assertEqual(snapshot["state"], "cruising")
        self.assertEqual([item["state"] for item in snapshot["vehicles"][:2]],
                         ["cruising", "cruising"], snapshot["vehicles"][:2])
        self.assertTrue(all(item["started"] for item in snapshot["vehicles"][:2]))

        route = load_route()
        remotes = {remote.host: remote for remote in FakeNavigationRemote.created}
        self.assertEqual(set(remotes), {"192.0.2.1", "192.0.2.2"})
        for host, gate in (("192.0.2.1", 51), ("192.0.2.2", 51)):
            remote = remotes[host]
            self.assertEqual(remote.username, "pi")
            self.assertEqual(remote.password, "secret")
            self.assertTrue(remote.seeds)
            seed = remote.seeds[-1]
            expected = route.plan(route.gate_by_label(gate)).start_pose
            self.assertAlmostEqual(seed[0], expected[0], places=4)
            self.assertAlmostEqual(seed[1], expected[1], places=4)
            self.assertAlmostEqual(seed[2], expected[2], places=4)
            self.assertEqual(remote.follow["laps"], 0)
            self.assertEqual(remote.follow["loop_start"], 0)
            self.assertEqual(remote.follow["project_id"], "28c3627578fc")
            self.assertEqual(remote.follow["pass_cost"], 254)
            self.assertEqual(len(remote.follow["turn_profile"]), len(remote.follow["points"]) - 1)
            self.assertEqual(remote.bundles[0]["speed"], 0.25)
            self.assertIn("yaml_text", remote.bundles[0]["bundle"])
            self.assertEqual(remote.bundles[0]["bundle"]["project_id"], "28c3627578fc")

        self.assertTrue(wait_for(lambda: snapshot_loop(self.service), 3))
        self.assertEqual(self.service.snapshot()["vehicles"][0]["loop"]["laps"], 0)

    def test_same_request_id_is_deduplicated(self):
        first = self.service.start("same-id")
        second = self.service.start("same-id")
        self.assertEqual(first, second)
        self.wait_state("cruising")
        self.assertEqual(len(FakeNavigationRemote.created), 2)

    def test_second_start_while_cruising_is_blocked(self):
        self.service.start("first")
        self.wait_state("cruising")
        again = self.service.start("second")
        self.assertFalse(again["ok"])
        self.assertEqual(again["state"], "blocked")
        self.assertEqual(again["vehicles"][0]["reason"], "巡航任务已在运行（巡航中）")

    def test_stop_revokes_and_returns_to_idle(self):
        self.service.start("stop-1")
        self.wait_state("cruising")
        stopped = self.service.stop()
        self.assertTrue(stopped["ok"])
        self.assertEqual(stopped["state"], "stopping")
        self.assertEqual(stopped["vehicles"][0]["state"], "stopping")
        self.wait_state("idle", timeout=12)
        snapshot = self.service.snapshot()
        self.assertEqual([item["state"] for item in snapshot["vehicles"][:2]], ["stopped", "stopped"])
        for remote in FakeNavigationRemote.created:
            self.assertTrue(remote.closed)
            self.assertFalse(remote.running)
            self.assertGreaterEqual(remote.revoked, 1)
        idle = self.service.stop()
        self.assertTrue(idle["ok"])
        self.assertEqual(idle["state"], "idle")
        self.assertEqual(idle["reason"], "当前没有正在运行的巡航任务")

    def test_stop_during_startup_is_safe(self):
        self.service.start("early-stop")
        stopped = self.service.stop()
        self.assertTrue(stopped["ok"])
        self.wait_state("idle", timeout=12)
        self.assertEqual(self.service.snapshot()["vehicles"][0]["state"], "stopped")

    def test_restart_after_stop(self):
        self.service.start("round-1")
        self.wait_state("cruising")
        self.service.stop()
        self.wait_state("idle", timeout=12)
        again = self.service.start("round-2")
        self.assertTrue(again["ok"])
        self.wait_state("cruising")
        self.assertEqual(len(FakeNavigationRemote.created), 4)

    def test_start_uses_requested_speed_and_keeps_it_for_next_start(self):
        result = self.service.start("speed-1", speed=0.15)
        self.assertTrue(result["ok"])
        self.assertEqual(result["speed"], 0.15)
        self.assertIn("0.15 m/s", result["reason"])
        self.assertEqual(self.service.snapshot()["speed"], 0.15)
        self.wait_state("cruising")
        self.assertEqual({remote.bundles[0]["speed"] for remote in FakeNavigationRemote.created}, {0.15})
        self.service.stop()
        self.wait_state("idle", timeout=12)

        again = self.service.start("speed-2")
        self.assertEqual(again["speed"], 0.15)
        self.wait_state("cruising")
        self.assertEqual(FakeNavigationRemote.created[-1].bundles[0]["speed"], 0.15)
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_invalid_speed_is_rejected_before_starting_any_vehicle(self):
        for bad in (0.0, 0.01, 0.36, -0.1, float("nan"), float("inf"), "fast", True):
            with self.assertRaises(ValueError):
                self.service.start("bad-speed", speed=bad)
        self.assertEqual(FakeNavigationRemote.created, [])
        snapshot = self.service.snapshot()
        self.assertEqual(snapshot["state"], "idle")
        self.assertEqual(snapshot["speed"], 0.25)

    def test_same_request_id_keeps_first_speed(self):
        first = self.service.start("same-speed", speed=0.15)
        second = self.service.start("same-speed", speed=0.30)
        self.assertEqual(first, second)
        self.wait_state("cruising")
        self.assertEqual({remote.bundles[0]["speed"] for remote in FakeNavigationRemote.created}, {0.15})
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_connect_failure_is_reported_per_vehicle(self):
        def factory(host, *args, **kwargs):
            remote = FakeNavigationRemote(host, *args, **kwargs)
            remote.fail_connect = host.endswith(".2")
            return remote

        self.service = self.make_service(remote_factory=factory)
        self.service.start("fail-1")
        self.assertTrue(wait_for(
            lambda: [item["state"] for item in self.service.snapshot()["vehicles"][:2]] == ["cruising", "failed"]))
        second = self.service.snapshot()["vehicles"][1]
        self.assertIn("连接车端导航失败", second["reason"])
        self.assertIn("192.0.2.2", second["reason"])
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_aborted_goal_marks_vehicle_failed(self):
        def factory(host, *args, **kwargs):
            remote = FakeNavigationRemote(host, *args, **kwargs)
            remote.abort_after = 2
            return remote

        self.service = self.make_service(remote_factory=factory)
        self.service.start("abort-1")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "failed" for item in self.service.snapshot()["vehicles"][:2])))
        reason = self.service.snapshot()["vehicles"][0]["reason"]
        self.assertIn("巡航中断", reason)
        self.assertIn("前方通路被阻挡", reason)
        self.wait_state("idle", timeout=12)

    def test_configured_start_nodes_override_default_spacing(self):
        self.write_settings({"fleet_cruise": {"starts": {"1": 101, "CAR-2": 276}}})
        self.service = self.make_service()
        result = self.service.start("gate-1")
        self.assertEqual([item["gate"]["label"] for item in result["vehicles"][:2]], [101, 276])
        self.wait_state("cruising")
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_amcl_seed_once_and_launch_uses_converged_live_pose(self):
        """种子只发一次；即使一开始 localized=True，也要等后续定位收敛稳定后用实时 pose 算接入段。"""

        class DriftRemote(FakeNavigationRemote):
            def __init__(self, host, *args, **kwargs):
                super().__init__(host, *args, **kwargs)
                self.seed_at = None
                self.seed_pose = None

            def initial_pose(self, x, y, yaw):
                self.seeds.append((x, y, yaw))
                self.seed_at = time.monotonic()
                self.seed_pose = (x, y, yaw)
                # 与车端 _publish_initial 后一致：先不立即判 ready，等第一帧 AMCL 回来。
                self.localized = False
                self.pose = (x, y, yaw)
                return {"running": True, "localized": False, "ready": False}

            def status(self):
                if self.seed_at is not None and self.follow is None:
                    elapsed = time.monotonic() - self.seed_at
                    sx, sy, syaw = self.seed_pose
                    if elapsed < 0.08:
                        self.localized, self.pose = True, (sx, sy, syaw)
                    elif elapsed < 0.20:
                        # 位姿从种子附近向真实位置移动约 7 cm，中途一度 localized=False。
                        t = (elapsed - 0.08) / 0.12
                        self.localized = elapsed > 0.17
                        self.pose = (sx + 0.06 * t, sy - 0.04 * t, syaw + 0.08 * t)
                    else:
                        self.localized = True
                        self.pose = (sx + 0.06, sy - 0.04, syaw + 0.08)
                result = super().status()
                result["localized"] = self.localized
                result["ready"] = bool(self.running and self.localized)
                result["pose"] = self.pose
                return result

        self.write_settings({"fleet_cruise": {
            "localize_settle_seconds": 0.05,
            "localize_stable_seconds": 0.12,
            "localize_min_samples": 3,
        }})
        self.service = self.make_service(remote_factory=DriftRemote)
        result = self.service.start("amcl-drift")
        self.assertTrue(result["ok"])
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "cruising" for item in self.service.snapshot()["vehicles"][:2]),
            timeout=8))

        for remote in FakeNavigationRemote.created:
            self.assertEqual(len(remote.seeds), 1)
            self.assertIsNotNone(remote.follow)
            sx, sy, syaw = remote.seeds[0]
            converged = (sx + 0.06, sy - 0.04, syaw + 0.08)
            first = remote.follow["points"][0]
            self.assertAlmostEqual(first[0], converged[0], places=5)
            self.assertAlmostEqual(first[1], converged[1], places=5)
            self.assertAlmostEqual(first[2], converged[2], places=5)
            self.assertGreater(remote.follow["loop_start"], 0)
            self.assertFalse(remote.follow["verify_path"])
            self.assertEqual(remote.follow["laps"], 0)
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_amcl_queued_seed_is_left_to_car_runtime_without_resending(self):
        """车端返回 queued=True 时，由车端 AMCL 激活后自动发布，PC 不重复补发种子。"""

        class QueuedRemote(FakeNavigationRemote):
            def __init__(self, host, *args, **kwargs):
                super().__init__(host, *args, **kwargs)
                self.queued_at = None

            def initial_pose(self, x, y, yaw):
                self.seeds.append((x, y, yaw))
                self.queued_at = time.monotonic()
                self.localized = False
                self.pose = None
                return {"running": True, "localized": False, "ready": False, "queued": True}

            def status(self):
                if self.queued_at is not None and self.seeds and self.pose is None:
                    if time.monotonic() - self.queued_at >= 0.2:
                        x, y, yaw = self.seeds[0]
                        self.localized = True
                        self.pose = (x + 0.02, y + 0.01, yaw)
                result = super().status()
                result["pose_age"] = 0.05 if self.pose else 9.9
                return result

        self.service = self.make_service(remote_factory=QueuedRemote)
        self.service.start("amcl-queued")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "cruising" for item in self.service.snapshot()["vehicles"][:2]),
            timeout=8))
        for remote in FakeNavigationRemote.created:
            self.assertEqual(len(remote.seeds), 1)
            self.assertEqual(remote.follow["points"][0][:2],
                             (remote.seeds[0][0] + 0.02, remote.seeds[0][1] + 0.01))
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_amcl_jittering_pose_times_out_without_reseeding_or_launch(self):
        """位姿一直跳变时不发车，超时后单车报 failed，且全程没有二次重设种子。"""

        class JitterRemote(FakeNavigationRemote):
            def initial_pose(self, x, y, yaw):
                self.seeds.append((x, y, yaw))
                self.localized = True
                self.pose = (x, y, yaw)
                return {"running": True, "localized": False, "ready": False}

            def status(self):
                if self.seeds and self.follow is None:
                    sx, sy, syaw = self.seeds[0]
                    offset = 0.10 * math.sin(time.monotonic() * 12.0)
                    self.pose = (sx + offset, sy, syaw)
                return super().status()

        import dataclasses

        self.write_settings({"fleet_cruise": {
            "localize_settle_seconds": 0.05,
            "localize_stable_seconds": 0.2,
            "localize_min_samples": 3,
        }})
        self.service = self.make_service(remote_factory=JitterRemote)
        self.addCleanup(self.service.shutdown)
        original_context = self.service._context

        def short_context(*args, **kwargs):
            return dataclasses.replace(original_context(*args, **kwargs), ready_timeout=0.6)

        self.service._context = short_context
        self.service.start("amcl-jitter")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "failed" for item in self.service.snapshot()["vehicles"][:2]),
            timeout=8))
        for item, remote in zip(self.service.snapshot()["vehicles"][:2], FakeNavigationRemote.created):
            self.assertIn("定位稳定收敛超时", item["reason"])
            self.assertEqual(len(remote.seeds), 1)
            self.assertIsNone(remote.follow)
        self.wait_state("idle", timeout=12)

    def test_native_vision_closed_before_nav_start_and_failure_blocks_launch(self):
        calls = []

        def ok_stopper(host, **kwargs):
            calls.append((host, kwargs.get("label")))
            return {"was_running": True, "running": False, "pids_before": (123,)}

        self.service = self.make_service(native_vision_stopper=ok_stopper)
        self.service.start("native-ok")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "cruising" for item in self.service.snapshot()["vehicles"][:2])))
        self.assertEqual(len(calls), 2)
        # 原生进程关闭发生在 start（上传地图启动 Nav2）之前：关闭成功时 bundles 才会被写入
        for remote in FakeNavigationRemote.created:
            self.assertEqual(len(remote.bundles), 1)
        self.service.stop()
        self.wait_state("idle", timeout=12)

        calls.clear()
        FakeNavigationRemote.created.clear()

        def bad_stopper(host, **kwargs):
            raise RuntimeError("STOP_FAILED 进程仍在运行")

        self.service = self.make_service(native_vision_stopper=bad_stopper)
        self.service.start("native-bad")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "failed" for item in self.service.snapshot()["vehicles"][:2])))
        for item, remote in zip(self.service.snapshot()["vehicles"][:2], FakeNavigationRemote.created):
            self.assertIn("关闭小车原生态识别+跟踪失败", item["reason"])
            self.assertEqual(remote.bundles, [], "原生进程未关掉时不能启动 Nav2")
        self.wait_state("idle", timeout=12)

    def test_start_retries_desktop_backoff_and_transient_status_error_keeps_cruise(self):
        class FlakyStartRemote(FakeNavigationRemote):
            def __init__(self, host, *args, **kwargs):
                super().__init__(host, *args, **kwargs)
                self.start_calls = 0
                self.status_error_sent = False

            def start(self, bundle, speed=0.06, avoid=None):
                self.start_calls += 1
                if self.start_calls == 1:
                    raise RuntimeError("地图与定位服务尚未激活")
                return super().start(bundle, speed=speed, avoid=avoid)

            def status(self):
                if self.running and self.goal_state == "navigating" and not self.status_error_sent:
                    self.status_error_sent = True
                    raise RuntimeError("建图远端操作超时；不会自动重启")
                return super().status()

        self.service = self.make_service(remote_factory=FlakyStartRemote)
        self.service.start("flaky-start")
        self.assertTrue(wait_for(
            lambda: all(item["state"] == "cruising" for item in self.service.snapshot()["vehicles"][:2])))
        for remote in FakeNavigationRemote.created:
            self.assertEqual(remote.start_calls, 2, "start 未激活应重试一次后成功")
        # 偶发一次 status 超时（未达 3 次上限）不应把车误判为巡航中断
        self.assertTrue(time.monotonic() > 0)
        time.sleep(0.4)
        self.assertEqual([item["state"] for item in self.service.snapshot()["vehicles"][:2]],
                         ["cruising", "cruising"])
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_missing_route_blocks_start(self):
        self.service = self.make_service(route_path=self.root / "missing.json")
        result = self.service.start("missing-1")
        self.assertFalse(result["ok"])
        self.assertEqual(result["state"], "blocked")
        self.assertIn("找不到巡航路线文件", result["vehicles"][0]["reason"])
        self.assertEqual(result["vehicles"][2]["reason"], "旧车巡航后端待接入")
        self.assertEqual(FakeNavigationRemote.created, [])

    def test_interlock_is_wired_into_remote_lease_and_monitor_loop(self):
        interlocks = []

        class RecordingInterlock(FakeInterlock):
            def __init__(self, **kwargs):
                super().__init__(**kwargs)
                self.traffic_enabled = True
                interlocks.append(self)

        self.service.shutdown()
        self.service = self.make_service(interlock_factory=RecordingInterlock)
        self.service.start("interlock-wire-1")
        self.wait_state("cruising", timeout=15)
        self.assertEqual(len(interlocks), 2)
        self.assertTrue(all(item.prepared == [("小车路线_4版", 51)] for item in interlocks))
        self.assertTrue(all(item.begun for item in interlocks))
        remotes = {item.host: item for item in FakeNavigationRemote.created}
        for item in interlocks:
            host = item.kwargs["host"]
            self.assertIsNotNone(remotes[host].motion_interlock)
        self.assertTrue(wait_for(lambda: any(i.ticks > 0 for i in interlocks), 3))
        snap = self.service.snapshot()
        self.assertIsInstance(snap["vehicles"][0]["safety"], dict)
        self.service.stop()
        self.wait_state("idle", timeout=12)
        self.assertTrue(all(item.closed for item in interlocks))
        self.assertTrue(all(item.deactivated for item in interlocks))

    def test_monitor_ignores_stale_idle_until_goal_is_accepted(self):
        class SlowAcceptRemote(FakeNavigationRemote):
            def follow_path(self, points, **kwargs):
                result = super().follow_path(points, **kwargs)
                self.goal_state = "idle"
                return result

            def status(self):
                result = super().status()
                if self.follow is not None and self.goal_state == "idle":
                    if self.status_calls >= 12:
                        self.goal_state = "navigating"
                result["goal_state"] = self.goal_state
                return result

        self.service.shutdown()
        self.service = self.make_service(remote_factory=SlowAcceptRemote)
        result = self.service.start("slow-goal-1")
        self.assertTrue(result["ok"])
        self.wait_state("cruising", timeout=15)
        # 已进入过 navigating 之后短暂 paused（红绿灯停车）也不应判死
        for remote in FakeNavigationRemote.created:
            remote.goal_state = "paused"
        time.sleep(0.8)
        self.assertEqual(self.service.snapshot()["state"], "cruising")
        for remote in FakeNavigationRemote.created:
            remote.goal_state = "navigating"
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_cruise_hard_blocker_cancels_and_recoverable_blocker_waits(self):
        # 1) 可恢复阻塞（定位未就绪）：保持巡航不取消
        self.service = self.make_service()
        self.service.start("ready-soft")
        self.wait_state("cruising", timeout=12)
        for item in FakeInterlock.instances:
            item.blockers = ["车端定位未就绪（AMCL 未定位）", "雷达数据未就绪"]
        time.sleep(0.6)
        self.assertEqual(self.service.snapshot()["state"], "cruising")

        # 2) 硬阻塞（其他功能占用底盘）：触发取消并进入 failed，带桌面同款提示
        for item in FakeInterlock.instances:
            item.blockers = ["其他功能正在占用底盘"]
        self.assertTrue(wait_for(
            lambda: all(v["state"] == "failed" for v in self.service.snapshot()["vehicles"][:2]),
            timeout=10))
        for v in self.service.snapshot()["vehicles"][:2]:
            self.assertIn("导航已取消", v["reason"])
            self.assertIn("其他功能正在占用底盘", v["reason"])
        self.service.stop()
        self.wait_state("idle", timeout=12)

    def test_route_name_config_accepts_with_or_without_json_suffix(self):
        for configured in ("小车路线_4版", "小车路线_4版.json"):
            self.write_settings({"fleet_cruise": {"route": configured}})
            service = self.make_service()
            self.addCleanup(service.shutdown)
            route = service._route()
            self.assertEqual(route.name, "小车路线_4版")
            self.assertAlmostEqual(route.length, 12.393, delta=0.01)
            self.assertEqual(service._route_file().parent.name, "导航路线")

        # 带子目录的相对路径仍按相对仓库根目录解析。
        self.write_settings({"fleet_cruise": {"route": "app/捕获/导航路线/小车路线_4版.json"}})
        service = self.make_service()
        self.addCleanup(service.shutdown)
        self.assertTrue(service._route_file().is_file())
        self.assertEqual(service._route().name, "小车路线_4版")

    def test_snapshot_before_start_lists_route_and_four_vehicles(self):
        snapshot = self.service.snapshot()
        self.assertEqual(snapshot["state"], "idle")
        self.assertEqual(snapshot["route"]["name"], "小车路线_4版")
        self.assertEqual([item["number"] for item in snapshot["vehicles"]], [1, 2, 3, 4])


def snapshot_loop(service):
    return service.snapshot()["vehicles"][0].get("loop")


class FleetCruiseHttpTests(unittest.TestCase):
    def setUp(self):
        FakeNavigationRemote.created = []
        FakeInterlock.instances = []
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.root = Path(storage.name)
        self.settings = self.root / "settings.json"
        self.settings.write_text(json.dumps({
            "cars": [
                {"id": "CAR-1", "name": "1 号车", "host": "192.0.2.1"},
                {"id": "CAR-2", "name": "2 号车", "host": "192.0.2.2"},
            ],
            "navigation": {"speed": 0.25},
            "terminal": {"port": 22, "username": "pi"},
            "fleet_cruise": dict(FAST_LOCALIZE),
        }), encoding="utf-8")
        self.servers = []
        self.addCleanup(self._close_servers)

    def _close_servers(self):
        for server, worker in self.servers:
            server.shutdown()
            server.server_close()
            worker.join(2)

    def start_server(self, *, with_service=True):
        from app_1_2.main import build_server

        server = build_server(0, settings_path=self.settings, maps_path=self.root, offline=True)
        if with_service:
            repository = FleetRepository(self.settings, self.root)
            server.services.fleet_cruise = FleetCruiseService(
                repository, remote_factory=FakeNavigationRemote,
                session_factory=fast_session, password_reader=lambda: "secret",
                interlock_factory=FakeInterlock,
                native_vision_stopper=lambda *args, **kw: {
                    "was_running": False, "running": False, "pids_before": ()},
                log=lambda text: None,
            )
            self.addCleanup(server.services.fleet_cruise.shutdown)
        worker = threading.Thread(target=server.serve_forever,
                                  kwargs={"poll_interval": 0.03}, daemon=True)
        worker.start()
        self.servers.append((server, worker))
        return server

    def request(self, server, method, path, *, body=None):
        connection = HTTPConnection("127.0.0.1", server.server_port, timeout=5)
        try:
            headers = {"Origin": ORIGIN}
            if body is not None:
                headers["Content-Type"] = "application/json"
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            return (response.status, response.getheader("Access-Control-Allow-Origin"),
                    json.loads(response.read() or b"{}"))
        finally:
            connection.close()

    def test_start_state_and_stop_round_trip(self):
        server = self.start_server()
        status, allowed, report = self.request(
            server, "POST", "/api/fleet/cruise/start", body=json.dumps({"request_id": "http-1"}))
        self.assertEqual((status, allowed), (202, ORIGIN))
        self.assertTrue(report["ok"])
        self.assertEqual(report["state"], "accepted")
        self.assertTrue(wait_for(
            lambda: self.request(server, "GET", "/api/fleet/cruise/state")[2]["state"] == "cruising"))
        status, allowed, state = self.request(server, "GET", "/api/fleet/cruise/state")
        self.assertEqual((status, allowed), (200, ORIGIN))
        self.assertEqual([item["state"] for item in state["vehicles"][:2]], ["cruising", "cruising"])

        status, allowed, stopped = self.request(server, "POST", "/api/fleet/cruise/stop", body="{}")
        self.assertEqual((status, allowed), (200, ORIGIN))
        self.assertTrue(stopped["ok"])
        self.assertEqual(stopped["state"], "stopping")
        self.assertTrue(wait_for(
            lambda: self.request(server, "GET", "/api/fleet/cruise/state")[2]["state"] == "idle", timeout=12))

    def test_start_accepts_speed_and_rejects_invalid_speed(self):
        server = self.start_server()
        status, _, report = self.request(
            server, "POST", "/api/fleet/cruise/start",
            body=json.dumps({"request_id": "http-speed", "speed": 0.15}))
        self.assertEqual(status, 202)
        self.assertTrue(report["ok"])
        self.assertEqual(report["speed"], 0.15)
        self.assertTrue(wait_for(
            lambda: self.request(server, "GET", "/api/fleet/cruise/state")[2]["state"] == "cruising"))
        state = self.request(server, "GET", "/api/fleet/cruise/state")[2]
        self.assertEqual(state["speed"], 0.15)
        self.assertEqual({remote.bundles[0]["speed"] for remote in FakeNavigationRemote.created}, {0.15})
        self.request(server, "POST", "/api/fleet/cruise/stop", body="{}")
        self.assertTrue(wait_for(
            lambda: self.request(server, "GET", "/api/fleet/cruise/state")[2]["state"] == "idle", timeout=12))

        for body in ({"request_id": "bad-1", "speed": 0.9},
                     {"request_id": "bad-2", "speed": "fast"},
                     {"request_id": "bad-3", "speed": True},
                     {"request_id": "bad-4", "speed": 0.0}):
            status, _, report = self.request(
                server, "POST", "/api/fleet/cruise/start", body=json.dumps(body))
            self.assertEqual(status, 400, body)
            self.assertFalse(report["ok"])
            self.assertIn("巡航速度", report["reason"])

    def test_start_still_validates_request_id(self):
        server = self.start_server()
        status, _, report = self.request(
            server, "POST", "/api/fleet/cruise/start", body="{}")
        self.assertEqual(status, 400)
        self.assertFalse(report["ok"])

    def test_server_with_control_enabled_wires_cruise_service(self):
        from app_1_2.main import build_server

        server = build_server(0, settings_path=self.settings, maps_path=self.root,
                              offline=False, enable_probe=False)
        worker = threading.Thread(target=server.serve_forever,
                                  kwargs={"poll_interval": 0.03}, daemon=True)
        worker.start()
        self.servers.append((server, worker))
        self.addCleanup(server.services.fleet_cruise.shutdown)
        status, _, state = self.request(server, "GET", "/api/fleet/cruise/state")
        self.assertEqual(status, 200)
        self.assertEqual(state["state"], "idle")
        self.assertEqual([item["number"] for item in state["vehicles"]], [1, 2, 3, 4])

    def test_disabled_service_keeps_blocked_start_and_rejects_stop(self):
        server = self.start_server(with_service=False)
        status, _, report = self.request(
            server, "POST", "/api/fleet/cruise/start", body=json.dumps({"request_id": "offline-1"}))
        self.assertEqual(status, 409)
        self.assertFalse(report["ok"])
        self.assertEqual(report["state"], "blocked")
        status, _, report = self.request(server, "POST", "/api/fleet/cruise/stop", body="{}")
        self.assertEqual(status, 503)
        self.assertFalse(report["ok"])
        status, _, report = self.request(server, "GET", "/api/fleet/cruise/state")
        self.assertEqual(status, 503)
        self.assertEqual(report["state"], "idle")


class NormalizeOriginTests(unittest.TestCase):
    def test_accepts_plain_http_origins_only(self):
        self.assertEqual(normalize_origin("http://127.0.0.1:8768/"), "http://127.0.0.1:8768")
        self.assertEqual(normalize_origin(" https://legacy.example "), "https://legacy.example")
        self.assertEqual(normalize_origin("http://[::1]:8768"), "http://[::1]:8768")
        for bad in ("", None, "not-a-url", "ftp://127.0.0.1:8768", "http://user:pw@127.0.0.1:8768",
                    "http://127.0.0.1:8768/api", "http://127.0.0.1:8768/?x=1", "http://127.0.0.1:99999"):
            self.assertIsNone(normalize_origin(bad), bad)


class LegacyPeerTests(unittest.TestCase):
    """3、4 号车旧车后端的预留对接：转发、合并、不可用与未实现。"""

    def setUp(self):
        FakeNavigationRemote.created = []
        FakeInterlock.instances = []
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.root = Path(storage.name)
        self.peer = FakeLegacyPeer()
        self.addCleanup(self.peer.close)
        self.settings = self.root / "settings.json"
        self.write_settings({"fleet_cruise": {"legacy_origin": self.peer.origin}})
        self.service = self.make_service()
        self.addCleanup(self.service.shutdown)

    def write_settings(self, extra):
        settings = {
            "cars": [
                {"id": "CAR-1", "name": "1 号车", "host": "192.0.2.1"},
                {"id": "CAR-2", "name": "2 号车", "host": "192.0.2.2"},
            ],
            "navigation": {"speed": 0.25, "corner_radius": 0.05, "sandbox_pass_cost": 254},
            "terminal": {"port": 22, "username": "pi"},
        }
        settings.update(extra)
        fleet_cfg = dict(FAST_LOCALIZE)
        fleet_cfg.update(settings.get("fleet_cruise") or {})
        settings["fleet_cruise"] = fleet_cfg
        self.settings.write_text(json.dumps(settings), encoding="utf-8")

    def make_service(self):
        repository = FleetRepository(self.settings, self.root)
        return FleetCruiseService(
            repository, remote_factory=FakeNavigationRemote, session_factory=fast_session,
            password_reader=lambda: "secret", interlock_factory=FakeInterlock,
            native_vision_stopper=lambda *args, **kw: {
                "was_running": False, "running": False, "pids_before": ()},
            log=lambda text: None,
        )

    def test_snapshot_merges_legacy_vehicles_and_overall_state(self):
        self.peer.state_payload = {
            "ok": True, "state": "cruising", "speed": 0.30,
            "vehicles": [
                {"number": 3, "vehicle_id": "OLD-3", "name": "3 号车", "state": "cruising",
                 "state_label": "巡航中", "ready": True, "started": True, "reason": "巡航中，已按路线无限循环",
                 "gate": {"label": 12, "station": 1.2}, "loop": {"laps": 0, "completed": 2, "progress": 0.4}},
                {"number": 4, "vehicle_id": "OLD-4", "name": "4 号车", "state": "idle",
                 "state_label": "待机", "ready": True, "started": False, "reason": "待机"},
            ],
        }
        snapshot = self.service.snapshot()
        self.assertEqual(snapshot["state"], "cruising")
        self.assertEqual([item["number"] for item in snapshot["vehicles"]], [1, 2, 3, 4])
        third, fourth = snapshot["vehicles"][2:]
        self.assertEqual(third["state"], "cruising")
        self.assertTrue(third["started"])
        self.assertEqual(third["loop"]["completed"], 2)
        self.assertEqual(third["gate"]["label"], 12)
        self.assertTrue(fourth["ready"])
        self.assertFalse(fourth["started"])
        self.assertEqual(snapshot["speed"], 0.30)
        self.assertIn(("GET", "/api/fleet/cruise/state", None), self.peer.requests)

    def test_start_forwards_speed_and_merges_four_vehicles(self):
        result = self.service.start("peer-start", speed=0.15)
        self.assertTrue(result["ok"])
        self.assertEqual(result["state"], "accepted")
        self.assertEqual(result["speed"], 0.15)
        self.assertEqual([item["number"] for item in result["vehicles"]], [1, 2, 3, 4])
        self.assertTrue(all(item["accepted"] for item in result["vehicles"]))
        self.assertIn("1、2、3、4 号车巡航启动请求已受理", result["reason"])
        self.assertIn("0.15 m/s", result["reason"])
        self.assertEqual(self.peer.received("POST", "/api/fleet/cruise/start"),
                         [{"request_id": "peer-start", "speed": 0.15}])
        self.peer.state_payload = {
            "ok": True, "state": "cruising", "speed": 0.15,
            "vehicles": [
                {"number": 3, "vehicle_id": "OLD-3", "name": "3 号车", "state": "cruising",
                 "state_label": "巡航中", "ready": True, "started": True, "reason": "巡航中"},
                {"number": 4, "vehicle_id": "OLD-4", "name": "4 号车", "state": "cruising",
                 "state_label": "巡航中", "ready": True, "started": True, "reason": "巡航中"},
            ],
        }

        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == "cruising"))
        self.assertEqual({remote.bundles[0]["speed"] for remote in FakeNavigationRemote.created}, {0.15})
        snapshot = self.service.snapshot()
        self.assertEqual([item["state"] for item in snapshot["vehicles"][:2]], ["cruising", "cruising"])
        self.assertEqual([item["state"] for item in snapshot["vehicles"][2:]], ["cruising", "cruising"])
        self.assertTrue(all(item["started"] for item in snapshot["vehicles"][2:]))
        self.service.stop()

    def test_stop_forwards_and_lists_all_stopping_vehicles(self):
        self.service.start("peer-stop", speed=0.25)
        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == "cruising"))
        stopped = self.service.stop()
        self.assertTrue(stopped["ok"])
        self.assertEqual(stopped["state"], "stopping")
        self.assertEqual(stopped["reason"], "已下发停止指令，1、2、3、4 号车正在停车并结束导航")
        self.assertEqual([item["state"] for item in stopped["vehicles"][2:]], ["stopping", "stopping"])
        self.assertEqual(self.peer.received("POST", "/api/fleet/cruise/stop"), [{}])
        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == "idle", timeout=12))

    def test_legacy_blocked_start_reports_peer_reason_without_blocking_clawpi(self):
        self.peer.start_payload = {
            "ok": False, "state": "blocked", "reason": "旧车巡航未启动",
            "vehicles": [
                {"number": 3, "state": "cruising", "ready": True, "started": True,
                 "accepted": False, "reason": "巡航任务已在运行（巡航中）"},
                {"number": 4, "state": "idle", "ready": True, "started": False,
                 "accepted": False, "reason": "待机"},
            ],
        }
        result = self.service.start("peer-blocked", speed=0.25)
        self.assertTrue(result["ok"])
        self.assertIn("1、2 号车巡航启动请求已受理", result["reason"])
        self.assertEqual([item["number"] for item in result["vehicles"] if item["accepted"]], [1, 2])
        self.assertEqual(result["vehicles"][2]["reason"], "巡航任务已在运行（巡航中）")
        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == "cruising"))
        self.service.stop()

    def test_legacy_without_cruise_interface_reports_missing(self):
        self.peer.mode = "missing"
        result = self.service.start("peer-missing", speed=0.25)
        self.assertTrue(result["ok"])
        self.assertEqual([item["reason"] for item in result["vehicles"][2:]],
                         ["旧车巡航后端未提供巡航接口"] * 2)
        self.assertTrue(wait_for(lambda: self.service.snapshot()["state"] == "cruising"))
        snapshot = self.service.snapshot()
        self.assertEqual([item["reason"] for item in snapshot["vehicles"][2:]],
                         ["旧车巡航后端未提供巡航接口"] * 2)
        self.service.stop()

    def test_unreachable_legacy_keeps_clawpi_start_and_reports_reason(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.write_settings({"fleet_cruise": {"legacy_origin": "http://127.0.0.1:%d" % port}})
        service = self.make_service()
        self.addCleanup(service.shutdown)

        snapshot = service.snapshot()
        self.assertEqual(snapshot["state"], "idle")
        for item in snapshot["vehicles"][2:]:
            self.assertFalse(item["ready"])
            self.assertIn("旧车巡航后端未连接", item["reason"])

        result = service.start("peer-down", speed=0.25)
        self.assertTrue(result["ok"])
        self.assertIn("1、2 号车巡航启动请求已受理", result["reason"])
        self.assertEqual([item["number"] for item in result["vehicles"] if item["accepted"]], [1, 2])
        for item in result["vehicles"][2:]:
            self.assertIn("旧车巡航后端未连接", item["reason"])
        self.assertTrue(wait_for(lambda: service.snapshot()["state"] == "cruising"))
        service.stop()
        self.assertTrue(wait_for(lambda: service.snapshot()["state"] == "idle", timeout=12))

    def test_invalid_legacy_origin_falls_back_to_not_connected_placeholder(self):
        self.write_settings({"fleet_cruise": {"legacy_origin": "not-a-url"}})
        service = self.make_service()
        self.addCleanup(service.shutdown)
        snapshot = service.snapshot()
        self.assertEqual([item["reason"] for item in snapshot["vehicles"][2:]],
                         ["旧车巡航后端待接入"] * 2)

    def test_http_round_trip_forwards_speed_to_legacy_backend(self):
        from app_1_2.main import build_server

        server = build_server(0, settings_path=self.settings, maps_path=self.root, offline=True)
        server.services.fleet_cruise = self.service
        worker = threading.Thread(target=server.serve_forever,
                                  kwargs={"poll_interval": 0.03}, daemon=True)
        worker.start()
        try:
            connection = HTTPConnection("127.0.0.1", server.server_port, timeout=5)
            try:
                connection.request(
                    "POST", "/api/fleet/cruise/start",
                    body=json.dumps({"request_id": "http-peer", "speed": 0.15}),
                    headers={"Origin": ORIGIN, "Content-Type": "application/json"},
                )
                response = connection.getresponse()
                report = json.loads(response.read())
                self.assertEqual(response.status, 202)
            finally:
                connection.close()
            self.assertTrue(report["ok"])
            self.assertEqual([item["number"] for item in report["vehicles"]], [1, 2, 3, 4])
            self.assertTrue(all(item["accepted"] for item in report["vehicles"]))
            self.assertEqual(self.peer.received("POST", "/api/fleet/cruise/start"),
                             [{"request_id": "http-peer", "speed": 0.15}])
        finally:
            server.shutdown()
            server.server_close()
            worker.join(2)


if __name__ == "__main__":
    unittest.main()
