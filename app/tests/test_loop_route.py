"""Offline loop route, action handoff, traffic and desktop regression tests."""
from concurrent.futures import Future
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.loop_route import LoopRoute
from carapp.core.navigation_map import load_navigation_map
from carapp.core.navigation_runtime import NavigationRuntime
from carapp.core.road_network import load_road_network
from carapp.core.route_closure import closure_path, loop_signals, preview_closure
from carapp.core.route_turns import turn_profile
from carapp.core.traffic_checkpoint import TrafficCheckpointPolicy, checkpoints_for_nodes


def ring(n=200):
    return tuple((2*math.sin(a), 2-2*math.cos(a), a)
                 for a in (math.tau*i/n for i in range(n+1)))


class LoopGeometryTests(unittest.TestCase):
    def test_approach_starts_even_when_bend_not_yet_in_window(self):
        path = ring()
        loop = LoopRoute(path, 'S'*56 + 'A'*44 + 'R'*10 + 'S'*90, 2)
        r = NavigationRuntime.__new__(NavigationRuntime)
        r._loop = loop
        r._set_window(loop.prepare())
        self.assertNotIn('R', loop.window.profile)
        bends = r._route_bends
        self.assertAlmostEqual(bends.speed_preview(bends.stations[60])[1], 40 / 44)

    def test_refill_partway_along_approach_crossing_lap_boundary(self):
        path = ring()
        profile = 'L'*20 + 'S'*160 + 'A'*20
        loop = LoopRoute(path, profile, 2)
        for p in path[:191]:
            loop.advance(p)
        r = NavigationRuntime.__new__(NavigationRuntime)
        r._loop = loop
        r._set_window(loop.prepare())
        self.assertAlmostEqual(r._route_bends.speed_preview(0.)[1], .5)
        for p in path[191:] + path[:191]:
            loop.advance(p)
        r._set_window(loop.prepare())
        self.assertTrue(loop.window.final)
        self.assertEqual(r._route_bends.speed_preview(0.), (None, None))

    def test_connector_is_not_repeated_and_profile_spans_the_gate(self):
        path = ring()
        loop = LoopRoute(((-.05, 0., 0.),) + path, '?L' + 'S'*198 + 'R', 0, 1)
        loop.window = loop.prepare(((-.05, 0., 0.),))
        self.assertTrue(loop.window.profile.startswith('?L'))
        for i in range(20):
            for pose in path:
                loop.advance(pose)
                if loop.needs_refill:
                    loop.window = loop.prepare()
                    self.assertNotIn('?', loop.window.profile)
                    self.assertEqual(len(loop.window.profile), len(loop.window.path)-1)
                    if 'R' in loop.window.profile[:-1]:
                        self.assertIn('RL', loop.window.profile)
            self.assertEqual(loop.completed, i+1)
            self.assertFalse(loop.window.final)

    def test_finite_final_only_and_invalid_templates(self):
        path = ring()
        for laps in (True, -1, 1.1, 10000, None):
            with self.assertRaises(ValueError):
                LoopRoute(path, None, laps)
        with self.assertRaisesRegex(ValueError, "未闭合"):
            LoopRoute(path[:-1], None, 1)
        with self.assertRaisesRegex(ValueError, "方向"):
            LoopRoute(path[:-1]+((0., 0., math.pi),), None, 1)
        loop = LoopRoute(path, None, 2)
        loop.window = loop.prepare()
        with self.assertRaises(ValueError):
            loop.finish(path[0])
        for p in path[:3] * 5:
            loop.advance(p)
        self.assertEqual(loop.completed, 0)
        for p in path + path[:-1]:
            loop.advance(p)
            if loop.needs_refill:
                loop.window = loop.prepare()
        self.assertTrue(loop.window.final)
        self.assertEqual(loop.completed, 1)
        loop.finish(path[-1])
        self.assertEqual(loop.snapshot()["progress"], 1.)
        self.assertEqual(loop.completed, 2)


class ActualNetworkTests(unittest.TestCase):
    def test_repeated_intersection_rotation_and_red_lights(self):
        folder = Path(__file__).resolve().parents[1] / "savedMap/sandbox_track_20261102"
        net = load_road_network(folder / "road_network.yaml")
        grid = load_navigation_map(folder / "map.yaml").grid
        ids = (224,260,51,36,225,101,102,65,69,85,300,280,269,270,247,246,96,147,
               283,282,274,162,167,242,155,220,222,279,278,296,295,175,281,230,234)
        c = preview_closure(net, ids, [net.node(i).pose[:2] for i in ids])
        self.assertEqual(c.changes, ())
        self.assertEqual(c.labels[:len(ids)], ids)
        self.assertNotIn(147, c.gates)
        self.assertEqual(c.preferred_gate(net), 101)
        labels = c.rotate(101)
        points = tuple(net.node(i).pose[:2] for i in labels)
        path = closure_path(net, labels, grid, .05)
        loop = LoopRoute(path, turn_profile(net, labels, points, path), 2)
        self.assertAlmostEqual(loop.length, 27.65, places=2)
        policy = TrafficCheckpointPolicy()
        policy.start(checkpoints_for_nodes(net, labels[:-1]))
        policy.cycle(*loop_signals(net, labels, points, path, loop))
        seen = []
        signal = dict(available=True, age=0., clear=True, green=True, axis="h")
        for t, p in enumerate(path*2):
            loop.advance(p)
            policy.sync_distance(loop.distance)
            v = policy.update(p, signal, t * .3)
            if v["observing"] and (not seen or seen[-1] != v["checkpoint_node"]):
                seen.append(v["checkpoint_node"])
        self.assertEqual(seen, [300, 282, 296, 281, 224] * 2)
        self.assertEqual(loop.completed, 2)
        self.assertFalse(policy.active)


class RefillTests(unittest.TestCase):
    def setUp(self):
        modules = {'nav2_msgs.action': NS(NavigateToPose=NS(Goal=NS), FollowPath=NS(Goal=NS)),
                   'nav_msgs.msg': NS(Path=NS)}
        ros = patch.dict('sys.modules', modules)
        ros.start()
        self.addCleanup(ros.stop)
        clock = patch('time.monotonic', return_value=20.)
        clock.start()
        self.addCleanup(clock.stop)
        self.path = ring()
        self.pose = self.path[0]
        self.r = r = NavigationRuntime.__new__(NavigationRuntime)
        r._ready = lambda: True
        r._pose = lambda: self.pose
        r._stamped = lambda *p: NS(header=NS(), pose=p)
        r._zero = Mock()
        r._reply = Mock()
        r._traffic_paused = r.quitting = r.last_sent = False
        r.revoked_epoch = 1
        r.lease = dict(epoch=2, allow=True, expires=30.)
        r._joint_base_grid = dict(width=60, height=60, resolution=.1,
                                   origin=(-3., -1., 0.), data=[0]*3600)
        self.old, self.new = Mock(accepted=True), Mock(accepted=True)
        self.old.get_result_async.return_value = self.result = Future()
        self.new.get_result_async.return_value = Future()
        ack = Future()
        ack.set_result(self.old)
        self.accept = Future()
        r.follower = Mock()
        r.follower.send_goal_async.side_effect = [ack, self.accept]
        r._check_road = lambda req, path: r._navigate(req, path[-1], path)
        r._loop_request(dict(epoch=2,turn_profile=None),
                        dict(points=self.path, loop_start=0, laps=0))
        r.command = (.2, 0., .01)
        self.ramp = r._speed_ramp
        for p in self.path[:70]:
            self.pose = p
            r._step_loop(20.)
            if r._refill:
                break
        self.assertIsNotNone(r._refill)

    def test_preempt_before_ack(self):
        self.result.set_result(NS(status=6))
        self.accept.set_result(self.new)
        self.assertIs(self.r.goal_handle, self.new)
        self.assertIs(self.r._speed_ramp, self.ramp)
        self.assertEqual(self.r.command, (.2, 0., .01))
        self.assertEqual(self.r.goal_state, 'navigating')
        self.r._zero.assert_not_called()

    def test_late_old_callback_and_premature_success(self):
        self.accept.set_result(self.new)
        self.result.set_result(NS(status=5))
        self.assertIs(self.r.goal_handle, self.new)
        self.r._zero.assert_not_called()
        self.new.get_result_async.return_value.set_result(NS(status=4))
        self.assertEqual(self.r.goal_state, "error")
        self.assertIsNone(self.r._loop)

    def test_stop_prevents_late_ack_from_restarting(self):
        self.r._revoke("stop")
        self.accept.set_result(self.new)
        self.new.cancel_goal_async.assert_called_once()
        self.assertIsNone(self.r._loop)
        self.assertIsNone(self.r.command)

    def test_timeout_or_loss_of_lease(self):
        self.r._step_loop(22.)
        self.assertIsNone(self.r._loop)
        self.assertEqual(self.r.revoked_epoch, 2)
        self.assertIn("超时", self.r.detail)
        self.assertFalse(self.r._navigation_accept_pending)
        self.r._navigation_accept_pending = True
        self.accept.set_result(self.new)
        self.new.cancel_goal_async.assert_called_once()
        self.assertTrue(self.r._navigation_accept_pending)

    def test_lease_revoked_between_old_result_and_ack(self):
        self.result.set_result(NS(status=6))
        self.r.lease.update(allow=False)
        self.accept.set_result(self.new)
        self.new.cancel_goal_async.assert_called_once()
        self.assertIsNone(self.r.goal_handle)
        self.assertIsNone(self.r._loop)
        self.assertIsNone(self.r.command)
        self.assertEqual(self.r.revoked_epoch, 2)
