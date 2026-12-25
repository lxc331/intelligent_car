"""Offline owner-loop tests: real handoff callbacks, fake ROS publishers/actions."""
from concurrent.futures import Future
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.joint_runtime import front_range
from carapp.core.joint_curve import advance_route, curve_point, remaining_path
from carapp.core.navigation_remote import NavigationRemote, NavigationRemoteError
from carapp.core.navigation_runtime import NavigationRuntime


def twist(v=0., w=0.):
    return NS(linear=NS(x=v, y=0.), angular=NS(z=w))


def action():
    result = Future()
    handle = NS(accepted=True, get_result_async=lambda: result, cancel_goal_async=Mock())
    return handle, result


class MovingHandoffTests(unittest.TestCase):
    def setUp(self):
        modules = {'geometry_msgs.msg': NS(Twist=twist),
                   'nav2_msgs.action': NS(NavigateToPose=NS(Goal=NS), FollowPath=NS(Goal=NS)),
                   'nav_msgs.msg': NS(Path=NS), 'nav2_msgs.srv': NS(GetCostmap=NS(Request=NS))}
        ros = patch.dict('sys.modules', modules)
        ros.start()
        self.addCleanup(ros.stop)
        self.now = 10.
        clock = patch('time.monotonic', side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.pose = (0., 0., 0.)
        self.path = tuple((i/20., 0., 0.) for i in range(61))
        self.out = []
        self.old, self.old_result = action()
        self.new, self.new_result = action()
        self.accept = Future()
        accepted = Future()
        accepted.set_result(self.old)
        self.grid = [0] * 16000
        self.grid[40 * 200 + 62] = 254  # actual cone near x=.57, y=0
        origin = NS(position=NS(x=-1., y=-1.), orientation=NS(x=0., y=0., z=0., w=1.))
        meta = NS(size_x=200, size_y=80, resolution=.025, origin=origin)
        cost = NS(header=NS(frame_id='map'), metadata=meta, data=self.grid)
        def costmap(_request):
            future = Future()
            future.set_result(NS(map=cost))
            return future
        r = self.r = NavigationRuntime.__new__(NavigationRuntime)
        r.speed, r.revoked_epoch = .15, 3
        r.lease = dict(epoch=4, allow=True, expires=40., joint_cone={'until':11.5})
        r._traffic_paused = r.quitting = r.last_sent = False
        r._pose = lambda: self.pose
        r._ready = lambda: True
        r._stamped = lambda *p: NS(header=NS(), pose=p)
        r._reply = Mock()
        r.path_footprint = (.25, .15, .115)
        r.costmap_client = NS(service_is_ready=lambda: True, call_async=costmap)
        r.follower = NS(server_is_ready=lambda: True, send_goal_async=Mock(side_effect=[accepted, self.accept]))
        r.base = NS(publish=lambda m: self.out.append((m.linear.x, m.linear.y, m.angular.z)))
        r._navigate(dict(epoch=4), self.path[-1], self.path)

    def scan(self, now, distance):
        self.now = now
        ranges = [math.inf] * 361
        ranges[180] = distance
        ranges[200] = .20
        scan = NS(header=NS(frame_id='lidar_frame', stamp=NS(sec=int(now), nanosec=int(now*1e9)%10**9)),
                  angle_min=-math.pi, angle_increment=math.pi/180., ranges=ranges,
                  range_min=.03, range_max=8.)
        self.r._scan(scan)
        self.r._step_joint_avoid(now)
        return scan

    def begin(self):
        self.scan(10., .75)
        self.scan(10.1, .66)
        self.scan(10.2, .57)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.old_result.set_result(NS(status=5))

    def exit_curve(self):
        for i in range(1, 123):
            self.pose = curve_point((0., 0., 0.), i/100.)
            self.scan(10.2 + .105*i, 1.)
        self.assertEqual(self.r.goal_state, 'joint_resuming', self.r.detail)

    def test_live_radar_takeover_and_fresh_follow_path_never_emit_zero(self):
        r = self.r
        for now, distance, speed in ((10., .75, .15), (10.1, .66, .125)):
            self.scan(now, distance)
            r._velocity(twist(.15))
            r._drive()
            self.assertAlmostEqual(self.out[-1][0], speed)
        self.scan(10.2, .57)
        self.old.cancel_goal_async.assert_called_once()
        self.assertEqual(r.goal_state, 'joint_avoid', r.detail)
        self.assertAlmostEqual(self.out[-1][0], .10)
        self.assertGreater(self.out[-1][2], .45)
        r._velocity(twist())
        r._drive()
        self.old_result.set_result(NS(status=5))
        self.exit_curve()
        self.assertEqual(r._resume_path[0], self.pose)
        self.assertEqual(r._resume_path[-1], self.path[-1])
        self.assertTrue(all(p[0] >= 1.22 for p in r._resume_path))
        r._velocity(twist(.15))  # stale command, before acceptance
        self.scan(self.now + .05, 2.)
        self.assertEqual(r.goal_state, 'joint_resuming')
        self.accept.set_result(self.new)
        for v in (0., .02, .04, .06, .10, .15):
            self.now += .1
            self.pose = (self.pose[0] + .01, 0., 0.)
            r._velocity(twist(v))
            r._step_joint_avoid(self.now)
            r._drive()
        self.assertEqual(r.goal_state, 'navigating', r.detail)
        self.assertTrue(r._joint_view['done'])
        self.assertTrue(all(v > 0. and y == 0. for v, y, _ in self.out))
        self.assertAlmostEqual(self.out[-1][0], .12)
        self.now += .2
        r._velocity(twist(.15))
        r._drive()
        self.assertAlmostEqual(self.out[-1][0], .15)
        self.assertEqual(r.goal_epoch, 4)

    def test_missing_vision_repeated_scan_and_lost_radar_do_not_trigger(self):
        r = self.r
        r.lease['joint_cone'] = None
        self.scan(10., .57)
        self.scan(10.3, .57)
        self.assertIsNone(r._joint_limit)
        r.lease['joint_cone'] = dict(until=11.5)
        scan = self.scan(10.4, .57)
        self.assertAlmostEqual(front_range(scan), .57)
        self.now = 10.7
        r._scan(scan)
        r._step_joint_avoid(self.now)
        self.assertIsNone(r._joint)
        self.scan(10.8, math.inf)
        self.scan(10.9, .57)
        self.assertIsNone(r._joint)
        self.scan(11.6, .57)
        self.assertIsNone(r._joint)
        self.old.cancel_goal_async.assert_not_called()

    def test_blocked_left_sweep_stops_instead_of_switching_sides(self):
        self.grid[48 * 200 + 64] = 254
        self.scan(10., .7)
        self.scan(10.3, .57)
        self.assertIn('道路边界', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])
        self.assertEqual(self.r.revoked_epoch, 4)

    def test_traffic_speed_hold_localization_and_revocation_override_curve(self):
        self.begin()
        r = self.r
        r.lease.update(traffic_enabled=True, traffic_speed_limit=.05)
        self.scan(10.3, .56)
        self.assertAlmostEqual(self.out[-1][0], .05)
        self.assertAlmostEqual(self.out[-1][2], .05 * 8 * .21 / .61**2)
        r.lease['paused'] = True
        self.scan(10.4, .55)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        r.lease['paused'] = False
        self.pose = None
        self.scan(10.5, .55)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        self.pose = (0., 0., 0.)
        self.scan(10.6, .55)
        self.assertGreater(self.out[-1][0], 0.)
        r.lease['allow'] = False
        self.scan(10.7, .55)
        self.assertIsNone(r._joint)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        self.assertEqual(r.goal_state, 'canceled')

    def test_next_cone_needs_new_confirmation_after_cooldown(self):
        self.begin()
        self.exit_curve()
        self.accept.set_result(self.new)
        self.now += .1
        self.r._velocity(twist(.1))
        self.r._step_joint_avoid(self.now)
        resumed = self.now
        self.r.lease['joint_cone'] = dict(until=resumed + 4.)
        self.scan(resumed + .1, .57)
        self.scan(resumed + .4, .57)
        self.assertIsNone(self.r._joint)
        self.scan(resumed + 3.1, .75)
        self.assertIsNone(self.r._joint)
        self.scan(resumed + 3.4, .57)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.new.cancel_goal_async.assert_called_once()

    def test_reconnect_from_actual_pose_does_not_jump_to_later_lap(self):
        pose = (1.224, .005, -.015)
        loop = self.path + tuple(reversed(self.path)) + self.path
        remaining = remaining_path(loop, self.path[0], pose)
        self.assertEqual(remaining[0], pose)
        self.assertGreater(remaining[1][0], pose[0])
        self.assertLess(remaining[1][1], pose[1])
        self.assertEqual(remaining[-2 * len(self.path):], loop[-2 * len(self.path):])
        cursor = 0
        for point in loop:
            cursor = advance_route(loop, cursor, point)
        self.assertEqual(cursor, len(loop) - 1)

    def test_more_conservative_cost_threshold_is_not_relaxed(self):
        self.r._joint_pass_cost = 253
        self.grid[48 * 200 + 64] = 253
        self.scan(10., .75)
        self.scan(10.25, .57)
        self.assertIn('道路边界', self.r.detail)
        self.assertEqual(self.out[-1], (0., 0., 0.))

    def test_expired_control_lease_and_stale_map_block_motion(self):
        self.begin()
        self.r.lease['expires'] = 10.25
        self.scan(10.3, .5)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        self.r.lease['expires'] = 13.
        self.r.costmap_client.service_is_ready = lambda: False
        self.scan(11.4, .5)
        self.assertEqual(self.r.goal_state, 'canceled')
        self.assertIn('地图', self.r.detail)

    def test_delayed_accept_after_handoff_timeout_cannot_resume_motion(self):
        self.begin()
        self.exit_curve()
        self.scan(self.now + 1.26, 1.)
        self.assertIn('接管超时', self.r.detail)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        self.accept.set_result(self.new)
        self.new.cancel_goal_async.assert_called_once()
        self.assertIsNone(self.r._joint)
        self.assertNotEqual(self.r.goal_state, 'navigating')

    def test_no_forward_continuation_refuses_to_begin(self):
        self.r._resume_path = self.path[:24]
        self.scan(10., .7)
        self.scan(10.3, .57)
        self.assertIn('剩余路线', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])

    def test_new_obstacle_during_detour_revokes_instead_of_coasting(self):
        self.begin()
        self.grid[40 * 200 + 47] = 255
        self.scan(10.6, .5)
        self.assertEqual(self.r.goal_state, 'canceled')
        self.assertEqual(self.out[-1], (0., 0., 0.))

    def test_hint_clock_conversion_is_bound_to_existing_grant(self):
        cone = dict(until=11.4)
        remote = NavigationRemote('unused.invalid', 'test', motion_interlock=lambda: dict(joint_cone=cone))
        remote._clock_offset = 17.
        remote._lease_exists = True
        self.assertNotIn('joint_cone', remote._intent())
        remote._motion_allowed = True
        self.assertAlmostEqual(remote._intent()['joint_cone']['until'], 28.4)
        ticket = remote.capture_intent()
        remote._disallow()
        with self.assertRaises(NavigationRemoteError):
            remote.joint_avoid(intent_epoch=ticket)
        self.assertFalse(remote._motion_allowed)
