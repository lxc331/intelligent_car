"""Offline owner-loop tests: real handoff callbacks, fake ROS publishers/actions."""
from concurrent.futures import Future
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.joint_runtime import front_range, joint_base_grid
from carapp.core.joint_curve import (DEFAULT_CENTRE, LATE_LENGTH, LENGTH, advance_route,
                                     curve_path, entry_minimum, quartic, remaining_path)
from carapp.core.navigation_remote import NavigationRemote, NavigationRemoteError
from carapp.core.navigation_runtime import NavigationRuntime
from carapp.core.road_tracking import RoadTracking, TRACK_ANGLE
from carapp.core.route_speed import RouteBends


def twist(v=0., w=0.):
    return NS(linear=NS(x=v, y=0.), angular=NS(z=w))


def action():
    result = Future()
    handle = NS(accepted=True, get_result_async=lambda: result, cancel_goal_async=Mock())
    return handle, result


class JointBaseMapTests(unittest.TestCase):
    metadata = dict(image='map.pgm', resolution=.05, origin=[-1., -2., 0.])

    def test_normalized_pgm_and_between_sample_check_match_desktop(self):
        pgm = b'P5\n3 2\n255\n\xfe\xcd\xfe\xfe\x00\xfe'
        r = NavigationRuntime.__new__(NavigationRuntime)
        grid = r._joint_base_grid = joint_base_grid(self.metadata, pgm)
        self.assertEqual(list(grid['data']), [0, 100, 0, 0, -1, 0])
        r._reset_joint()
        r._clear_joint_path(((-1.02, -1.93, 0.), (-.82, -1.93, 0.)))
        with self.assertRaisesRegex(ValueError, '中心线穿过底图障碍物'):
            r._clear_joint_path(((-.98, -1.98, 0.), (-.88, -1.98, 0.)))

    def test_corrupt_raster_and_keepout_are_not_base_maps(self):
        for pgm in (b'P5\n2 1\n255\n\xfe', b'P5\n1 1\n255\n\x01'):
            with self.assertRaises(ValueError):
                joint_base_grid(self.metadata, pgm)
        with self.assertRaises(ValueError):
            joint_base_grid(dict(self.metadata, image='keepout.pgm'), b'P5\n1 1\n255\n\xfe')


class MovingHandoffTests(unittest.TestCase):
    def setUp(self):
        modules = {'geometry_msgs.msg': NS(Twist=twist),
                   'nav2_msgs.action': NS(NavigateToPose=NS(Goal=NS), FollowPath=NS(Goal=NS)),
                   'nav_msgs.msg': NS(Path=NS)}
        ros = patch.dict('sys.modules', modules)
        ros.start()
        self.addCleanup(ros.stop)
        self.now = 10.
        clock = patch('time.monotonic', side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.pose = (0., 0., 0.)
        self.path = tuple((i/20., 0., 0.) for i in range(81))
        self.out = []
        self.old, self.old_result = action()
        self.new, self.new_result = action()
        self.accept = Future()
        accepted = Future()
        accepted.set_result(self.old)
        self.grid = [0] * 16000
        r = self.r = NavigationRuntime.__new__(NavigationRuntime)
        r._joint_centre = DEFAULT_CENTRE
        r.speed, r.revoked_epoch = .15, 3
        r.lease = dict(epoch=4, allow=True, expires=40., joint_cone={'until':11.5})
        r._traffic_paused = r.quitting = r.last_sent = False
        r._pose = lambda: self.pose
        r._ready = lambda: True
        r._stamped = lambda *p: NS(header=NS(), pose=p)
        r._reply = Mock()
        r._joint_base_grid = dict(width=200, height=80, resolution=.025,
                                  origin=(-1., -1., 0.), data=self.grid)
        r.costmap_client = Mock()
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

    def begin(self, distance=.57):
        self.scan(10., .75)
        self.scan(10.1, .66)
        self.scan(10.2, distance)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.old_result.set_result(NS(status=5))

    def exit_curve(self):
        for i, point in enumerate(curve_path((0., 0., 0.), self.r._joint_centre)[1:], 1):
            self.pose = point
            self.scan(10.2 + .105*i, 1.)
        self.assertEqual(self.r.goal_state, 'joint_resuming', self.r.detail)

    def test_detour_across_lap_gate_keeps_template_and_counts_once(self):
        self._detour_across_lap_gate(.57, late=False)

    def test_late_detour_across_lap_gate_keeps_template_and_counts_once(self):
        self._detour_across_lap_gate(.51, late=True)

    def _detour_across_lap_gate(self, distance, *, late):
        from carapp.core.loop_route import LoopRoute
        from carapp.core.navigation_path import interpolate
        path = interpolate(((.55,0.,0.), (4.,0.,0.), (4.,2.,0.), (-1.,2.,0.),
                            (-1.,0.,0.), (.55,0.,0.)), step=.05)
        r = self.r
        loop = r._loop = LoopRoute(path, None, 0)
        for p in path:
            loop.advance(p)
            if p[1] == 0. and p[0] <= 0. and abs(p[0]) < .051:
                break
        loop.advance(self.pose)
        r._set_window(loop.prepare())
        self.begin(distance)
        for i, p in enumerate(curve_path(self.pose, r._joint_centre, late=late)[1:], 1):
            self.pose = p
            r._step_loop(10.2 + .105*i)
            self.scan(10.2 + .105*i, 1.)
        self.assertEqual(r.goal_state, "joint_resuming", r.detail)
        self.accept.set_result(self.new)
        self.now += .1
        r._velocity(twist(.12))
        r._step_joint_avoid(self.now)
        self.assertEqual(r.goal_state, "navigating", r.detail)
        self.assertIs(r._loop, loop)
        self.assertEqual(loop.completed, 1)
        self.assertTrue(all(v > 0. for v, _, _ in self.out))

    def test_live_radar_takeover_and_fresh_follow_path_never_emit_zero(self):
        r = self.r
        r._road_tracking = RoadTracking()
        for now, distance, speed in ((10., .90, .15), (10.1, .735, math.sqrt((.15**2 + .12**2)/2))):
            self.scan(now, distance)
            r._velocity(twist(.15))
            r._drive()
            self.assertAlmostEqual(self.out[-1][0], speed)
        self.scan(10.2, .57)
        self.old.cancel_goal_async.assert_called_once()
        self.assertEqual(r.goal_state, 'joint_avoid', r.detail)
        self.assertAlmostEqual(self.out[-1][0], .12)
        self.assertAlmostEqual(self.out[-1][2], .12 * quartic(.003)[2])
        r._velocity(twist())
        r._drive()
        self.old_result.set_result(NS(status=5))
        self.exit_curve()
        self.assertEqual(r._road_tracking.threshold, TRACK_ANGLE)
        self.assertEqual(r._resume_path[0], self.pose)
        self.assertEqual(r._resume_path[-1], self.path[-1])
        self.assertTrue(all(p[0] >= LENGTH for p in r._resume_path))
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
        self.assertAlmostEqual(self.out[-1][0], .14)
        self.now += .2
        r._velocity(twist(.15))
        r._drive()
        self.assertAlmostEqual(self.out[-1][0], .15)
        self.assertEqual(r.goal_epoch, 4)

    def test_fast_approach_accepts_above_old_limit_and_keeps_curve_speed(self):
        r = self.r
        r.lease.update(traffic_enabled=True, navigation_speed=.35, traffic_speed_limit=.35)
        r._sync_navigation_speed(self.now)
        self.assertEqual(r.speed, .35)
        for now, distance, expected in ((10., .90, .35),
                                        (10.3, .75, math.sqrt(.12**2 + (.35**2 - .12**2) * .18 / .33)),
                                        (10.6, .66, math.sqrt(.12**2 + (.35**2 - .12**2) * .09 / .33))):
            self.scan(now, distance)
            r._velocity(twist(.35))
            r._drive()
            self.assertAlmostEqual(self.out[-1][0], expected)
        r.lease['traffic_speed_limit'] = .225  # slow heartbeat, fresh local scan
        self.scan(10.9, .57)
        self.assertEqual(r.goal_state, 'joint_avoid', r.detail)
        self.assertAlmostEqual(self.out[-1][0], .12)
        r.lease['traffic_speed_limit'] = .05
        self.assertEqual(r._joint_speed(), .05)
        r.lease['traffic_speed_limit'] = .351
        with self.assertRaises(ValueError):
            r._joint_speed()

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

    def test_occupied_center_of_left_curve_stops_instead_of_switching_sides(self):
        self.grid[49 * 200 + 64] = 100
        self.scan(10., .7)
        self.scan(10.3, .57)
        self.assertIn('中心线穿过底图障碍物', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])
        self.assertEqual(self.r.revoked_epoch, 4)

    def test_traffic_speed_hold_localization_and_revocation_override_curve(self):
        self.begin()
        r = self.r
        r.lease.update(traffic_enabled=True, traffic_speed_limit=.05)
        self.scan(10.3, .56)
        self.assertAlmostEqual(self.out[-1][0], .05)
        self.assertAlmostEqual(self.out[-1][2], .05 * quartic(.00125)[2])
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

    def test_resume_on_second_lap_skips_passed_bend_and_retains_next(self):
        r = self.r
        lap = ((0., 0., 0.), (.1, 0., 0.), (.1, .1, 0.), (0., .1, 0.))
        path = lap + self.path[:4]
        r._resume_path = path
        r._route_bends = RouteBends(path, 'LLLLSRR')
        r._joint_route_index = len(lap)
        r.goal_handle = None
        r._traffic_paused = True
        r._check_road = Mock()
        self.pose = (.012, 0., 0.)
        r._resume_motion(self.now)
        request, remaining = r._check_road.call_args.args
        self.assertEqual(remaining, [self.pose] + list(self.path[1:4]))
        self.assertEqual(request['turn_profile'], 'SRR')

    def test_classified_bend_obeys_checkpoint_slower_cruise_and_zero(self):
        r = self.r
        r._route_bends = RouteBends(self.path, 'R' * (len(self.path)-1))
        r.lease.update(traffic_enabled=True, traffic_speed_limit=.08)
        for cruise, limit, command, expected in ((.25, .08, .25, .08),
                                                (.25, None, .25, .09),
                                                (.25, None, .25, .10),
                                                (.06, None, .25, .06),
                                                (.25, None, 0., 0.)):
            self.now += .05
            r.speed = cruise
            r.lease['traffic_speed_limit'] = limit
            r._velocity(twist(command, command / 2))
            r._drive()
            self.assertAlmostEqual(self.out[-1][0], expected)
            self.assertAlmostEqual(self.out[-1][2], expected / 2)

    def test_turn_tags_survive_the_resampled_handoff_and_skip_passed_edges(self):
        self.r._route_bends = RouteBends(self.path, 'L'*10 + 'S'*16 + 'R'*18 + 'S'*36)
        self.begin()
        self.exit_curve()
        profile = self.r._route_bends.profile
        self.assertEqual(len(profile), len(self.r._resume_path) - 1)
        self.assertNotIn('L', profile)
        self.assertAlmostEqual(self.r._resume_path[profile.index('R')][0], 1.30)
        self.assertAlmostEqual(self.r._resume_path[profile.rindex('R')+1][0], 2.20)

    def test_drive_reduces_speed_by_station_and_preserves_curvature(self):
        r = self.r
        r.speed = .2
        r._route_bends = RouteBends(self.path, 'S'*4 + 'A'*8 + 'R'*68)
        for x, expected in ((.1, .2), (.2, .2), (.3, .1875), (.4, .175),
                            (.4, .175), (.5, .1625), (.56, .155), (.6, .15)):
            self.pose = (x, 0., 0.)
            self.now += .15
            r._velocity(twist(.2, .1))
            r._drive()
            self.assertAlmostEqual(self.out[-1][0], expected)
            self.assertAlmostEqual(self.out[-1][2], expected / 2)

    def test_detour_into_approach_retains_original_edge_progress(self):
        self.r._route_bends = RouteBends(self.path, 'S'*8 + 'A'*40 + 'L'*32)
        self.begin()
        self.exit_curve()
        bends = self.r._route_bends
        self.assertTrue(bends.profile.startswith('A'))
        distance, fraction = bends.speed_preview(0.)
        # The off-axis handoff connector is slightly longer than its chord.
        tail = self.r._resume_path[:bends.profile.index('L') + 1]
        remaining = sum(math.dist(a[:2], b[:2]) for a, b in zip(tail, tail[1:]))
        self.assertAlmostEqual(distance, remaining)
        self.assertAlmostEqual(fraction, remaining / (remaining + self.pose[0] - .4))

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
        # Finish the connector before presenting another centred cone.
        for point in self.r._resume_path:
            self.pose = point
            self.r._path_deviation()
            if point[0] >= 2.:
                break
        self.r.lease['joint_cone'] = dict(until=resumed + 9.5)
        self.scan(resumed + 8.1, .75)
        self.assertIsNone(self.r._joint)
        self.scan(resumed + 8.4, .57)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.new.cancel_goal_async.assert_called_once()

    def test_small_entry_yaw_is_corrected_relative_to_lane_heading(self):
        self.pose = (.01, .001, .01)
        self.begin()
        self.assertEqual(self.r._joint.origin, (.01, 0., 0.))
        self.assertGreater(self.out[-1][0], 0.)
        self.assertLess(self.out[-1][2], .12 * quartic(.003)[2])

    def test_entry_offset_is_corrected_without_stopping_or_shifting_the_curve(self):
        self.pose = (0., .0109, 0.)
        self.begin()
        self.assertEqual(self.r._joint.origin, (0., 0., 0.))
        v, lateral, w = self.out[-1]
        self.assertAlmostEqual(v, .12)
        self.assertEqual(lateral, 0.)
        self.assertLess(w, .12 * quartic(.003)[2])
        self.exit_curve()
        self.assertTrue(all(v > 0. for v, _, _ in self.out))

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

    def test_connector_centerline_is_checked_before_takeover(self):
        self.grid[40 * 200 + 108] = 100  # x=1.70, beyond the old 23-point precheck
        self.scan(10., .75)
        self.scan(10.25, .57)
        self.assertIn('中心线穿过底图障碍物', self.r.detail)
        self.assertEqual(self.out[-1], (0., 0., 0.))

    def test_curve_and_tracker_use_the_same_installed_laser_offset(self):
        self.r._joint_centre = .068
        self.begin()
        self.assertAlmostEqual(self.out[-1][2], .12 * quartic(.003, .068)[2])
        self.assertEqual(self.r._joint_arc, curve_path(self.pose, .068))
        self.exit_curve()

    def test_cannot_force_a_short_merge_at_the_end_of_the_route(self):
        self.r._resume_path = self.path[:30]
        self.scan(10., .75)
        self.scan(10.25, .57)
        self.assertIn('剩余路线过短', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])

    def test_confirmation_at_50cm_uses_the_short_curve_until_handoff(self):
        self.scan(10., .524)
        self.scan(10.1, .512)
        self.assertIsNone(self.r._joint)
        self.scan(10.2, .50)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.assertEqual(self.r._joint_arc, curve_path(self.pose, late=True))
        self.assertAlmostEqual(self.out[-1][0], .12)
        self.assertAlmostEqual(self.out[-1][2], .12 * quartic(.003, late=True)[2])
        self.old_result.set_result(NS(status=5))
        for i, point in enumerate(self.r._joint_arc[1:], 1):
            self.pose = point
            self.scan(10.2 + .105*i, 1.)
        self.assertEqual(self.r.goal_state, 'joint_resuming', self.r.detail)
        self.assertAlmostEqual(self.r._resume_path[0][0], LATE_LENGTH)
        self.assertEqual(self.r._resume_path[-1], self.path[-1])
        self.assertTrue(all(v > 0. for v, _, _ in self.out))

    def test_53cm_keeps_original_curve(self):
        self.begin(.53)
        self.assertEqual(self.r._joint_arc, curve_path(self.pose))
        self.assertAlmostEqual(self.r._joint.length, LENGTH)

    def test_long_rear_overhang_still_observes_its_calibrated_minimum(self):
        self.r._joint_centre = .02
        self.assertGreater(entry_minimum(.02), .51)
        self.scan(10., .54)
        self.scan(10.25, .51)
        self.assertIn('触发距离', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])

    def test_late_detection_cannot_start_a_curve_too_close_to_the_cone(self):
        self.scan(10., .61)
        self.scan(10.25, .499)
        self.assertIn('触发距离', self.r.detail)
        self.assertEqual(self.r.goal_state, 'canceling')
        self.old_result.set_result(NS(status=5))
        self.assertEqual(self.r.goal_state, 'canceled')
        self.assertEqual(self.out, [(0., 0., 0.)])

    def test_measured_base_distance_does_not_advance_radar_trigger(self):
        self.scan(10., .75)
        self.scan(10.25, .58)
        self.assertIsNone(self.r._joint)
        self.old.cancel_goal_async.assert_not_called()
        self.scan(10.30, .57)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.assertAlmostEqual(self.out[-1][0], .12)

    def test_heading_error_corrects_steering_without_canceling_avoidance(self):
        self.begin()
        initial_w = self.out[-1][2]
        self.pose = (0., 0., math.radians(2.))
        self.scan(10.25, .56)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.assertGreater(self.out[-1][0], 0.)
        self.assertLess(self.out[-1][2], initial_w)

    def test_only_base_centerline_matters_during_curve_and_handoff(self):
        self.grid[49 * 200 + 64] = -1  # unknown on the curve
        self.grid[51 * 200 + 64] = 100  # inside the swept body, off centre
        self.grid[42 * 200 + 91] = 100  # beside the connector
        self.begin()
        self.exit_curve()
        self.assertEqual(self.r.costmap_client.mock_calls, [])
        self.assertTrue(all(v > 0. for v, _, _ in self.out))

    def test_expired_control_lease_still_blocks_motion_without_costmap(self):
        self.begin()
        self.r.lease['expires'] = 10.25
        self.scan(10.3, .5)
        self.assertEqual(self.out[-1], (0., 0., 0.))
        self.r.lease['expires'] = 13.
        self.scan(11.4, .5)
        self.assertEqual(self.r.goal_state, 'joint_avoid', self.r.detail)
        self.assertGreater(self.out[-1][0], 0.)

    def test_missing_base_map_does_not_skip_centerline_check(self):
        self.r._joint_base_grid = None
        self.scan(10., .75)
        self.scan(10.3, .57)
        self.assertIn('底图缺失或无效', self.r.detail)
        self.assertEqual(self.out, [(0., 0., 0.)])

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

    def test_actual_pose_on_occupied_cell_during_detour_revokes(self):
        self.grid[39 * 200 + 40] = 100
        self.begin()
        self.pose = (0., -.001, 0.)
        self.scan(10.6, .5)
        self.assertEqual(self.r.goal_state, 'canceled')
        self.assertIn('中心线穿过底图障碍物', self.r.detail)
        self.assertEqual(self.out[-1], (0., 0., 0.))

    def test_handoff_checks_actual_pose_against_base_map(self):
        self.grid[40 * 200 + 86] = 100
        self.begin()
        self.exit_curve()
        self.pose = (LENGTH + .01, .024, 0.)
        self.scan(self.now + .05, 1.)
        self.assertIn('中心线穿过底图障碍物', self.r.detail)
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
