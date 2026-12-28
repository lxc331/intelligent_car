"""Offline checks for sandbox steering, live profile changes and deployment."""
import ast
import base64
from concurrent.futures import Future
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.navigation_config import navigation_parameters
from carapp.core.navigation_remote_scripts import REMOTE_SCRIPT
from carapp.core.navigation_runtime import NavigationRuntime
from carapp.core.road_tracking import (ALIGN_ANGLE, START_ANGLE, TRACK_ANGLE,
                                       RoadTracking, curve_radius, heading_error)
from carapp.core.route_speed import RouteBends
from carapp.core.sandbox_navconfig import road_parameters
from test_navigation_remote import FakeRemote, MAP


PATH = [(0., 0., 0.), (.1, 0., 0.), (.2, 0., 0.), (.3, 0., 0.)]
DRIVE = (.10, 0., -.20)


class RoadTrackingTests(unittest.TestCase):
    def setUp(self):
        self.road = RoadTracking()
        msg = NS(Parameter=NS, ParameterValue=NS,
                 ParameterType=NS(PARAMETER_DOUBLE=3, PARAMETER_DOUBLE_ARRAY=8))
        modules = patch.dict('sys.modules', {'rcl_interfaces.msg': msg,
                             'rcl_interfaces.srv': NS(SetParameters=NS(Request=NS))})
        modules.start()
        self.addCleanup(modules.stop)

    def test_only_road_profile_runs_at_20_hz_with_speed_dependent_radius(self):
        for speed in (.02, .10, .12, .15, .20, .25, .35):
            params = navigation_parameters({}, {}, 'map.yaml', speed)
            ctrl = params['controller_server']['ros__parameters']
            smooth = params['velocity_smoother']['ros__parameters']
            self.assertEqual((ctrl['controller_frequency'], smooth['smoothing_frequency']), (15., 10.))
            road_parameters(params, '.', speed)
            follow = ctrl['FollowPath']
            self.assertEqual((ctrl['controller_frequency'], smooth['smoothing_frequency'],
                              self.road.period), (20., 20., .05))
            self.assertEqual(follow['desired_linear_vel'], speed)
            self.assertEqual(follow['lookahead_dist'], .14)
            self.assertEqual(follow['max_lookahead_dist'], .20)
            self.assertFalse(follow['use_velocity_scaled_lookahead_dist'])
            self.assertTrue(follow['use_interpolation'])
            self.assertEqual(follow['rotate_to_heading_min_angle'], START_ANGLE)
            self.assertAlmostEqual(follow['regulated_linear_scaling_min_radius'], max(.20, speed/.45))
            self.assertEqual(smooth['max_velocity'], [speed, 0., .45])
            self.assertEqual(smooth['min_velocity'], [0., 0., -.45])

    def test_local_carrot_interpolates_and_does_not_jump_to_later_lap(self):
        path = [(0.,0.,2.), (.1,0.,0.), (.1,.1,0.), (0.,0.,0.), (-.15,0.,0.)]
        self.assertAlmostEqual(heading_error(path, 0, (0.,0.,0.)), math.acos(.1/.14))
        self.assertAlmostEqual(heading_error(path, 3, (0.,0.,-math.pi+.02)), -.02)
        self.assertIsNone(heading_error(PATH, 3, (.32,0.,0.)))

    def test_forty_five_degree_start_and_hysteresis_in_both_directions(self):
        self.assertAlmostEqual(START_ANGLE, math.radians(45.))
        self.assertEqual(START_ANGLE, TRACK_ANGLE)
        for side in (-1, 1):
            self.road.begin()
            for degrees, moving in ((45.01, False), (45., True), (44.9, True),
                                    (45.01, False), (44., False), (9., False), (8., True)):
                command = self.road.filter_command(PATH, 0, (0.,0.,side*math.radians(degrees)), DRIVE)
                self.assertEqual(self.road.tracking, moving)
                self.assertEqual(command[0] > 0., moving)
                self.assertLessEqual(command[0], DRIVE[0])
                self.assertEqual(command[2], DRIVE[2])

    def test_moving_handoff_is_not_a_standing_start_and_zero_is_preserved(self):
        self.road.begin(moving=True)
        self.assertEqual(self.road.filter_command(PATH, 0, (0.,0.,.31), DRIVE), DRIVE)
        zero = (0., 0., 0.)
        self.assertEqual(self.road.filter_command(PATH, 0, (0.,0.,.20), zero), zero)
        self.assertEqual(self.road.filter_command(PATH, 0, None, DRIVE), zero)
        self.road.begin()
        self.assertEqual(self.road.filter_command(PATH, 0, (0.,0.,.31), DRIVE), DRIVE)
        self.assertEqual(self.road.filter_command(PATH, 3, (.32,0.,0.), (0.,0.,.2)), (0.,0.,.2))

    def test_correction_limits_only_forward_and_recovers_without_a_jump(self):
        for sign in (1, -1):
            road = self.road
            road.begin(moving=True)
            cmd = (.15, 0., sign * .42)
            limits = []
            for i, degrees in enumerate((11., 20., 30., 35., 40., 45.)):
                pose = (0., 0., -sign * math.radians(degrees))
                v, y, w = road.filter_command(PATH, 0, pose, cmd, now=i*.05)
                self.assertAlmostEqual(v, min(.15, .45 * .14 / (2 * math.sin(math.radians(degrees)))))
                self.assertEqual((y, w), cmd[1:])
                limits.append(v)
            self.assertEqual(limits, sorted(limits, reverse=True))
            self.assertAlmostEqual(road.filter_command(PATH, 0, PATH[0], cmd, now=.30)[0], v+.01)
            self.assertEqual(road.filter_command(PATH, 0, pose, (0., 0., 0.)), (0., 0., 0.))
            self.assertEqual(road.filter_command(PATH, 0, pose, (0., 0., .2)), (0., 0., .2))
            self.assertEqual(road.filter_command(PATH, 0, pose, (.02, 0., .2)), (.02, 0., .2))
            road.begin()
            self.assertEqual(road.filter_command(PATH, 0, PATH[0], cmd), cmd)

    def test_old_parameter_reply_cannot_release_new_goal_or_flood_service(self):
        client = Mock()
        first, second = Future(), Future()
        client.call_async.side_effect = [first, second]
        self.road.observe(.04)
        self.road.observe(.8)
        self.road.sync(client, 1.)
        self.road.begin()
        self.road.sync(client, 1.1)
        self.assertEqual(client.call_async.call_count, 1)
        first.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 1.2)
        self.assertEqual(self.road.filter_command(PATH, 0, (0.,0.,.79), DRIVE)[0], 0.)
        second.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 1.3)
        self.road.sync(client, 2.)
        params = [call.args[0].parameters[0] for call in client.call_async.call_args_list]
        self.assertEqual([p.value.double_value for p in params], [ALIGN_ANGLE, START_ANGLE])
        self.assertTrue(all(p.name == 'FollowPath.rotate_to_heading_min_angle' for p in params))

    def test_293_left_entry_with_outward_drift_keeps_turning_and_moving(self):
        from carapp.core.navigation_map import load_navigation_map
        from carapp.core.road_network import load_road_network
        from carapp.core.route_closure import closure_path
        folder = Path(__file__).resolve().parents[1] / 'savedMap/sandbox_track_20261102'
        graph = load_road_network(folder / 'road_network.yaml')
        path = closure_path(graph, (227, 276, 275, 207, 213, 293, 94, 1),
                            load_navigation_map(folder / 'map.yaml').grid, .05)
        node = graph.node(293).pose[:2]
        index = min(range(len(path)), key=lambda i: math.dist(path[i][:2], node))
        x, y, yaw = path[index]
        cmd = (.15, 0., .42)
        self.road.begin(moving=True)
        self.assertEqual(self.road.filter_command(path, index, path[index], cmd), cmd)
        pose = (x + .04*math.sin(yaw), y - .04*math.cos(yaw), yaw - math.radians(5))
        result = self.road.filter_command(path, index, pose, cmd)
        self.assertAlmostEqual(math.degrees(self.road.error), 31.6, delta=.25)
        self.assertAlmostEqual(result[0], .060, delta=.002)
        self.assertEqual(result[2], cmd[2])

    def test_timeout_and_rejection_retry_without_assuming_success(self):
        client = Mock()
        delayed, rejected, current = Future(), Future(), Future()
        client.call_async.side_effect = [delayed, rejected, current]
        self.road.observe(0.)
        self.road.observe(.8)
        self.road.sync(client, 1.)
        self.road.sync(client, 3.1)
        self.assertIsNone(self.road.applied)
        self.road.begin()
        self.road.sync(client, 3.7)
        rejected.set_result(NS(results=[NS(successful=False)]))
        self.road.sync(client, 3.8)
        self.road.sync(client, 4.4)
        delayed.set_result(NS(results=[NS(successful=True)]))
        current.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 4.5)
        self.assertEqual(self.road.applied, START_ANGLE)
        self.assertEqual(client.call_async.call_count, 3)

    def test_preview_acknowledgements_ramp_and_do_not_repeat_at_cruise(self):
        client = Mock()

        def accept(request):
            reply = Future()
            reply.set_result(NS(results=[NS(successful=True)]))
            return reply

        client.call_async.side_effect = accept
        self.road.target = .20
        for i in range(20):
            self.road.sync(client, i / 20.)
            if not i:
                self.assertEqual(self.road.lookahead, .14)
        self.assertEqual(self.road.lookahead, .20)
        self.road.target = .14
        for i in range(20, 40):
            self.road.sync(client, i / 20.)
        self.assertEqual(self.road.lookahead, .14)
        params = [call.args[0].parameters[0] for call in client.call_async.call_args_list]
        self.assertTrue(all(p.name == 'FollowPath.lookahead_dist' for p in params))
        self.assertEqual([p.value.double_value for p in params],
                         [.15, .16, .17, .18, .19, .20, .19, .18, .17, .16, .15, .14])

    def test_preview_shortens_in_time_even_with_a_slow_parameter_service(self):
        path = [(i / 20., 0., 0.) for i in range(51)]
        bends = RouteBends(path, 'S'*30 + 'L'*20)
        self.road.begin(moving=True)
        waiting, history = [], []
        client = Mock()

        def delayed(request):
            future = Future()
            waiting.append((tick + 6, future))  # 300 ms for one reply
            return future

        client.call_async.side_effect = delayed
        for tick in range(110):
            if waiting and waiting[0][0] <= tick:
                waiting.pop(0)[1].set_result(NS(results=[NS(successful=True)]))
            now = tick / 20.
            x = .35 * now
            self.road.sync(client, now)
            self.road.steer(bends, round(x*20), (x, 0., 0.), .35, .35, 0., now)
            history.append(self.road.lookahead)
            if x >= 1.45:
                self.assertEqual(self.road.lookahead, .14)
        self.assertEqual(max(history), .20)

    def test_delayed_preview_does_not_block_alignment_or_leak_across_goals(self):
        client = Mock()
        preview, angle, reset, restored = Future(), Future(), Future(), Future()
        client.call_async.side_effect = [preview, angle, reset, restored]
        self.road.target = .20
        self.road.sync(client, 1.)
        self.road.begin(moving=True)
        self.road.observe(.8)
        self.road.sync(client, 1.05)
        self.assertEqual(client.call_async.call_count, 2)
        angle.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 1.10)
        self.assertEqual(self.road.applied, ALIGN_ANGLE)
        self.assertEqual(self.road.lookahead, .14)
        preview.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 1.15)
        self.assertEqual(self.road.lookahead, .15)
        self.assertEqual(client.call_async.call_args.args[0].parameters[0].value.double_value, .14)
        reset.set_result(NS(results=[NS(successful=False)]))
        self.road.sync(client, 1.20)
        self.road.sync(client, 1.40)
        self.assertEqual(client.call_async.call_count, 3)
        self.road.sync(client, 1.80)
        restored.set_result(NS(results=[NS(successful=True)]))
        self.road.sync(client, 1.85)
        self.assertEqual(self.road.lookahead, .14)

    def test_live_speed_changes_radius_and_keeps_twist_cap(self):
        owner = NavigationRuntime.__new__(NavigationRuntime)
        owner._road_tracking = self.road
        for old, new in ((.10, .15), (.15, .20), (.20, .25), (.25, .35), (.35, .10)):
            owner._parameter_speed = old
            ctrl, smooth = owner._speed_requests(new)
            values = {p.name: p.value.double_value for p in ctrl.parameters}
            self.assertEqual(values['FollowPath.regulated_linear_scaling_min_radius'], curve_radius(new))
            self.assertEqual(values['FollowPath.desired_linear_vel'], new)
            self.assertEqual(smooth.parameters[0].value.double_array_value, [new, 0., .45])
        owner.speed = .20
        for side in (-1., 1.):
            self.assertEqual(owner._cap_command(.15, side * .6), (.15, 0., side * .45))
        owner._road_tracking = None
        self.assertEqual(owner._cap_command(.15, -.6), (.15, 0., -.35))
        ctrl, smooth = owner._speed_requests(.35)
        self.assertEqual({p.name: p.value.double_value for p in ctrl.parameters},
                         {'FollowPath.max_vel_x': .35, 'FollowPath.max_speed_xy': .35})
        self.assertEqual(smooth.parameters[0].value.double_array_value, [.35, 0., .35])

    def test_bend_profile_is_applied_once_and_restores_latest_user_speed(self):
        owner = NavigationRuntime.__new__(NavigationRuntime)
        owner._road_tracking = self.road
        owner.speed = owner._parameter_speed = .25
        owner.goal_state = 'navigating'
        owner._route_bends = NS(profile='SRR')
        owner._bend_distance = 0.
        owner.lease = {}
        ctrl, smooth = Mock(), Mock()
        owner._speed_clients = dict(controller=ctrl, smoother=smooth)

        def apply(req):
            future = Future()
            future.set_result(NS(results=[NS(successful=True) for _ in req.parameters]))
            return future

        ctrl.call_async.side_effect = smooth.call_async.side_effect = apply
        owner._sync_navigation_speed(1.)
        owner.lease['navigation_speed'] = .35
        owner._sync_navigation_speed(1.05)
        self.assertEqual(owner.speed, .35)
        self.assertEqual(owner._parameter_speed, .15)
        self.assertEqual(ctrl.call_async.call_count, 1)
        self.assertEqual(smooth.call_async.call_count, 1)
        self.assertAlmostEqual(ctrl.call_async.call_args.args[0].parameters[1].value.double_value,
                               .15 / .45)
        owner._bend_distance = None
        owner._sync_navigation_speed(1.10)
        owner._sync_navigation_speed(1.15)
        self.assertEqual(owner._parameter_speed, .35)
        self.assertEqual(ctrl.call_async.call_count, 2)
        self.assertEqual(smooth.call_async.call_count, 2)

    def test_live_reduction_caps_cached_command_and_keeps_curvature(self):
        owner = NavigationRuntime.__new__(NavigationRuntime)
        owner.speed = .35
        owner.command = (.35, 0., -.175)
        owner.lease = dict(navigation_speed=.10)
        owner._sync_navigation_speed(10.)
        self.assertAlmostEqual(owner.command[0], .10)
        self.assertAlmostEqual(owner.command[2], -.05)
        # The smoother can still deliver a command from the old profile.
        owner._velocity(NS(linear=NS(x=.35, y=0.), angular=NS(z=-.175)))
        self.assertAlmostEqual(owner.command[0], .10)
        self.assertAlmostEqual(owner.command[2], -.05)
        for invalid in (.351, .01, math.nan, math.inf):
            owner.lease['navigation_speed'] = invalid
            owner._sync_navigation_speed(10.1)
            self.assertEqual(owner.speed, .10)

    def test_partial_speed_write_retries_even_if_user_reverts_to_original_speed(self):
        owner = NavigationRuntime.__new__(NavigationRuntime)
        owner._road_tracking = self.road
        owner.speed = owner._parameter_speed = .1
        owner.lease = dict(navigation_speed=.15)
        ctrl, smooth = Mock(), Mock()
        owner._speed_clients = dict(controller=ctrl, smoother=smooth)
        ctrl.call_async.return_value = Future()
        smooth.call_async.return_value = Future()
        owner._sync_navigation_speed(1.)
        for client in (ctrl, smooth):
            # Controller has only confirmed the first of two parameter writes.
            client.call_async.return_value.set_result(NS(results=[NS(successful=True)]))
        owner.lease['navigation_speed'] = .10
        owner._sync_navigation_speed(1.1)
        self.assertEqual(ctrl.call_async.call_count, 1)
        owner._sync_navigation_speed(2.2)
        self.assertEqual(ctrl.call_async.call_count, 2)
        self.assertEqual(owner._speed_update['target'], .10)

    def test_uploaded_sandbox_modules_are_self_contained(self):
        remote = FakeRemote()
        self.addCleanup(remote.close)
        remote.start(dict(MAP, project_id='test', keepout_yaml=MAP['yaml_text'],
                          keepout_bytes=MAP['image_bytes']))
        files = {}
        for op, payload in remote.operations:
            if op == 'upload':
                files.setdefault(payload['name'], bytearray()).extend(base64.b64decode(payload['chunk']))
        self.assertIn("'road_tracking.py'", REMOTE_SCRIPT)
        self.assertIn("'road_trace.py'", REMOTE_SCRIPT)
        self.assertIn("'road_steering.py'", REMOTE_SCRIPT)
        self.assertIn("'route_speed.py'", REMOTE_SCRIPT)
        for name, data in files.items():
            if name.endswith('.py'):
                ast.parse(bytes(data), filename=name, feature_version=(3, 10))
        with patch.dict('sys.modules', {'carapp': None}):
            import sys
            from types import ModuleType
            for name in ('drive_speed', 'route_speed', 'config_builder', 'road_steering', 'road_tracking', 'road_trace', 'road_config', 'road_runtime', 'path_rules',
                         'joint_curve', 'joint_avoidance', 'joint_runtime', 'runtime'):
                module = sys.modules[name] = ModuleType(name)
                exec(compile(files[name+'.py'], name+'.py', 'exec'), vars(module))
            params = sys.modules['config_builder'].navigation_parameters({}, {}, 'map.yaml', .35)
            sys.modules['road_config'].road_parameters(params, '.', .35)
            self.assertEqual(params['controller_server']['ros__parameters']['controller_frequency'], 20.)
