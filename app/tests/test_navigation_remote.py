"""Offline navigation upload, lease, cancellation and Nav2 configuration checks."""
import ast
import copy
import json
import math
from pathlib import Path
import shlex
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch

from carapp.core.navigation_config import LAUNCH_SOURCE, navigation_parameters
from carapp.core.navigation_remote import (TRANSPORT_LOST_LIMIT, NavigationRemote,
                                           NavigationRemoteError, remote_command,
                                           target_values, validate_bundle)
from carapp.core.navigation_remote_scripts import HEARTBEAT_SCRIPT, REMOTE_SCRIPT
from carapp.core.navigation_runtime import NavigationRuntime


MAP = dict(yaml_text='image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n',
           image_bytes=b'P5\n2 2\n255\n\xfe\xfe\x00\xcd')


class ChannelException(Exception):
    """与 paramiko 同名同文本：触发通道不可用判定。"""

    def __str__(self):
        return "ChannelException(2, 'Connect failed')"


class FakeRemote(NavigationRemote):
    def __init__(self):
        super().__init__('not-a-real-host.invalid','test',password='DO_NOT_PRINT')
        self.operations = []
        self.online = True
        self.interrupt_navigation = False
        self._clock_offset = 0.

    @property
    def connected(self):
        return self.online

    def _remote(self, operation, **values):
        self.operations.append((operation,values))
        if operation == 'prepare':
            return dict(server_monotonic=time.monotonic())
        if operation == 'upload':
            import base64
            return dict(written=len(base64.b64decode(values['chunk'])))
        if operation == 'start':
            return dict(running=True,owned=True,ready=False)
        if operation == 'status':
            return dict(running=True,owned=True,ready=True,goal_state='idle')
        if operation == 'navigate' and self.interrupt_navigation:
            self.request_cancel()
        return dict(running=True,goal_state='navigating',accepted=True)

    def _start_heartbeat(self):
        pass


class NavigationValidationTests(unittest.TestCase):
    def test_valid_bundle_and_safe_single_json_argument(self):
        files = validate_bundle(MAP)
        self.assertEqual(set(files),{'map.yaml','map.pgm'})
        target = "quote' ; $(never-execute)"
        args = shlex.split(remote_command('status',token='a'*32,comment=target))
        self.assertEqual(args[:7],['sudo','-n','docker','exec','-u','ubuntu','ClawPi'])
        self.assertEqual(json.loads(args[-1])['comment'],target)

    def test_reject_rotated_or_unsafe_map_before_upload(self):
        for replacement in ('image: /etc/passwd','origin: [0, 0, 0.2]',
                            'resolution: .nan','mode: raw','negate: 1'):
            bundle = dict(MAP)
            key = replacement.split(':')[0]
            bundle['yaml_text'] = '\n'.join(replacement if line.startswith(key+':') else line
                                             for line in MAP['yaml_text'].splitlines())
            with self.subTest(replacement=replacement), self.assertRaises(ValueError):
                validate_bundle(bundle)
        with self.assertRaises(ValueError):
            validate_bundle(dict(MAP,image_bytes=b'P5\n'+b'x'*4000256))

    def test_nonfinite_coordinates_and_speed_rejected_without_ssh(self):
        remote = FakeRemote()
        for value in (math.nan,math.inf,-math.inf):
            with self.assertRaises(ValueError):
                target_values(value,0,0)
        for speed in (.019,.351,math.nan,math.inf):
            with self.assertRaises(ValueError):
                remote.start(MAP,speed=speed)
            with self.assertRaises(ValueError):
                navigation_parameters({}, {}, 'map.yaml', speed)
        self.assertFalse(remote.operations)

    def test_new_speeds_reach_prepare_start_and_controller(self):
        for speed in (.20, .25, .35):
            with self.subTest(speed=speed):
                remote = FakeRemote()
                self.addCleanup(remote.close)
                remote.start(MAP, speed=speed)
                calls = dict(remote.operations)
                self.assertEqual(calls['prepare']['navigation_speed'], speed)
                self.assertEqual(calls['start']['speed'], speed)
                params = navigation_parameters({}, {}, 'map.yaml', speed)
                follow = params['controller_server']['ros__parameters']['FollowPath']
                self.assertEqual((follow['max_vel_x'], follow['max_speed_xy']), (speed, speed))

    def test_parked_at_an_angle_can_still_start_navigation(self):
        """Nav2 turns to the path heading itself; only a backwards start is refused."""
        from carapp.core.sandbox_runtime import START_HEADING_TOLERANCE

        self.assertGreaterEqual(START_HEADING_TOLERANCE, 1.2)
        source = (Path(__file__).parents[1] / 'carapp/core/sandbox_runtime.py').read_text(encoding='utf-8')
        self.assertIn('请把车头转向路线方向', source)

    def test_all_remote_payloads_compile_and_no_full_hardware_launch(self):
        compile(HEARTBEAT_SCRIPT,'navigation heartbeat RPC','exec')
        compile(REMOTE_SCRIPT,'navigation RPC','exec')
        compile(LAUNCH_SOURCE,'navigation launch','exec')
        source = Path(__file__).parents[1]/'carapp/core/navigation_runtime.py'
        compile(source.read_text(encoding='utf8'),str(source),'exec')
        self.assertNotIn('bringup.launch',REMOTE_SCRIPT+LAUNCH_SOURCE)
        self.assertNotIn('killall',REMOTE_SCRIPT)
        self.assertNotIn('pkill',REMOTE_SCRIPT)
        self.assertIn("value['birth']",REMOTE_SCRIPT)
        self.assertIn('os.getpgid(pid)!=pid',REMOTE_SCRIPT)
        self.assertIn("joint_avoidance.py", REMOTE_SCRIPT)
        self.assertIn("'joint_avoid'", REMOTE_SCRIPT)


    def test_plan_start_preview_sends_both_poses_and_grants_no_motion(self):
        remote = FakeRemote()
        remote.plan(.5, .5, 0., start=(-.5, -.5, 1.57))
        operation, values = remote.operations[-1]
        self.assertEqual(operation, 'plan')
        self.assertEqual(values['values'], dict(x=.5, y=.5, yaw=0.,
            start=[-.5, -.5, 1.57]))
        self.assertFalse(any(name in values for name in ('allow', 'epochs', 'values_allowed')))
        remote.plan(.5, .5, 0.)
        self.assertNotIn('start', remote.operations[-1][1]['values'])
        for start in ((math.nan, 0., 0.), (-.5, -.5)):
            with self.assertRaises(ValueError):
                remote.plan(.5, .5, 0., start=start)

    def test_start_disables_the_removed_generic_corridor_guard(self):
        remote = FakeRemote()
        remote.start(MAP, speed=.06, avoid=dict(stop_distance=.22, half_width=.05))
        operation, values = next(item for item in remote.operations if item[0] == 'start')
        self.assertEqual(operation, 'start')
        self.assertEqual(values['avoid'], {'enabled': False})

    def test_car_runtime_reads_the_start_pose_the_desktop_sends(self):
        """The wire format is a 3-element array; the car must never see an object."""
        from carapp.core.navigation_runtime import start_pose
        remote = FakeRemote()
        remote.plan(.5, .5, 0., start=(-.5, -.5, 1.57))
        values = json.loads(json.dumps(remote.operations[-1][1]['values']))
        self.assertEqual(start_pose(values), (-.5, -.5, 1.57))
        self.assertIsNone(start_pose(dict(x=.5, y=.5, yaw=0.)))
        # A car runtime left over from an older desktop build still plans.
        self.assertEqual(start_pose(dict(start=dict(x=-.5, y=-.5, yaw=1.57))),
                         (-.5, -.5, 1.57))
        for bad in (dict(start=[-.5, -.5]), dict(start=dict(x=-.5, y=-.5)),
                    dict(start=[-.5, -.5, math.nan]), dict(start='-0.5,-0.5,0')):
            with self.subTest(start=bad), self.assertRaises(ValueError):
                start_pose(bad)


class NavigationParameterTests(unittest.TestCase):
    def test_vendor_configuration_copied_and_safe_overrides_applied(self):
        vendor = {'planner_server':{'ros__parameters':{'legacy':True}},
                  'amcl':{'ros__parameters':{'scan_topic':'wrong'}}}
        controller = {'controller_server':{'ros__parameters':{'FollowPath':{
            'plugin':'dwb_core::DWBLocalPlanner','critics':['BaseObstacle']}}}}
        original = copy.deepcopy((vendor,controller))
        result = navigation_parameters(vendor,controller,'/tmp/owner/map.yaml',.02)
        self.assertEqual((vendor,controller),original)
        planner = result['planner_server']['ros__parameters']['GridBased']
        self.assertTrue(planner['use_astar'])
        self.assertFalse(planner['allow_unknown'])
        self.assertEqual(planner['plugin'],'nav2_navfn_planner/NavfnPlanner')
        control = result['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(control['max_vel_x'],.02)
        self.assertLess(control['trans_stopped_velocity'],.02)
        self.assertIn('ObstacleFootprint',control['critics'])
        self.assertEqual(result['amcl']['ros__parameters']['scan_topic'],'/scan_raw')
        self.assertFalse(result['amcl']['ros__parameters']['set_initial_pose'])
        self.assertEqual(result['map_server']['ros__parameters']['yaml_filename'],'/tmp/owner/map.yaml')

    def test_every_nav2_velocity_publisher_remaps_to_private_gate(self):
        self.assertIn("('cmd_vel',raw)",LAUNCH_SOURCE)
        self.assertIn("('cmd_vel_smoothed',smooth)",LAUNCH_SOURCE)
        self.assertNotIn('controller/cmd_vel',LAUNCH_SOURCE)
        self.assertNotIn('scan.launch',LAUNCH_SOURCE)


class NavigationRemoteTests(unittest.TestCase):
    def test_uploads_bounded_chunks_and_hash_descriptors(self):
        remote = FakeRemote()
        result = remote.start(dict(MAP,image_bytes=MAP['image_bytes']+b'x'*100000),speed=.06)
        self.assertTrue(result['running'])
        self.assertFalse(remote._motion_allowed)
        uploads = [value for operation,value in remote.operations if operation=='upload']
        import base64
        self.assertTrue(all(len(base64.b64decode(value['chunk'])) <= 32768 for value in uploads))
        start = next(value for operation,value in remote.operations if operation=='start')
        self.assertEqual(set(start['files']),{'map.yaml','map.pgm','runtime.py','road_runtime.py',
                                              'joint_avoidance.py','joint_curve.py','joint_runtime.py',
                                              'loop_route.py','loop_runtime.py',
                                              'path_rules.py','config_builder.py','drive_speed.py','route_speed.py',
                                              'navigation.launch.py'})
        self.assertTrue(all(len(value['sha256'])==64 for value in start['files'].values()))
        with self.assertRaises(NavigationRemoteError):
            remote.start(MAP)

    def test_cancel_before_dispatch_invalidates_ticket(self):
        remote = FakeRemote()
        remote._lease_exists = True
        ticket = remote.capture_intent()
        remote.request_cancel()
        with self.assertRaises(NavigationRemoteError):
            remote.navigate(1,2,0,intent_epoch=ticket)
        self.assertFalse(any(operation=='navigate' for operation,_ in remote.operations))
        self.assertFalse(remote._motion_allowed)

    def test_cancel_during_navigation_submission_cannot_return_success(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote.interrupt_navigation = True
        with self.assertRaises(NavigationRemoteError):
            remote.navigate(1,2,0,intent_epoch=remote.capture_intent())
        self.assertFalse(remote._motion_allowed)

    def test_joint_avoid_renews_motion_lease_and_sends_validated_speeds(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote._motion_allowed = True
        ticket = remote.capture_intent()
        result = remote.joint_avoid(speed=.06, angular_speed=.35)
        self.assertEqual(remote.capture_intent(), ticket)
        self.assertEqual(result['goal_state'], 'navigating')
        operations = [name for name, _values in remote.operations]
        self.assertEqual(operations[-2:], ['heartbeat', 'joint_avoid'])
        values = remote.operations[-1][1]['values']
        self.assertAlmostEqual(values['speed'], .06)
        self.assertAlmostEqual(values['angular_speed'], .35)
        for bad in (dict(speed=.01), dict(speed=.2),
                    dict(angular_speed=.05), dict(angular_speed=2.)):
            with self.subTest(values=bad), self.assertRaises(ValueError):
                FakeRemote().joint_avoid(**bad)

    def test_transient_heartbeat_failures_do_not_cancel_a_running_goal(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote._motion_allowed = True
        epoch = remote.capture_intent()
        original = remote._remote
        state = dict(failures=0)

        def flaky(operation, **values):
            if operation == 'heartbeat' and state['failures']:
                state['failures'] -= 1
                raise OSError('wi-fi hiccup')
            return original(operation, **values)

        remote._remote = flaky
        remote._disallow = Mock(wraps=remote._disallow)
        state['failures'] = 2
        self.assertFalse(remote._heartbeat_round())
        self.assertFalse(remote._heartbeat_round())
        remote._disallow.assert_not_called()
        self.assertTrue(remote._heartbeat_round())
        self.assertEqual(remote._heartbeat_misses, 0)
        remote._disallow.assert_not_called()
        state['failures'] = 4
        for _ in range(4):
            self.assertFalse(remote._heartbeat_round())
        remote._disallow.assert_not_called()
        self.assertTrue(remote._motion_allowed)
        self.assertEqual(remote.capture_intent(), epoch,
                         'weak-network retries must keep the unrevoked epoch')
        self.assertTrue(remote._heartbeat_round())
        self.assertEqual(remote._heartbeat_misses, 0)
        remote._disallow.assert_not_called()

    def test_single_channel_open_failure_keeps_the_ssh_adapter(self):
        """弱网下一次通道拒绝只是抖动，不能退役整条连接。"""
        from carapp.core.mapping_remote import MappingRemote
        remote = NavigationRemote('unused.invalid', 'user')
        with patch.object(MappingRemote, "_execute",
                          side_effect=ChannelException(2, "Connect failed")):
            for _ in range(TRANSPORT_LOST_LIMIT - 1):
                with self.assertRaises(ChannelException):
                    remote._execute("true")
        self.assertFalse(remote._closed.is_set())

    def test_repeated_channel_failures_retire_the_ssh_adapter(self):
        """连续开不出通道（车端掉线/sshd 拒绝）才退役，不让调用方无限等待。"""
        from carapp.core.mapping_remote import MappingRemote
        remote = NavigationRemote('unused.invalid', 'user')
        with patch.object(MappingRemote, "_execute",
                          side_effect=ChannelException(2, "Connect failed")):
            for _ in range(TRANSPORT_LOST_LIMIT):
                with self.assertRaises(ChannelException):
                    remote._execute("true")
        self.assertTrue(remote._closed.is_set())
        self.assertFalse(remote.connected)

    def test_successful_execution_clears_the_channel_failure_streak(self):
        """抖动与恢复交替时计数必须清零，否则偶发失败会累加成「断线」。"""
        from carapp.core.mapping_remote import MappingRemote
        remote = NavigationRemote('unused.invalid', 'user')
        calls = []

        def flaky(command, *args, **kwargs):
            calls.append(command)
            if len(calls) % 2:
                raise ChannelException(2, "Connect failed")
            return b""

        with patch.object(MappingRemote, "_execute", side_effect=flaky):
            for _ in range(2 * TRANSPORT_LOST_LIMIT):
                try:
                    remote._execute("true")
                except ChannelException:
                    pass
        self.assertFalse(remote._closed.is_set())
        self.assertEqual(remote._transport_lost_streak, 0)

    def test_ordinary_remote_error_keeps_the_ssh_adapter(self):
        from carapp.core.mapping_remote import MappingRemote
        remote = NavigationRemote('unused.invalid', 'user')
        with patch.object(MappingRemote, "_execute",
                          side_effect=NavigationRemoteError("车端操作失败")):
            with self.assertRaises(NavigationRemoteError):
                remote._execute("true")
        self.assertFalse(remote._closed.is_set())

    def test_heartbeat_stops_retrying_after_the_transport_is_gone(self):
        remote = NavigationRemote('unused.invalid', 'user')
        remote._closed.set()
        remote._lease_exists = True
        self.assertFalse(remote._heartbeat_round())
        self.assertTrue(remote._heartbeat_done.is_set())

    def test_two_vehicle_heartbeats_do_not_share_a_blocked_channel(self):
        """两台车并行导航：一台车的慢 SSH 不能把另一台的续租一起拖断。"""
        a, b = FakeRemote(), FakeRemote()
        a._lease_exists = b._lease_exists = True
        entered, release = threading.Event(), threading.Event()
        renewals = []

        def slow(operation, **values):
            if operation == 'heartbeat':
                entered.set()
                release.wait(2)
            return {}

        def fast(operation, **values):
            if operation == 'heartbeat':
                renewals.append(time.monotonic())
            return {}

        a._remote = slow
        b._remote = fast
        stuck = threading.Thread(target=a._heartbeat_round, daemon=True)
        stuck.start()
        try:
            self.assertTrue(entered.wait(1))
            end = time.monotonic() + .3
            while time.monotonic() < end:
                self.assertTrue(b._heartbeat_round())
                time.sleep(.05)
            self.assertGreaterEqual(len(renewals), 2,
                                    '另一台车必须能继续独立续租')
        finally:
            release.set()
            stuck.join(timeout=1)

    def test_out_of_band_cancel_bypasses_foreground_lock(self):
        remote = FakeRemote()
        remote._lease_exists = True
        entered,released = threading.Event(),threading.Event()
        def hold():
            with remote._lock:
                entered.set()
                released.wait(2)
        thread = threading.Thread(target=hold)
        thread.start()
        self.assertTrue(entered.wait(1))
        try:
            before = time.monotonic()
            remote.request_cancel()
            self.assertLess(time.monotonic()-before,.25)
            self.assertFalse(remote._motion_allowed)
        finally:
            released.set()
            thread.join()

    def test_navigation_grant_precedes_action_and_disconnected_status_is_unconfirmed(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote.navigate(1,2,0,intent_epoch=remote.capture_intent())
        operations = [operation for operation,_ in remote.operations]
        self.assertEqual(operations[:2],['heartbeat','navigate'])
        self.assertTrue(remote._motion_allowed)
        remote.online = False
        result = remote.status()
        self.assertFalse(remote._motion_allowed)
        self.assertFalse(result['motion_stopped'])
        self.assertEqual(result['motion_lease_seconds'],2.)

    def test_heartbeat_deadline_is_anchored_to_issue_not_server_receipt(self):
        remote = FakeRemote()
        remote._clock_offset = -900.
        with patch('carapp.core.navigation_remote.time.monotonic',return_value=1005.):
            intent = remote._intent()
        self.assertEqual(intent['expires'],107.)


class HeartbeatCommandTests(unittest.TestCase):
    """心跳每 0.3 s 一次：不能每次都上行 12 KB 的完整 RPC 脚本。"""

    def test_both_lease_scripts_accept_fast_ramp_and_reject_overspeed(self):
        import tempfile
        import sys
        # Run exactly the lease-writing branch locally, without SSH, ROS or POSIX locks.
        with tempfile.TemporaryDirectory() as folder, \
                patch.dict(sys.modules, {'fcntl': Mock()}), patch('builtins.print'):
            session = Path(folder) / ('carapp_nav_' + 'a' * 32)
            session.mkdir()
            for script in (HEARTBEAT_SCRIPT, REMOTE_SCRIPT):
                code = compile(script.replace('/tmp/carapp_nav_', Path(folder).as_posix()
                                              + '/carapp_nav_'), 'offline lease', 'exec')
                request = dict(token='a' * 32, op='heartbeat', epoch=1, allow=True,
                               navigation_speed=.35, traffic_enabled=True, traffic_speed_limit=.225)
                with patch.object(sys, 'argv', ['offline', json.dumps(request)]):
                    exec(code, {})
                lease = json.loads((session / 'lease.json').read_text())
                self.assertTrue(lease['allow'])
                self.assertEqual(lease['navigation_speed'], .35)
                self.assertEqual(lease['traffic_speed_limit'], .225)
                for field in ('navigation_speed', 'traffic_speed_limit'):
                    invalid = dict(request, **{field: .351})
                    with patch.object(sys, 'argv', ['offline', json.dumps(invalid)]), \
                            self.assertRaises(ValueError):
                        exec(code, {})
                self.assertEqual(json.loads((session / 'lease.json').read_text()), lease)

    def test_heartbeat_and_revoke_use_the_compact_script(self):
        for operation in ('heartbeat', 'revoke'):
            command = remote_command(operation, token='a' * 32, epoch=1,
                                     allow=True, expires=1234.5)
            self.assertLess(len(command), 2000, "心跳命令应只有完整 RPC 的零头")
            self.assertLess(len(command) * 5, len(remote_command('status', token='a' * 32)))
            payload = json.loads(shlex.split(command)[-1])
            self.assertEqual(payload['op'], operation)
            self.assertEqual(payload['token'], 'a' * 32)
            self.assertEqual(payload['expires'], 1234.5)

    def test_compact_script_keeps_the_lease_fields(self):
        for token in ('intent.lock', 'lease.json', 'min(now+2.', 'paused',
                      'traffic_enabled', 'traffic_speed_limit', 'navigation_speed', 'epoch'):
            self.assertIn(token, HEARTBEAT_SCRIPT, "小脚本必须保留租约的这项语义")

    def test_live_speed_uses_the_heartbeat_without_starting_a_new_epoch(self):
        remote = NavigationRemote('unused.invalid', 'user')
        epoch = remote.capture_intent()
        for speed in (.12, .20, .25, .35, .10):
            self.assertTrue(remote.set_speed(speed))
            intent = remote._intent()
            self.assertAlmostEqual(intent['navigation_speed'], speed)
            self.assertEqual(remote.capture_intent(), epoch)
        for bad in (.019, .351, math.nan, math.inf):
            with self.assertRaises(ValueError):
                remote.set_speed(bad)

    def test_other_operations_still_use_the_full_rpc(self):
        self.assertGreater(len(remote_command('status', token='a' * 32)), 8000)


class MotionLeaseClockTests(unittest.TestCase):
    """现场「控制心跳中断约 1.4 秒」的回归：租约不能被 SSH 回程削短。"""

    def test_prepare_round_trip_does_not_shorten_the_two_second_lease(self):
        import carapp.core.navigation_remote as module
        clock = {'t': 10.}
        skew, oneway, back = 100., .1, .5   # 车端时钟差 / 单程 / prepare 回程

        class Skewed(FakeRemote):
            def _remote(self, operation, **values):
                if operation == 'prepare':
                    server = clock['t'] + oneway + skew
                    clock['t'] += oneway + back   # PC 收到响应时已过了 RTT
                    return dict(server_monotonic=server)
                return super()._remote(operation, **values)

        remote = Skewed()
        remote._clock_offset = None
        fake_time = types.SimpleNamespace(monotonic=lambda: clock['t'], sleep=time.sleep)
        with patch.object(module, 'time', fake_time):
            remote.start(MAP)
            pc_now = clock['t']
            expires = remote._intent()['expires']
        car_recv = pc_now + skew + oneway
        # navigation_remote_scripts.lease(): expires=min(now+2., p['expires'])
        effective = min(car_recv + 2., expires) - car_recv
        self.assertGreaterEqual(effective, 1.9,
                                'prepare 回程不能把车端的 2 秒租约削成 2-RTT')

    def test_heartbeat_reestimates_the_clock_offset_from_its_own_round_trip(self):
        """车端 exec 耗时随负载变：偏差要跟着每一次心跳走，不能停在 prepare。"""
        remote = FakeRemote()
        remote._lease_exists = True
        remote._motion_allowed = True
        remote._clock_offset = -900.

        def fake(operation, **values):
            self.assertEqual(operation, 'heartbeat')
            return dict(connected=True, renewed=True, server_monotonic=1234.5)

        remote._remote = fake
        with patch('carapp.core.navigation_remote.time.monotonic', return_value=1000.):
            self.assertTrue(remote._heartbeat_round())
        self.assertEqual(remote._clock_offset, 234.5)

    def test_failed_heartbeat_keeps_the_previous_offset(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote._clock_offset = -900.

        def fake(operation, **values):
            raise TimeoutError('建图远端操作超时')

        remote._remote = fake
        self.assertFalse(remote._heartbeat_round())
        self.assertEqual(remote._clock_offset, -900.)

    def test_idle_heartbeat_slows_down_but_still_revokes(self):
        remote = FakeRemote()
        remote._lease_exists = True
        remote._motion_allowed = True
        self.assertEqual(remote._heartbeat_interval(), .3)
        remote._motion_allowed = False
        self.assertEqual(remote._heartbeat_interval(), 1.,
                         '一台车跑完后不该继续每秒三次 docker exec')
        self.assertTrue(remote._heartbeat_round())
        beats = [values for operation, values in remote.operations
                 if operation == 'heartbeat']
        self.assertEqual(len(beats), 1)
        self.assertFalse(beats[0]['allow'], '未授权时仍要把撤销送到车端')
        self.assertLessEqual(beats[0]['timeout'], 1.2,
                             '单次心跳卡顿必须明显短于 2 秒租约')
        remote._heartbeat_misses = 1
        self.assertEqual(remote._heartbeat_interval(), .1)


class RuntimeBoundaryTests(unittest.TestCase):
    def runtime(self):
        runtime = NavigationRuntime.__new__(NavigationRuntime)
        runtime.pose_requested_at = 100.
        runtime.amcl_at = 101.
        runtime.pose_covariance_ok = True
        runtime._pose = lambda:(1.,2.,0.)
        return runtime

    def test_stationary_confirmed_amcl_does_not_expire_while_tf_remains_fresh(self):
        runtime = self.runtime()
        with patch('carapp.core.navigation_runtime.time.monotonic',return_value=1000.):
            self.assertTrue(runtime._localized())
        runtime._pose = lambda:None
        self.assertFalse(runtime._localized())
        runtime._pose = lambda:(1.,2.,0.)
        runtime.amcl_at = 99.
        self.assertFalse(runtime._localized())

    def test_tiny_negative_covariance_still_counts_as_localized(self):
        """AMCL 收敛到极好时协方差会掉成 -7.5e-14，不能因此判「定位未就绪」。"""
        runtime = self.runtime()
        message = types.SimpleNamespace(pose=types.SimpleNamespace(covariance=[0.] * 36))
        message.pose.covariance[0] = message.pose.covariance[7] = -7.55e-14
        message.pose.covariance[35] = -1.2e-13
        with patch('carapp.core.navigation_runtime.time.monotonic', return_value=102.):
            runtime._amcl(message)
            self.assertTrue(runtime.pose_covariance_ok)
            self.assertTrue(runtime._localized())

    def test_large_covariance_still_blocks_localization(self):
        """放宽负数不等于放宽精度：协方差真的偏大时仍必须拦住。"""
        runtime = self.runtime()
        message = types.SimpleNamespace(pose=types.SimpleNamespace(covariance=[0.] * 36))
        message.pose.covariance[0] = .9
        with patch('carapp.core.navigation_runtime.time.monotonic', return_value=102.):
            runtime._amcl(message)
        self.assertFalse(runtime.pose_covariance_ok)
        self.assertFalse(runtime._localized())

    def test_cancel_keeps_the_real_cause_instead_of_a_generic_label(self):
        runtime = self.runtime()
        runtime.goal_state = 'navigating'
        runtime.goal_epoch = 3
        runtime.revoked_epoch = 0
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime.last_sent = False
        runtime.revoke_reason = ''
        runtime._zero = lambda: None
        runtime._revoke('控制心跳中断约 2.4 秒')
        self.assertEqual(runtime.goal_state, 'canceled')
        self.assertEqual(runtime.detail, '控制心跳中断约 2.4 秒')
        self.assertEqual(runtime.revoke_reason, '控制心跳中断约 2.4 秒')

    def test_joint_avoid_cannot_revive_a_canceled_goal_from_a_stale_path(self):
        runtime = self.runtime()
        runtime._joint = None
        runtime._resume_path = None
        runtime._resume_target = None
        runtime.path = [(0., 0., 0.), (1., 0., 0.)]
        runtime._explicitly_stopped = False
        runtime.goal_state = 'canceled'
        runtime.goal_epoch = 4
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime._zero = Mock()
        runtime._reply = Mock()
        with self.assertRaisesRegex(RuntimeError, '原导航目标'):
            runtime._start_joint_avoid(dict(
                epoch=5, values=dict(speed=.06, angular_speed=.35)))
        self.assertEqual(runtime.goal_state, 'canceled')
        self.assertIsNone(runtime._joint)

    def test_joint_avoid_cannot_resurrect_an_explicitly_stopped_route(self):
        runtime = self.runtime()
        runtime._joint = None
        runtime._resume_path = None
        runtime._resume_target = None
        runtime.path = [(0., 0., 0.), (1., 0., 0.)]
        runtime._explicitly_stopped = True
        runtime.goal_state = 'canceled'
        runtime.goal_handle = None
        with self.assertRaisesRegex(RuntimeError, '没有可恢复'):
            runtime._start_joint_avoid(dict(
                epoch=5, values=dict(speed=.06, angular_speed=.35)))

    def test_resume_skips_path_points_that_sit_behind_the_car(self):
        runtime = self.runtime()
        self.assertFalse(runtime._ahead((.2, 0., 0.), (.1, 0., 0.)))
        self.assertTrue(runtime._ahead((.2, 0., 0.), (.3, 0., 0.)))
        self.assertTrue(runtime._ahead((.2, 0., 0.), (.2, 0., 0.)))

    def test_blocked_abort_becomes_a_recoverable_pause_instead_of_dead_end(self):
        """Nav2 aborting on its own used to leave 'blocked' with no way back."""
        runtime = self.runtime()
        runtime.goal_state = 'checking_blockage'
        runtime.goal_epoch = 7
        runtime.revoked_epoch = 6
        runtime.lease = dict(allow=True, epoch=7, expires=102.)
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime.last_sent = False
        runtime._traffic_paused = False
        runtime._pause_source = ''
        runtime._resume_target = (1., 2., .3)
        runtime._resume_path = [(0., 0., 0.), (.1, 0., 0.)]
        runtime._zero = lambda: None
        runtime._pose = lambda: (0., 0., 0.)
        runtime._pause_blocked()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertTrue(runtime._traffic_paused)
        self.assertEqual(runtime._pause_source, 'obstacle')
        self.assertIn('自动继续', runtime.detail)
        self.assertIsNotNone(runtime._resume_target)
        self.assertGreater(runtime.goal_epoch, runtime.revoked_epoch)

    def test_repeated_blockage_at_the_same_spot_gives_up_with_a_reason(self):
        runtime = self.runtime()
        runtime.goal_epoch = 7
        runtime.revoked_epoch = 6
        runtime.lease = dict(allow=True, epoch=7, expires=102.)
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime.last_sent = False
        runtime.revoke_reason = ''
        runtime._zero = lambda: None
        runtime._pose = lambda: (2.53, 0.85, .78)
        runtime._resume_target = (1., 2., .3)
        for _ in range(4):
            runtime.goal_state = 'checking_blockage'
            runtime._pause_blocked()
        self.assertEqual(runtime.goal_state, 'canceled')
        self.assertIn('连续受阻', runtime.revoke_reason)
        self.assertIsNone(runtime._resume_target)

    def test_velocity_relay_clamps_speed_and_never_reverses(self):
        runtime = self.runtime()
        runtime.speed = .06
        message = types.SimpleNamespace(linear=types.SimpleNamespace(x=.7,y=.8),
                                        angular=types.SimpleNamespace(z=.9))
        runtime._velocity(message)
        self.assertEqual(runtime.command,(.06,0.,.35))
        message.linear.x = -.4
        runtime._velocity(message)
        self.assertEqual(runtime.command,(0.,0.,.35))

    def test_live_speed_updates_runtime_and_pushes_controller_parameters(self):
        runtime = self.runtime()
        runtime.speed = .06
        runtime._parameter_speed = .06
        runtime._speed_update = None
        runtime._speed_retry_at = 0.
        runtime.lease = dict(navigation_speed=.12)
        calls = []
        class Client:
            def service_is_ready(self):
                return True
            def call_async(self, request):
                calls.append(request)
                future = Mock()
                future.done.return_value = False
                return future
        runtime._speed_clients = {'controller': Client(), 'smoother': Client()}
        runtime._speed_requests = lambda target: ('controller-%s' % target,
                                                  'smoother-%s' % target)
        runtime._sync_navigation_speed(100.)
        self.assertEqual(runtime.speed, .12)
        self.assertEqual(calls, ['controller-0.12', 'smoother-0.12'])

    def test_invalid_velocity_revokes_instead_of_publishing(self):
        runtime = self.runtime()
        runtime.speed = .06
        runtime._revoke = Mock()
        message = types.SimpleNamespace(linear=types.SimpleNamespace(x=math.nan,y=0.),
                                        angular=types.SimpleNamespace(z=0.))
        runtime._velocity(message)
        runtime._revoke.assert_called_once()

    def test_startup_cleans_stale_sessions_before_refusing_to_start(self):
        self.assertIn('def cleanup_stale()', REMOTE_SCRIPT)
        startup = REMOTE_SCRIPT.split('def startup():', 1)[1]
        self.assertLess(startup.index('cleanup_stale()'), startup.index('请先结束正在运行'))

    def test_stale_navigation_stack_from_an_earlier_session_is_cleaned_up(self):
        functions = [item for item in ast.parse(REMOTE_SCRIPT).body if isinstance(item, ast.FunctionDef)]
        wanted = [item for item in functions if item.name in ('_cmdline', 'cleanup_stale')]
        namespace = dict(json=json, signal=__import__('signal'), pathlib=__import__('pathlib'),
                         root=Path('/tmp/carapp_nav_mine'),
                         os=types.SimpleNamespace(getpid=lambda: 100, listdir=lambda path: [],
                                                  kill=Mock(), killpg=Mock(), getpgid=lambda pid: pid),
                         time=types.SimpleNamespace(sleep=Mock()))
        exec(compile(ast.Module(body=wanted, type_ignores=[]), 'stale cleanup', 'exec'), namespace)
        with patch.object(Path, 'glob', return_value=[Path('/tmp/carapp_nav_old')]), \
                patch.object(Path, 'read_text', return_value=json.dumps(dict(root='/tmp/carapp_nav_mine_old', pid=4242))), \
                patch.object(Path, 'read_bytes', return_value=b'python3\x00runtime.py'), \
                patch.object(Path, 'is_dir', return_value=False):
            namespace['cleanup_stale']()
        namespace['os'].kill.assert_called_once_with(4242, __import__('signal').SIGINT)
        namespace['os'].killpg.assert_not_called()
        namespace['time'].sleep.assert_called_once()

    def test_initial_pose_is_queued_until_amcl_activates(self):
        runtime = self.runtime()
        runtime.goal_handle = None
        runtime.lifecycle_state = {}
        runtime.detail = ''
        runtime._reply = Mock()
        runtime._publish_initial = Mock()
        request = dict(op='initial_pose', request_id='r1', epoch=1,
                       values=dict(x=1., y=2., yaw=.5))
        runtime._request(request)
        runtime._publish_initial.assert_not_called()
        self.assertEqual(runtime._pending_initial[0], (1., 2., .5))
        self.assertIn('排队', runtime.detail)
        self.assertTrue(runtime._reply.call_args.args[1]['queued'])

        runtime.lifecycle_state = dict(amcl=(3, 0.), map_server=(3, 0.))
        runtime._flush_pending_initial(runtime._pending_initial[1] + .1)
        runtime._publish_initial.assert_called_once_with((1., 2., .5))
        self.assertIsNone(runtime._pending_initial)

    def test_queued_initial_pose_expires_instead_of_firing_late(self):
        runtime = self.runtime()
        runtime._pending_initial = ((1., 2., 0.), 100.)
        runtime.detail = ''
        runtime._publish_initial = Mock()
        runtime.lifecycle_state = {}
        runtime._flush_pending_initial(131.)
        runtime._publish_initial.assert_not_called()
        self.assertIsNone(runtime._pending_initial)
        self.assertIn('仍未激活', runtime.detail)

    def test_expired_heartbeat_pauses_then_same_epoch_resumes_remaining_path(self):
        runtime = self.runtime()
        runtime.goal_state = 'navigating'
        runtime.goal_handle = Mock()
        runtime.goal_handle.cancel_goal_async.return_value = object()
        runtime.cancel_future = None
        runtime.goal_epoch = 3
        runtime.revoked_epoch = 2
        runtime.lease = dict(at=999.9,expires=999.,allow=True,epoch=3)
        runtime.command = (.06,0.,0.)
        runtime.command_at = 999.9
        runtime.last_sent = False
        runtime._traffic_paused = False
        runtime._pause_source = ''
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.1, 0., 0.), (.2, 0., 0.), (.3, 0., 0.)]
        runtime._ready = lambda:True
        runtime._ready_reasons = lambda:[]
        runtime._revoke = Mock()
        runtime.base = types.SimpleNamespace(publish=Mock())
        message_module = types.ModuleType('geometry_msgs.msg')
        message_module.Twist = type('Twist',(),{})
        with patch.dict('sys.modules',{'geometry_msgs':types.ModuleType('geometry_msgs'),
                                       'geometry_msgs.msg':message_module}), \
                patch('carapp.core.navigation_runtime.time.monotonic',return_value=1000.):
            runtime._drive()
        runtime._revoke.assert_not_called()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertTrue(runtime._traffic_paused)
        self.assertEqual(runtime._pause_source, 'recovery')
        self.assertEqual(runtime._resume_target, (.3, 0., 0.))
        runtime.base.publish.assert_called_once()
        self.assertIn('恢复后沿剩余路线继续', runtime.detail)

        # The cancellation acknowledgement belongs to our deliberate pause.
        # A fresh heartbeat for the same unrevoked epoch can now rebuild the
        # Nav2 goal from the retained remaining path.
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime._navigation_accept_pending = False
        runtime.lease = dict(at=1000.,expires=1002.,allow=True,epoch=3)
        runtime._check_road = Mock()
        runtime._navigate = Mock()
        runtime._pose = lambda:(0.,0.,0.)
        runtime._resume_motion(1001.)
        runtime._check_road.assert_called_once()
        request, points = runtime._check_road.call_args.args
        self.assertTrue(request['internal_resume'])
        self.assertEqual(points[0], (0., 0., 0.))
        self.assertEqual(points[-1], (.3, 0., 0.))
        self.assertFalse(runtime._traffic_paused)

    def test_localized_failure_pauses_instead_of_revoking_the_goal(self):
        runtime = self.runtime()
        runtime.goal_state = 'navigating'
        runtime.goal_handle = Mock()
        runtime.goal_handle.cancel_goal_async.return_value = object()
        runtime.cancel_future = None
        runtime.goal_epoch = 4
        runtime.revoked_epoch = 3
        runtime.lease = dict(at=1000.,expires=1002.,allow=True,epoch=4)
        runtime.command = (.06,0.,0.)
        runtime.command_at = 1000.
        runtime.last_sent = False
        runtime._traffic_paused = False
        runtime._pause_source = ''
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.3, 0., 0.)]
        runtime._ready = lambda:False
        runtime._ready_reasons = lambda:['localized']
        runtime._revoke = Mock()
        runtime.base = types.SimpleNamespace(publish=Mock())
        message_module = types.ModuleType('geometry_msgs.msg')
        message_module.Twist = type('Twist',(),{})
        with patch.dict('sys.modules',{'geometry_msgs':types.ModuleType('geometry_msgs'),
                                       'geometry_msgs.msg':message_module}), \
                patch('carapp.core.navigation_runtime.time.monotonic',return_value=1000.):
            runtime._drive()
        runtime._revoke.assert_not_called()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertEqual(runtime._pause_source, 'recovery')
        self.assertIn('localized', runtime.detail)
        self.assertEqual(runtime._resume_path,
                         [(0., 0., 0.), (.3, 0., 0.)])

    def test_sustained_path_deviation_pauses_and_reattaches_to_route(self):
        runtime = self.runtime()
        runtime.path = [(0., 0., 0.), (1., 0., 0.)]
        runtime._deviation_since = 0.
        runtime._pause_motion = Mock()
        runtime._pose = lambda: (0., .05, 0.)
        self.assertFalse(runtime._hold_if_off_path(100.))
        self.assertEqual(runtime._deviation_since, 0.)

        runtime._pose = lambda: (0., .11, 0.)
        self.assertFalse(runtime._hold_if_off_path(100.))
        self.assertEqual(runtime._deviation_since, 100.)
        self.assertFalse(runtime._hold_if_off_path(100.2))
        self.assertTrue(runtime._hold_if_off_path(100.5))
        runtime._pause_motion.assert_called_once()
        detail, source = runtime._pause_motion.call_args.args
        self.assertEqual(source, 'deviation')
        self.assertIn('偏离既定路线', detail)

    def test_hard_path_deviation_stops_immediately(self):
        runtime = self.runtime()
        runtime.path = [(0., 0., 0.), (1., 0., 0.)]
        runtime._deviation_since = 0.
        runtime._pose = lambda: (0., .17, 0.)
        runtime._pause_motion = Mock()
        self.assertTrue(runtime._hold_if_off_path(100.))
        runtime._pause_motion.assert_called_once()

    def test_red_light_wait_does_not_abort_when_the_heartbeat_expires(self):
        runtime = self.runtime()
        runtime.goal_state = 'paused'
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime.goal_epoch = 4
        runtime.revoked_epoch = 3
        runtime.lease = dict(at=1000., expires=1001., allow=True, epoch=4,
                             paused=True, traffic_enabled=True,
                             pause_reason='正前方红灯')
        runtime._traffic_paused = True
        runtime._pause_source = 'traffic'
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.3, 0., 0.)]
        runtime._ready = lambda:True
        runtime._ready_reasons = lambda:[]
        runtime._revoke = Mock()
        runtime._zero = Mock()
        message_module = types.ModuleType('geometry_msgs.msg')
        message_module.Twist = type('Twist',(),{})
        with patch.dict('sys.modules',{'geometry_msgs':types.ModuleType('geometry_msgs'),
                                       'geometry_msgs.msg':message_module}), \
                patch('carapp.core.navigation_runtime.time.monotonic',return_value=1002.):
            runtime._drive()
        runtime._revoke.assert_not_called()
        runtime._zero.assert_called_once()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertEqual(runtime._resume_target, (.3, 0., 0.))
        self.assertIn('控制租约暂不可用', runtime.detail)

    def test_expired_lease_during_resume_costmap_check_stays_recoverable(self):
        runtime = self.runtime()
        runtime.goal_state = 'paused'
        runtime.goal_handle = None
        runtime.cancel_future = None
        runtime.goal_epoch = 4
        runtime.revoked_epoch = 3
        runtime.lease = dict(at=1000., expires=1001., allow=True, epoch=4)
        runtime._traffic_paused = False
        runtime._pause_source = ''
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.3, 0., 0.)]
        runtime._revoke = Mock()
        runtime._zero = Mock()
        runtime._reply = Mock()
        runtime._road_check_failed(
            dict(internal_resume=True),
            RuntimeError('路径验证期间控制许可失效'))
        runtime._revoke.assert_not_called()
        runtime._zero.assert_called_once()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertTrue(runtime._traffic_paused)
        self.assertEqual(runtime._pause_source, 'recovery')
        self.assertEqual(runtime._resume_target, (.3, 0., 0.))

    def test_pose_change_during_resume_costmap_check_stays_recoverable(self):
        runtime = self.runtime()
        runtime.goal_state = 'joint_resuming'
        runtime.goal_handle = Mock()
        runtime.cancel_future = None
        runtime.goal_epoch = 4
        runtime.revoked_epoch = 3
        runtime.lease = dict(at=1000., expires=1001., allow=True, epoch=4)
        runtime._traffic_paused = False
        runtime._pause_source = ''
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.3, 0., 0.)]
        runtime._revoke = Mock()
        runtime._zero = Mock()
        runtime._reply = Mock()
        runtime._road_check_failed(
            dict(internal_resume=True),
            RuntimeError('验证期间位置变化，请重新规划'))
        runtime._revoke.assert_not_called()
        runtime._zero.assert_called_once()
        self.assertEqual(runtime.goal_state, 'paused')
        self.assertTrue(runtime._traffic_paused)
        self.assertEqual(runtime._pause_source, 'recovery')
        self.assertEqual(runtime._resume_target, (.3, 0., 0.))

    def test_heartbeat_gap_does_not_retire_a_recoverable_navigation_owner(self):
        runtime = self.runtime()
        runtime.lease = dict(at=100., expires=102., allow=False, epoch=4)
        runtime.goal_state = 'paused'
        self.assertFalse(runtime._owner_idle_expired(191.))
        runtime.goal_state = 'succeeded'
        self.assertTrue(runtime._owner_idle_expired(191.))

    def test_explicit_disallow_still_terminates_a_recovery_pause(self):
        runtime = self.runtime()
        runtime.goal_state = 'paused'
        runtime.goal_epoch = 4
        runtime.revoked_epoch = 3
        runtime.lease = dict(at=1000.,expires=1002.,allow=False,epoch=4)
        runtime._traffic_paused = True
        runtime._pause_source = 'recovery'
        runtime._resume_target = (.3, 0., 0.)
        runtime._resume_path = [(0., 0., 0.), (.3, 0., 0.)]
        runtime._ready = lambda:True
        runtime._ready_reasons = lambda:[]
        runtime._revoke = Mock()
        runtime._zero = lambda:None
        runtime._check_road = Mock()
        runtime._resume_motion(1001.)
        runtime._revoke.assert_called_once()
        runtime._check_road.assert_not_called()

    def test_hung_lifecycle_call_is_retried_so_readiness_recovers(self):
        runtime = self.runtime()
        requests = []
        answered = []

        def call_async(request):
            requests.append(request)
            return types.SimpleNamespace(done=lambda: False,
                                         add_done_callback=answered.append)

        client = types.SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)
        runtime.lifecycle = dict(map_server=client)
        runtime.lifecycle_state = {}
        runtime.lifecycle_futures = dict(map_server=(types.SimpleNamespace(done=lambda: False), 100.))
        services = types.ModuleType('lifecycle_msgs.srv')
        services.GetState = types.SimpleNamespace(Request=lambda: object())
        with patch.dict('sys.modules', {'lifecycle_msgs': types.ModuleType('lifecycle_msgs'),
                                       'lifecycle_msgs.srv': services}), \
                patch('carapp.core.navigation_runtime.time.monotonic', return_value=103.):
            runtime._lifecycle_check()
        self.assertEqual(len(requests), 1, 'a lost GetState call must be retried after its deadline')
        self.assertEqual(len(answered), 1)
        fresh = runtime.lifecycle_futures['map_server']
        runtime.lifecycle_futures['map_server'] = (fresh[0], 102.5)
        with patch.dict('sys.modules', {'lifecycle_msgs': types.ModuleType('lifecycle_msgs'),
                                       'lifecycle_msgs.srv': services}), \
                patch('carapp.core.navigation_runtime.time.monotonic', return_value=103.):
            runtime._lifecycle_check()
        self.assertEqual(len(requests), 1, 'a call still within its deadline must not be duplicated')

        runtime.lifecycle = dict(map_server=types.SimpleNamespace(service_is_ready=lambda: False))
        with patch.dict('sys.modules', {'lifecycle_msgs': types.ModuleType('lifecycle_msgs'),
                                       'lifecycle_msgs.srv': services}), \
                patch('carapp.core.navigation_runtime.time.monotonic', return_value=200.):
            runtime._lifecycle_check()
        self.assertEqual(runtime.lifecycle_state['map_server'], (0, 200.))

    def test_ready_reasons_names_the_term_that_is_not_ready(self):
        runtime = self.runtime()
        runtime.launch = types.SimpleNamespace(poll=lambda: None)
        runtime.lifecycle_names = ('amcl',)
        runtime.lifecycle_state = dict(amcl=(3, 999.))
        runtime.scan_at = runtime.odom_at = 1000.
        runtime.planner = types.SimpleNamespace(server_is_ready=lambda: True)
        runtime.navigator = types.SimpleNamespace(server_is_ready=lambda: True)
        with patch('carapp.core.navigation_runtime.time.monotonic', return_value=1000.):
            self.assertEqual(runtime._ready_reasons(), [])
            runtime.lifecycle_state = dict(amcl=(1, 999.))
            self.assertEqual(runtime._ready_reasons(), ['lifecycle:amcl'])
            runtime.lifecycle_state = dict(amcl=(3, 999.))
            runtime.planner = types.SimpleNamespace(server_is_ready=lambda: False)
            self.assertEqual(runtime._ready_reasons(), ['planner'])

    def test_drive_failure_detail_names_the_concrete_blockers(self):
        runtime = self.runtime()
        runtime.goal_epoch = 3
        runtime.revoked_epoch = 2
        runtime.lease = dict(allow=True, epoch=3, expires=1001.)
        runtime._ready_reasons = lambda: ['scan']
        self.assertEqual(runtime._drive_blockers(1000.), ['scan'])
        self.assertIn('（scan）', runtime._drive_failure_detail(1000.))

        runtime.lease = dict(allow=False, epoch=2, expires=999.)
        self.assertEqual(runtime._drive_blockers(1000.),
                         ['lease_disallow', 'lease_epoch', 'lease_expired', 'scan'])


if __name__ == '__main__':
    unittest.main()
