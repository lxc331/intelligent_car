"""Vendor lidar adapter, transport failure and cancellation tests; no vehicle access."""
import copy
import math
import time
import types
import unittest
from carapp.config import DEFAULTS
from carapp.core.cruise import CruisePolicy,CruiseRunner,CruiseSettings,LaserMonitor
from carapp.features.base import AppContext
from carapp.model.state import CarState


def scan_message(ranges=None,sequence=1):
    return dict(header=dict(frame_id="lidar_frame",stamp=dict(sec=100,nanosec=sequence)),
                angle_min=0.,angle_increment=math.tau/400,range_min=.1,range_max=10.,
                ranges=ranges if ranges is not None else [4.]*400)


def scan(now=100.,sequence=1,left=4.,right=4.,target=None):
    message=scan_message(sequence=sequence)
    message['ranges'][10]=left;message['ranges'][390]=right
    if target:message['ranges'][target[0]]=target[1]
    monitor=LaserMonitor();monitor.update(message,now)
    return dict(monitor.snapshot(),sequence=sequence)


class LaserTests(unittest.TestCase):
    def test_raw_order_null_and_far_points_are_not_interpolated_or_projected(self):
        message=scan_message();message['ranges'][8]=None;message['ranges'][22]=.5
        monitor=LaserMonitor();monitor.update(message,20.)
        result=monitor.snapshot()
        self.assertIsInstance(result['ranges'],tuple)
        self.assertIsNone(result['ranges'][8]);self.assertEqual(result['ranges'][22],.5)
        self.assertEqual(result['left'],.5);self.assertNotIn('visibility_rays',result)
        self.assertNotIn('straight_corridor',result)

    def test_nonfinite_zero_negative_and_out_of_range_points_are_not_free(self):
        for invalid in (None,math.inf,-math.inf,math.nan,0.,-1.,15.):
            monitor=LaserMonitor();monitor.update(scan_message([invalid]*400),20.)
            self.assertTrue(all(value is None for value in monitor.snapshot()['ranges']))
            result=CruisePolicy().decide(monitor.snapshot(),CruiseSettings(),20.)
            self.assertEqual(result[:2],(0.,0.));self.assertTrue(result[3])

    def test_positive_below_minimum_remains_a_close_reading(self):
        message=scan_message();message['ranges'][10]=.05
        monitor=LaserMonitor();monitor.update(message,20.)
        self.assertEqual(monitor.snapshot()['ranges'][10],.05)

    def test_repeated_timestamp_does_not_refresh_receipt_or_sequence(self):
        monitor=LaserMonitor();message=scan_message()
        self.assertTrue(monitor.update(message,20.));self.assertFalse(monitor.update(message,22.))
        self.assertEqual(monitor.snapshot()['received_at'],20.)
        policy = CruisePolicy()
        self.assertFalse(policy.decide(monitor.snapshot(),CruiseSettings(),22.)[3])
        self.assertTrue(policy.waiting_for_scan)

    def test_partial_bad_frame_or_negative_increment_is_rejected(self):
        for message in ({},scan_message([1.]*30),dict(scan_message(),angle_increment=0.),
                        dict(scan_message(),angle_increment=-.01),
                        dict(scan_message(),header=dict(frame_id='wrong',stamp=dict(sec=1,nanosec=1)))):
            monitor=LaserMonitor();monitor.update(message,20.);self.assertTrue(monitor.snapshot()['error'])

    def test_front_left_right_sectors_ignore_the_rear(self):
        message=scan_message()
        increment=message['angle_increment']
        message['ranges'][0]=.72
        message['ranges'][round(math.radians(70.)/increment)]=.21
        message['ranges'][round(math.radians(290.)/increment)]=.32
        message['ranges'][200]=.05
        monitor=LaserMonitor();monitor.update(message,20.)
        result=monitor.snapshot()
        self.assertAlmostEqual(result['front_distance'],.72)
        self.assertAlmostEqual(result['left_side_distance'],.21)
        self.assertAlmostEqual(result['right_side_distance'],.32)

    def test_joint_avoidance_uses_only_the_center_30_degree_sector(self):
        message=scan_message()
        increment=message['angle_increment']
        message['ranges'][round(math.radians(20.)/increment)]=.20
        message['ranges'][round(math.radians(5.)/increment)]=.50
        monitor=LaserMonitor();monitor.update(message,20.)
        result=monitor.snapshot()
        self.assertAlmostEqual(result['front_distance'],.20)
        self.assertAlmostEqual(result['joint_front_distance'],.50)


class PolicyTests(unittest.TestCase):
    def test_single_distance_and_vendor_parameter_ranges(self):
        for distance in (.3,.6,1.5):self.assertEqual(CruiseSettings(distance).detection_distance,distance)
        for args in ({'detection_distance':.29},{'detection_distance':1.51},{'detection_distance':math.nan},
                     {'speed':0.},{'speed':.16},{'scan_angle':91.},{'mode':'invalid'}):
            with self.assertRaises(ValueError):CruiseSettings(**args)
        self.assertNotIn('side_distance',CruiseSettings().__dict__)

    def test_avoidance_uses_vendor_forward_and_turn_formula(self):
        settings=CruiseSettings(.6,.06)
        self.assertEqual(CruisePolicy().decide(scan(),settings,100.)[:2],(.06,0.))
        self.assertEqual(CruisePolicy().decide(scan(left=.4),settings,100.)[:2],(.01,-.36))
        self.assertEqual(CruisePolicy().decide(scan(right=.4),settings,100.)[:2],(.01,.36))
        self.assertEqual(CruisePolicy().decide(scan(left=.4,right=.4),settings,100.)[:2],(.01,.36))

    def test_vendor_timed_turn_is_held_until_next_sensor_frame_after_deadline(self):
        policy=CruisePolicy();settings=CruiseSettings()
        result=policy.decide(scan(left=.4),settings,100.)
        self.assertEqual(policy.decide(scan(now=100.2,sequence=2),settings,100.2)[:2],result[:2])
        deadline=policy.algorithm.timestamp
        repeated=scan(now=deadline-.1,sequence=3)
        self.assertEqual(policy.decide(repeated,settings,deadline-.1)[:2],result[:2])
        self.assertEqual(policy.decide(repeated,settings,deadline+.1)[:2],result[:2])
        self.assertEqual(policy.decide(scan(now=deadline+.2,sequence=4),settings,deadline+.2)[:2],(.06,0.))

    def test_no_custom_rear_geometry_gate_or_twenty_second_timeout(self):
        policy=CruisePolicy();settings=CruiseSettings()
        message=scan_message();message['ranges'][200]=.05
        monitor=LaserMonitor();monitor.update(message,100.)
        self.assertEqual(policy.decide(monitor.snapshot(),settings,100.)[:2],(.06,0.))
        self.assertFalse(policy.decide(scan(now=135.,sequence=2),settings,135.)[3])

    def test_avoid_front_sector_is_exactly_sixty_degrees(self):
        policy=CruisePolicy();settings=CruiseSettings()
        message=scan_message()
        message['ranges'][round(math.radians(40.)/message['angle_increment'])]=.40
        monitor=LaserMonitor();monitor.update(message,100.)
        self.assertEqual(policy.decide(monitor.snapshot(),settings,100.)[:2],(.06,0.))

        message=scan_message(sequence=2)
        message['ranges'][round(math.radians(20.)/message['angle_increment'])]=.40
        monitor.update(message,100.1)
        self.assertEqual(policy.decide(monitor.snapshot(),settings,100.1)[:2],(.01,-.36))

    def test_side_safety_stops_below_fifteen_centimetres_and_ignores_rear(self):
        settings=CruiseSettings()
        for key,text in ((78,'左'),(322,'右')):
            message=scan_message()
            message['ranges'][key]=.149
            monitor=LaserMonitor();monitor.update(message,100.)
            result=CruisePolicy().decide(monitor.snapshot(),settings,100.)
            self.assertEqual(result[:2],(0.,0.))
            self.assertIn(text+"侧过近",result[2])

        message=scan_message();message['ranges'][78]=.15
        monitor=LaserMonitor();monitor.update(message,100.)
        self.assertEqual(CruisePolicy().decide(monitor.snapshot(),settings,100.)[:2],(.06,0.))

        message=scan_message(sequence=2);message['ranges'][200]=.05
        monitor.update(message,100.1)
        self.assertEqual(CruisePolicy().decide(monitor.snapshot(),settings,100.1)[:2],(.06,0.))

    def test_follow_moves_forward_and_backward_guard_only_rotates(self):
        forward=CruisePolicy().decide(scan(target=(25,.45)),CruiseSettings(mode='follow'),100.)
        backward=CruisePolicy().decide(scan(target=(25,.1)),CruiseSettings(mode='follow'),100.)
        guard=CruisePolicy().decide(scan(target=(25,.45)),CruiseSettings(mode='guard'),100.)
        self.assertGreater(forward[0],0.);self.assertLess(backward[0],0.)
        self.assertEqual(guard[0],0.);self.assertGreater(guard[1],0.)

    def test_follow_and_guard_stop_when_nearest_target_is_outside_range(self):
        for mode in ('follow','guard'):
            self.assertEqual(CruisePolicy().decide(scan(left=.6),CruiseSettings(mode=mode),100.)[:2],(0.,0.))

    def test_follow_fixed_vendor_distance_deadband_is_preserved(self):
        result=CruisePolicy().decide(scan(target=(0,.2)),CruiseSettings(mode='follow'),100.)
        self.assertEqual(result[:2],(0.,0.))

    def test_repeated_frame_does_not_advance_pid_or_timestamp(self):
        policy=CruisePolicy();settings=CruiseSettings(mode='follow')
        sample=scan(target=(25,.45));first=policy.decide(sample,settings,100.)
        last_time=policy.algorithm.pid_dist.last_time
        self.assertEqual(policy.decide(sample,settings,100.1),first)
        self.assertEqual(policy.algorithm.pid_dist.last_time,last_time)

    def test_lost_scan_pauses_even_during_a_vendor_turn(self):
        policy=CruisePolicy();settings=CruiseSettings()
        sample=scan(left=.4);policy.decide(sample,settings,100.)
        result=policy.decide(sample,settings,101.)
        self.assertEqual(result[:2],(0.,0.));self.assertFalse(result[3])
        self.assertTrue(policy.waiting_for_scan)
        resumed=policy.decide(scan(now=101.1,sequence=2),settings,101.1)
        self.assertEqual(resumed[:2],(.06,0.));self.assertFalse(resumed[3])
        self.assertFalse(policy.waiting_for_scan)

    def test_diagnostics_identify_the_actual_decision_frame_and_mode(self):
        policy=CruisePolicy();sample=scan(sequence=7,target=(25,.45))
        policy.decide(sample,CruiseSettings(mode='guard'),100.)
        self.assertEqual(policy.diagnostics['scan_sequence'],7)
        self.assertEqual(policy.diagnostics['mode'],'guard')
        self.assertEqual(policy.diagnostics['target_distance'],.45)
        self.assertIs(policy.last_scan,sample)


def traffic_stub(**state):
    """红绿灯联锁替身：拿到 guard_motion/guard_twist 的真实接口，状态可改。"""
    box = dict(enabled=True, blocked=False, reason="未见红灯，可行驶")
    box.update(state)
    stub = types.SimpleNamespace()
    stub.snapshot = lambda: dict(box)
    stub.guard_motion = lambda publish: publish(box['blocked'])
    stub.guard_twist = lambda vx, vy, wz, publish, vehicle_id=None: publish(
        *((0., 0., 0.) if box['blocked'] else (vx, vy, wz)))
    stub.set_state = lambda **changes: box.update(changes)
    return stub


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.sent=[];self.now=100.
        self.app=types.SimpleNamespace(cfg=copy.deepcopy(DEFAULTS),state=CarState(),log=lambda text:None,
            bridge=types.SimpleNamespace(connected=True,publish=lambda topic,msg:self.sent.append(msg) or True))
        self.app.state.update(ws_connected=True,cam_connected=True)
        self.monitor=LaserMonitor();self.monitor.update(scan_message(),100.)
        self.runner=CruiseRunner(AppContext(self.app),self.monitor,clock=lambda:self.now)

    def tearDown(self):self.runner.stop()

    def test_scan_gap_pauses_and_resumes_without_restarting_session(self):
        self.runner.start(CruiseSettings());time.sleep(.03)
        self.assertTrue(any(m['linear']['x']>0 for m in self.sent))
        self.now=101.;time.sleep(.15);self.assertTrue(self.runner.running)
        self.assertFalse(self.runner.cancel.is_set())
        self.assertEqual(self.sent[-1]['linear']['x'],0.)
        self.now=102.;self.monitor.update(scan_message(sequence=2),102.)
        time.sleep(.12);self.assertTrue(self.runner.running)
        self.assertGreater(self.sent[-1]['linear']['x'],0.)

    def test_ros_and_publish_failures_cancel(self):
        for failure in ('ros','publish'):
            self.runner.running=True;self.runner.cancel.clear()
            self.app.state.update(ws_connected=failure!='ros',cam_connected=True)
            self.app.bridge.publish=lambda *args:failure!='publish'
            self.runner.step();self.assertFalse(self.runner.running)

    def test_camera_flag_change_does_not_cancel_running_cruise(self):
        # 画面只在 start() 用于录像就绪检查；运行中 cam_connected 抖动
        # （切车、画面租约切换）不该中断后台避障。
        self.runner.running=True;self.runner.cancel.clear()
        self.app.state.update(ws_connected=True,cam_connected=False)
        self.runner.step()
        self.assertTrue(self.runner.running)
        self.assertFalse(self.runner.cancel.is_set())
        self.assertTrue(self.sent,'巡航仍应继续下发底盘指令')

    def test_all_three_modes_publish_zero_lateral_and_stop_cleanly(self):
        for mode in ('avoid','follow','guard'):
            self.runner.configure(CruiseSettings(mode=mode))
            message=scan_message(sequence=3);message['ranges'][25]=.45
            self.monitor.update(message,100.);self.runner.running=True;self.runner.cancel.clear()
            self.runner.step();self.assertEqual(self.sent[-1]['linear']['y'],0.)
            if mode=='guard':self.assertEqual(self.sent[-1]['linear']['x'],0.)
            self.runner.stop();self.assertEqual(self.app.state.get('base_cmd'),(0.,0.))

    def test_reconfigure_while_running_stops_and_replaces_old_policy(self):
        self.runner.start(CruiseSettings());old=self.runner.policy
        self.runner.configure(CruiseSettings(mode='guard'))
        self.assertIsNot(self.runner.policy,old)
        self.assertEqual(self.runner.settings.mode,'guard')
        self.assertEqual(self.app.state.get('base_cmd'),(0.,0.))
        self.runner.stop();count=len(self.sent);time.sleep(.12);self.assertEqual(len(self.sent),count)

    def test_start_refuses_unready_camera_or_invalid_scan(self):
        self.app.state.update(cam_connected=False)
        with self.assertRaises(ValueError):self.runner.start(CruiseSettings())
        self.app.state.update(cam_connected=True);self.monitor.reset()
        with self.assertRaises(ValueError):self.runner.start(CruiseSettings())

    def test_scan_that_expires_during_calculation_never_reaches_transport(self):
        def slow(*args):self.now=101.;return .04,.15,'turn',False
        self.runner.policy.decide=slow;self.runner.running=True
        self.runner.step();self.assertTrue(self.runner.running)
        self.assertEqual(self.sent[-1]['linear']['x'],0.)

    def test_traffic_hold_stops_and_auto_resumes_on_a_fresh_frame(self):
        self.app.traffic_light=traffic_stub(blocked=True,reason="红灯停车")
        self.runner.gate.begin();self.runner.running=True;self.runner.cancel.clear()
        self.runner.step()
        self.assertEqual(self.sent[-1]['linear']['x'],0.)
        self.assertEqual(self.runner.gate.owner,'traffic_light')
        self.assertIn('红绿灯打断巡航',self.runner.phase)
        # 停车期间旧机动计时作废，放行后从新雷达重新起算。
        self.assertTrue(self.runner.policy.waiting_for_scan)
        self.app.traffic_light.set_state(blocked=False,reason="未见红灯，可行驶")
        self.now=101.;self.monitor.update(scan_message(sequence=9),101.)
        self.runner.step()
        self.assertGreater(self.sent[-1]['linear']['x'],0.)
        self.assertEqual(self.runner.gate.phase,'running')

    def test_released_hold_keeps_zero_until_a_new_frame_arrives(self):
        self.app.traffic_light=traffic_stub(blocked=True,reason="红灯停车")
        self.runner.gate.begin();self.runner.running=True;self.runner.cancel.clear()
        self.runner.step()
        self.app.traffic_light.set_state(blocked=False,reason="未见红灯，可行驶")
        self.now=120.                                   # 最后一帧停在 100 s
        self.runner.step()
        self.assertEqual(self.runner.gate.phase,'resuming')
        self.assertIn('雷达数据',self.runner.phase)   # 放行但数据还没到，不能动
        self.assertEqual(self.sent[-1]['linear']['x'],0.)
        self.monitor.update(scan_message(sequence=11),120.)
        self.runner.step()
        self.assertEqual(self.runner.gate.phase,'running')
        self.assertGreater(self.sent[-1]['linear']['x'],0.)

    def test_hold_added_from_another_thread_takes_effect_without_a_new_frame(self):
        # 会车/避障这类功能可能在自己的线程里申请打断，不必等雷达来新帧。
        import threading
        self.runner.gate.begin();self.runner.running=True;self.runner.cancel.clear()
        threading.Thread(target=self.runner.gate.request,
                         args=('meeting','对面来车，靠边等待',30)).start()
        for _ in range(50):
            if self.runner.gate.blocked:break
            time.sleep(.01)
        self.runner.step()
        self.assertEqual(self.sent[-1]['linear']['x'],0.)
        self.assertIn('会车打断巡航',self.runner.phase)


if __name__=='__main__':unittest.main()
