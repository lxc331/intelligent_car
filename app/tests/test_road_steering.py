"""Offline steering geometry, predictive damping and private smoother routing."""
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.navigation_config import LAUNCH_SOURCE
from carapp.core.navigation_runtime import NavigationRuntime
from carapp.core.road_steering import lookahead_target, predict_return, straight_section
from carapp.core.road_tracking import RoadTracking
from carapp.core.route_speed import RouteBends


LINE = [(i / 20., 0., 0.) for i in range(41)]


class SteeringGeometryTests(unittest.TestCase):
    def test_speed_table_and_short_preview_before_bends(self):
        for speed, target in ((.02, .14), (.10, .14), (.15, .16), (.20, .17),
                              (.25, .18), (.35, .20)):
            with self.subTest(speed=speed):
                self.assertEqual(lookahead_target(speed, 1.), target)
                self.assertEqual(lookahead_target(speed, 0.), .14)
                samples = [lookahead_target(speed, i / 100.) for i in range(45)]
                self.assertEqual(samples, sorted(samples))
                self.assertTrue(all(b-a < .0101 for a, b in zip(samples, samples[1:])))

    def test_outward_heading_shortens_preview_before_original_alignment_guard(self):
        for side in (-1, 1):
            self.assertEqual(lookahead_target(.35, 1., side*.04, side*.10), .14)
            self.assertEqual(lookahead_target(.35, 1., side*.04, -side*.10), .20)
            road = RoadTracking()
            road.begin(moving=True)
            road._preview.confirmed = road._preview.applied = .20
            command = (.25, 0., -side*.25)
            # 20 cm sees ~35°, but the original 14 cm sees ~47°.
            pose = (.25, .08*side, side*math.radians(12.))
            self.assertEqual(road.filter_command(LINE, 5, pose, command), (0., 0., command[2]))
            self.assertEqual(road.target, .14)

    def test_connector_bend_goal_and_early_rounding_keep_short_preview(self):
        bends = RouteBends(LINE, '?' * 4 + 'S' * 16 + 'R' * 8 + 'S' * 12)
        for i in (0, 3, 17, 20, 25, 28, 38, 40):
            self.assertIsNone(straight_section(bends, i, LINE[i]), i)
        self.assertAlmostEqual(straight_section(bends, 10, LINE[10])[0], .45)
        self.assertAlmostEqual(straight_section(bends, 30, LINE[30])[0], .50)
        kink = RouteBends([(0., 0.), (.1, 0.), (.2, 0.), (.2, 1.)], 'SSS')
        self.assertIsNone(straight_section(kink, 1, (.1, .01, 0.)))
        self.assertEqual(lookahead_target(.35, straight_section(kink, 0, LINE[0])[0]), .15)

    def test_signed_errors_use_local_leg_in_either_direction(self):
        points = LINE + list(reversed(LINE))
        bends = RouteBends(points, 'S' * (len(points)-1))
        pose = (.3, .02, .04)
        _, offset, heading = straight_section(bends, 6, pose)
        self.assertAlmostEqual(offset, .02)
        self.assertAlmostEqual(heading, .04)
        _, offset, heading = straight_section(bends, 75, (.3, .02, -math.pi+.04))
        self.assertAlmostEqual(offset, -.02)
        self.assertAlmostEqual(heading, .04)
        self.assertIsNotNone(straight_section(bends, 40, (2., 0., math.pi)))

    def test_unwind_both_sides_before_crossing_but_preserve_countersteer(self):
        for side in (-1., 1.):
            turn = -.30 * side
            # At 2 cm offset and closing fast, continuing to turn would overshoot.
            self.assertEqual(predict_return(.25, turn, .25, -.25*side,
                                            .02*side, -.08*side, .18), 0.)
            partial = predict_return(.25, turn, .25, -.10*side, .02*side, -.02*side, .18)
            self.assertGreater(partial * turn, 0.)
            self.assertLess(abs(partial), abs(turn))
            for v, rate in ((0., -.25*side), (.25, .20*side), (.25, 0.), (.25, math.nan)):
                self.assertEqual(predict_return(.25, turn, v, rate, .02*side, -.08*side, .18), turn)
            self.assertEqual(predict_return(.25, 0., .25, -.25*side, .02*side, -.08*side, .18), 0.)


def twist(v=0., w=0.):
    return NS(linear=NS(x=v, y=0.), angular=NS(z=w))


class SmootherInputTests(unittest.TestCase):
    def setUp(self):
        r = self.r = NavigationRuntime.__new__(NavigationRuntime)
        r._road_tracking = RoadTracking()
        r._road_tracking.begin(moving=True)
        r._resume_path = LINE
        r._route_bends = RouteBends(LINE, 'S' * 40)
        r._joint_route_index = 5
        r._pose = lambda: (.25, .02, -.08)
        r.speed = .25
        r.quitting = False
        r.goal_epoch, r.revoked_epoch = 3, 2
        r.goal_state, r.goal_handle = 'navigating', Mock()
        r.lease = dict(epoch=3, expires=11., allow=True)
        r._smoother_input, r.base, r._revoke = Mock(), Mock(), Mock()
        r.node = Mock()
        r.node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
        self.now = 10.
        for context in (patch.dict('sys.modules', {'geometry_msgs.msg': NS(Twist=twist)}),
                        patch('time.monotonic', side_effect=lambda: self.now)):
            context.start()
            self.addCleanup(context.stop)
        self.feed()

    def feed(self, age=0., rate=-.25):
        stamp = NS(sec=9, nanosec=round((1.-age) * 1e9)) if age else NS(sec=10, nanosec=0)
        self.r._odom(NS(header=NS(stamp=stamp), twist=NS(twist=twist(.25, rate))))

    def send(self, v=.25, w=-.30):
        self.r._pursuit(twist(v, w))
        self.r.base.publish.assert_not_called()
        msg = self.r._smoother_input.publish.call_args.args[0]
        return msg.linear.x, msg.angular.z

    def test_only_fresh_timestamped_odometry_shapes_the_smoother_input(self):
        self.assertEqual(self.send(), (.25, 0.))
        self.assertEqual(self.r._road_tracking.target, .18)
        self.now += .16
        self.assertEqual(self.send(), (.25, -.30))
        self.feed(.16)
        self.assertEqual(self.send(), (.25, -.30))
        self.feed(rate=math.nan)
        self.assertEqual(self.send(), (.25, -.30))
        self.feed()
        self.r._road_tracking.begin(moving=True)
        self.assertEqual(self.send(), (.25, -.30))

    def test_bend_rotation_waiting_and_handoff_do_not_run_straight_prediction(self):
        r = self.r
        self.assertEqual(self.send(0., .30), (0., .30))
        self.assertEqual(self.send(0., 0.), (0., 0.))
        r._route_bends = RouteBends(LINE, 'L' * 40)
        self.assertEqual(self.send(), (.25, -.30))
        self.assertEqual(r._road_tracking.target, .14)
        r._route_bends = RouteBends(LINE)
        r.goal_state = 'joint_resuming'
        self.assertEqual(self.send(), (.25, -.30))
        for state in ('joint_avoid', 'paused', 'accepted', 'canceled'):
            r.goal_state = state
            self.assertEqual(self.send(), (0., 0.))
        r.goal_state = 'navigating'
        r.lease['paused'] = True
        self.assertEqual(self.send(), (0., 0.))
        r.lease['paused'] = False
        self.assertEqual(self.send(w=math.nan), (0., 0.))
        r._revoke.assert_called_once()
        r.lease['expires'] = 9.
        self.assertEqual(self.send(), (0., 0.))

    def test_private_hop_is_only_on_sandbox_controller_output(self):
        modules = {'launch': NS(LaunchDescription=lambda nodes: nodes),
                   'launch_ros.actions': NS(Node=NS)}
        with patch.dict('sys.modules', modules):
            namespace = dict(__file__='/tmp/carapp_nav_test/navigation.launch.py')
            exec(LAUNCH_SOURCE, namespace)
            for road in (True, False):
                with patch('os.path.isfile', return_value=road):
                    nodes = namespace['generate_launch_description']()
                remap = {node.name: dict(node.remappings) for node in nodes if hasattr(node, 'remappings')}
                raw = '/carapp_nav_test/raw_cmd_vel'
                pursuit = '/carapp_nav_test/pursuit_cmd_vel'
                self.assertEqual(remap['controller_server']['cmd_vel'], pursuit if road else raw)
                self.assertEqual(remap['behavior_server']['cmd_vel'], raw)
                self.assertEqual(remap['velocity_smoother']['cmd_vel'], raw)
                self.assertEqual(remap['velocity_smoother']['cmd_vel_smoothed'],
                                 '/carapp_nav_test/smoothed_cmd_vel')
