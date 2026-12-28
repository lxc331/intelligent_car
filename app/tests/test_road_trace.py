"""Offline verification of the last control hop, including interrupted runs."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from carapp.core.navigation_runtime import NavigationRuntime
from carapp.core.road_trace import RoadTrace
from carapp.core.road_tracking import RoadTracking
from carapp.core.route_speed import RouteBends, SpeedRamp


def twist(v=0., w=0.):
    return NS(linear=NS(x=v, y=0.), angular=NS(z=w))


class RoadTraceTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        r = self.r = NavigationRuntime.__new__(NavigationRuntime)
        r._road_trace = self.trace = RoadTrace(Path(folder.name))
        r._road_tracking = RoadTracking()
        r._resume_path = r.path = tuple((i*.05, 0., 0.) for i in range(20))
        r._route_bends = RouteBends(r.path, 'L'*19)
        r._speed_ramp = SpeedRamp()
        r._joint_route_index = 0
        r._joint_limit = r.cancel_future = None
        r.goal_state, r.goal_handle = 'navigating', Mock()
        r.goal_epoch, r.revoked_epoch = 2, 1
        r.lease = dict(epoch=2, allow=True, expires=100.)
        r._traffic_paused = r.quitting = r.last_sent = False
        r.speed = .20
        r.base, r._smoother_input = Mock(), Mock()
        r._ready = lambda: True
        self.yaw, self.now = 0., 1.
        r._pose = lambda: (.1, 0., math.radians(self.yaw))
        for context in (patch.dict('sys.modules', {'geometry_msgs.msg': NS(Twist=twist)}),
                        patch('time.monotonic', side_effect=lambda: self.now)):
            context.start()
            self.addCleanup(context.stop)

    def send(self, angle, v=.15, w=.42):
        self.now += .05
        self.yaw = angle
        self.r._pursuit(twist(v, w))
        self.r._velocity(twist(v, w))
        self.r._drive()
        output = self.r.base.publish.call_args.args[0]
        return output.linear.x, output.angular.z

    def test_trace_distinguishes_alignment_stale_input_and_traffic_hold(self):
        actual = [self.send(-31.6), self.send(-46.), self.send(-10.),
                  self.send(-8., 0., .2), self.send(0., 0., 0.)]
        self.assertAlmostEqual(actual[0][0], .060, delta=.001)
        self.assertEqual(actual[1:3], [(0., .42)] * 2)
        self.now += .40
        self.r._drive()
        self.r.lease.update(traffic_enabled=True, traffic_speed_limit=.08)
        self.assertAlmostEqual(self.send(0.)[0], .08)
        self.r.lease.update(paused=True, pause_reason='红灯')
        self.r._drive()
        self.assertEqual(self.r.base.publish.call_args.args[0].linear.x, 0.)
        self.assertFalse(self.trace.path.exists())
        self.trace.flush()
        rows = [json.loads(line) for line in self.trace.path.read_text(encoding='utf-8').splitlines()]
        self.assertEqual([row['reason'] for row in rows],
                         ['curvature', 'align', 'align', 'rotate', 'upstream_zero',
                          'command_timeout', 'follow', 'traffic'])
        self.assertEqual(rows[-1]['detail'], '红灯')
        self.assertEqual(rows[0]['pursuit'], [.15, .42])
        self.assertAlmostEqual(rows[0]['error_deg'], 31.6)
        self.assertEqual([tuple(row['sent']) for row in rows[:5]], actual)

    def test_rotation_and_failed_writes_do_not_break_control(self):
        self.trace.max_bytes = 500
        for _ in range(6):
            self.send(-20.)
            self.trace.flush()
        self.assertTrue(self.trace.path.with_suffix('.jsonl.1').is_file())
        with patch.object(Path, 'open', side_effect=OSError('disk full')):
            self.send(-20.)
            self.trace.flush()
        self.assertFalse(self.trace.pending)
        self.assertGreater(self.send(-20.)[0], 0.)
        for _ in range(50):
            self.trace.stop('timeout')
        self.assertEqual(len(self.trace.pending), 2)
