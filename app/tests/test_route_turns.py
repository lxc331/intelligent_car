"""Directed speed annotations, independent of path geometry and ROS."""
import math
from pathlib import Path
import unittest

from carapp.core.road_network import RoadNetwork, RoadNode, load_road_network
from carapp.core.navigation_map import load_navigation_map
from carapp.core.route_closure import closure_path
from carapp.core.route_speed import RouteBends, SpeedRamp, brake_span
from carapp.core.route_turns import turn_profile


class TurnProfileTests(unittest.TestCase):
    def test_active_map_all_directions_including_straight_manual_edges(self):
        path = Path(__file__).resolve().parents[1] / 'savedMap/sandbox_track_20261102/road_network.yaml'
        if not path.is_file():
            self.skipTest('缺少当前沙盘路网')
        graph = load_road_network(path)
        counts = dict(L=0, R=0, S=0)
        for a, b, _ in graph.edges():
            segment = graph.edge_points(a, b)
            tag = {'left': 'L', 'right': 'R', None: 'S'}[graph.turn(a, b)]
            counts[tag] += 1
            profile = turn_profile(graph, (a, b), (segment[0], segment[-1]), segment)
            self.assertEqual(profile, tag * (len(segment) - 1), (a, b))
            bends = RouteBends(segment, profile)
            self.assertEqual(bends.ahead(0.), None if tag == 'S' else 0.)
        # The revised map adds the straight 301 -> 247.
        self.assertEqual(counts, dict(L=18, R=13, S=46 if 301 in graph.nodes else 45))

    def test_smoothed_213_to_293_uses_only_the_last_straight_before_94(self):
        folder = Path(__file__).resolve().parents[1] / 'savedMap/sandbox_track_20261102'
        graph = load_road_network(folder / 'road_network.yaml')
        ids = (290, 213, 293, 94, 1)
        vertices = [graph.node(i).pose[:2] for i in ids]
        path = closure_path(graph, ids, load_navigation_map(folder / 'map.yaml').grid, .05)
        profile = turn_profile(graph, ids, vertices, path)
        self.assertRegex(profile, '^S+A+L+S+$')
        bends = RouteBends(path, profile)
        start, entry = [bends.stations[min(range(len(path)),
                        key=lambda j: math.dist(path[j][:2], point))] for point in vertices[1:3]]
        self.assertEqual(bends.speed_preview(start - .001), (None, None))
        ramp = SpeedRamp()
        for i, expected in enumerate((.20, .1875, .175, .1625, .15)):
            s = start + (entry - start) * i / 4
            bend, ratio = bends.speed_preview(s)
            self.assertAlmostEqual(ramp.limit(i * .25, .20, bend=bend, approach=ratio), expected)
        self.assertEqual(bends.speed_preview(entry + .1), (0., None))
        self.assertAlmostEqual(ramp.limit(1.05, .20), .16)

    def test_straight_labels_override_kinks_unknowns_keep_angle_detection(self):
        path = [(0., 0.), (.1, 0.), (.1, .1)]
        self.assertIsNone(RouteBends(path, 'SS').ahead(0.))
        for profile in (None, '??', '?S', 'S?'):
            self.assertAlmostEqual(RouteBends(path, profile).ahead(0.), .05)
        for invalid in (False, 'L', 'LLR', 'LX', ['L', 'R']):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                RouteBends(path, invalid)

    def test_approach_recovers_after_launch_and_yields_to_tighter_limits(self):
        ramp = SpeedRamp()
        ramp.limit(0., .20, approach=1., command=0.)
        self.assertAlmostEqual(ramp.limit(.05, .20, approach=.8, command=.20), .16)
        self.assertAlmostEqual(ramp.limit(.15, .20, approach=.5), .175)
        self.assertAlmostEqual(ramp.limit(.20, .20, approach=.4, cone=(.12, .1)), .12)
        self.assertAlmostEqual(ramp.limit(.25, .20, approach=.3, other=.08), .08)
        self.assertAlmostEqual(ramp.limit(.30, .20, approach=.2), .09)
        self.assertLessEqual(ramp.limit(.40, .10, approach=.1), .10)

    def test_repeated_node_uses_the_current_visit_and_directed_edge(self):
        graph = RoadNetwork([RoadNode(1, 0., 0., to=(2,), turns=((2, 'left'),)),
                             RoadNode(2, 1., 0., to=(1,), turns=((1, 'right'),))])
        ids = (1, 2, 1, 2)
        path = graph.dense_path(ids, step=.1)
        vertices = [graph.node(n).pose for n in ids]
        self.assertEqual(turn_profile(graph, ids, vertices, path), 'L'*10 + 'R'*10 + 'L'*10)
        self.assertEqual(turn_profile(graph, (1, 2, None, 2), vertices, path), 'L'*10 + '?'*20)
        self.assertIsNone(turn_profile(None, ids, vertices, path))
        self.assertIsNone(turn_profile(graph, None, vertices, path))
        self.assertIsNone(turn_profile(graph, (1, 99, 1, 99), vertices, path))
        self.assertIsNone(turn_profile(graph, (1, None, None, 2), vertices, path))
        self.assertIsNone(turn_profile(graph, ids, vertices, path[:2]))

    def test_manual_bend_approach_and_exit_never_force_motion(self):
        path = tuple((i/20., 0.) for i in range(41))
        bends = RouteBends(path, 'S'*20 + 'R'*6 + 'S'*14)
        self.assertAlmostEqual(bends.remaining(16, (.81, 0.)), .14)
        self.assertEqual(bends.ahead(1.30), 0.)
        self.assertIsNone(bends.ahead(1.36))
        ramp = SpeedRamp()
        self.assertIsNone(ramp.limit(0., .25, bend=brake_span(.25) + .01))
        self.assertAlmostEqual(ramp.limit(.05, .25, bend=brake_span(.25)/2),
                               math.sqrt((.25**2 + .15**2)/2))
        self.assertAlmostEqual(ramp.limit(.15, .25, bend=0.), .15)
        self.assertAlmostEqual(ramp.limit(.20, .25), .16)
        self.assertAlmostEqual(ramp.limit(.25, .25, other=.08), .08)
        self.assertAlmostEqual(ramp.limit(.30, .25, bend=0., other=.08), .08)
        self.assertAlmostEqual(ramp.limit(.35, .25, bend=0.), .09)
        self.assertAlmostEqual(ramp.limit(.40, .25, bend=0.), .10)

    def test_bend_and_cone_use_independent_ramps_at_020_cruise(self):
        from carapp.core.joint_avoidance import joint_approach
        ramp = SpeedRamp()
        self.assertAlmostEqual(brake_span(.20), .065)
        for i in range(5):
            v = .20 - .05*i/4
            t = 2*(.20 - v)*.065/(.20**2 - .15**2)
            remaining = .065 - (.20 + v)*t/2
            self.assertAlmostEqual(ramp.limit(t, .20, bend=remaining), v)
        for i in range(1, 6):
            self.assertAlmostEqual(ramp.limit(t + .05*i, .20), .15 + .01*i)
        cone = joint_approach(.57, trigger_distance=.57, slow_distance=.90, base_speed=.20)
        self.assertAlmostEqual(ramp.limit(1., .20, bend=0., cone=cone), .12)
        self.assertAlmostEqual(ramp.limit(1.05, .20, bend=0.), .13)
        self.assertAlmostEqual(ramp.limit(1.15, .20, bend=0.), .15)
