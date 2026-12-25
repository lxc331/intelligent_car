"""Directed speed annotations, independent of path geometry and ROS."""
import math
from pathlib import Path
import unittest

from carapp.core.road_network import RoadNetwork, RoadNode, load_road_network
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
        self.assertEqual(counts, dict(L=18, R=13, S=45))

    def test_straight_labels_override_kinks_unknowns_keep_angle_detection(self):
        path = [(0., 0.), (.1, 0.), (.1, .1)]
        self.assertIsNone(RouteBends(path, 'SS').ahead(0.))
        for profile in (None, '??', '?S', 'S?'):
            self.assertAlmostEqual(RouteBends(path, profile).ahead(0.), .05)
        for invalid in (False, 'L', 'LLR', 'LX', ['L', 'R']):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                RouteBends(path, invalid)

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
                               math.sqrt((.25**2 + .10**2)/2))
        self.assertAlmostEqual(ramp.limit(.15, .25, bend=0.), .10)
        self.assertAlmostEqual(ramp.limit(.20, .25), .11)
        self.assertAlmostEqual(ramp.limit(.25, .25, other=.08), .08)
        self.assertAlmostEqual(ramp.limit(.30, .25, bend=0., other=.08), .08)
        self.assertAlmostEqual(ramp.limit(.35, .25, bend=0.), .09)
        self.assertAlmostEqual(ramp.limit(.40, .25, bend=0.), .10)
