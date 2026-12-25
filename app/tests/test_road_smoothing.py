"""Offline geometry, clearance, and route reconstruction checks."""
import math
import unittest

from carapp.core.autonomous_planner import plan_network_candidates, route_from_nodes
from carapp.core.navigation_path import checked_path, swept_clear
from carapp.core.road_network import RoadNetwork, RoadNode
from carapp.core.road_smoothing import _peak_bend, smooth_road_path
from carapp.core.route_chain import dotted_path


def grid():
    return dict(origin=(0., 0., 0.), width=200, height=200, resolution=.01,
                data=[0] * 40000)


def peak_heading(path):
    return max(abs(math.remainder(b[2] - a[2], math.tau)) for a, b in zip(path, path[1:]))


class RoadSmoothingTests(unittest.TestCase):
    vertices = ((.4, 1.), (1., 1.), (1., 1.6))
    footprint = (.20, .10, .09)

    def setUp(self):
        self.grid = grid()
        self.mask = grid()

    def smooth(self, points, footprint=None, **kwargs):
        return smooth_road_path(dotted_path(points), points, grid=self.grid,
                                keepout=self.mask, footprint=footprint or self.footprint,
                                **kwargs)

    def test_rounds_both_directions_and_preserves_ends_on_short_s_bend(self):
        points = ((.4, .8), (1., .8), (1., .98), (1.6, .98))
        path = self.smooth(points)
        raw = dotted_path(points)
        self.assertEqual((path[0], path[-1]), (raw[0], raw[-1]))
        self.assertEqual(path, checked_path(path))
        self.assertLess(peak_heading(path), math.radians(18.))
        for corner in points[1:-1]:
            gap = min(math.dist(p[:2], corner) for p in path)
            self.assertGreater(gap, .005)
            self.assertLessEqual(gap, .05)
        self.assertTrue(all(a[0] <= b[0] + 1e-9 and a[1] <= b[1] + 1e-9
                            for a, b in zip(path, path[1:])))

    def test_corner_radius_limits_node_gap_and_zero_still_checks_clearance(self):
        raw = dotted_path(self.vertices)
        self.assertEqual(self.smooth(self.vertices, corner_radius=0), raw)
        self.assertEqual(self.smooth(self.vertices, corner_radius=.2), self.smooth(self.vertices))
        narrow = self.smooth(self.vertices, corner_radius=.025)
        gap = min(math.dist(p[:2], self.vertices[1]) for p in narrow)
        self.assertGreater(gap, 0.)
        self.assertLessEqual(gap, .025)
        self.mask['data'][106 * 200 + 56] = 100
        with self.assertRaisesRegex(ValueError, '道路边界'):
            self.smooth(self.vertices, corner_radius=0)

    def test_obstacle_at_inner_corner_shrinks_only_the_affected_arc(self):
        footprint = (.02, .02, .015)
        gap = lambda path: min(math.dist(p[:2], (1., 1.)) for p in path)
        original = self.smooth(self.vertices, footprint)
        for layer in (self.mask, self.grid):
            layer['data'][102 * 200 + 93] = -1
            self.assertFalse(swept_clear(layer, original, footprint))
            narrower = self.smooth(self.vertices, footprint)
            self.assertTrue(swept_clear(layer, narrower, footprint))
            self.assertLess(gap(narrower), gap(original))
            self.assertGreater(gap(narrower), 0.)
            layer['data'][102 * 200 + 93] = 0

    def test_existing_curve_does_not_get_sharper_over_the_same_five_centimetres(self):
        # The longest blend at this curve-to-line join looks better per sample
        # but bends more over 5 cm. Use a shorter transition instead.
        network = RoadNetwork([
            RoadNode(167, 1.5243, 1.424, to=(242,), curves=((242, 1.5978, 1.2278),)),
            RoadNode(242, 1.469, 1.0626, to=(155,)), RoadNode(155, .6586, .2504)])
        ids = (167, 242, 155)
        raw = network.dense_path(ids, step=.05)
        result = route_from_nodes(network, ids, 'astar', grid=self.grid, keepout=self.mask,
                                  footprint=self.footprint)
        self.assertAlmostEqual(math.degrees(_peak_bend(raw)), 10.06, delta=.1)
        self.assertLess(math.degrees(_peak_bend(result.path)), 9.9)

    def test_rejects_body_overhang_even_if_centreline_is_free(self):
        for layer, message in ((self.mask, '道路边界'), (self.grid, '障碍')):
            layer['data'][106 * 200 + 56] = 100
            with self.assertRaisesRegex(ValueError, message):
                self.smooth(self.vertices)
            layer['data'][106 * 200 + 56] = 0

    def test_no_unverified_shortcut_and_no_rounding_a_reversal_or_light(self):
        for points in (((.4, 1.), (1., 1.), (1.5, 1.)),
                       ((.4, 1.), (1., 1.), (.4, 1.))):
            self.assertEqual(self.smooth(points), dotted_path(points))
        raw = dotted_path(self.vertices)
        self.assertEqual(self.smooth(self.vertices, fixed={1}), raw)
        self.mask = None
        self.assertEqual(self.smooth(self.vertices), raw)

    def test_planners_and_reload_share_geometry_length_and_fixed_checkpoint(self):
        network = RoadNetwork([RoadNode(1, .4, .6, to=(2,)),
                               RoadNode(2, 1., .6, to=(3,)),
                               RoadNode(3, 1., 1.3, to=(4,), traffic_light=True),
                               RoadNode(4, 1.55, 1.3, yaw=.2)])
        limits = dict(grid=self.grid, keepout=self.mask, footprint=self.footprint)
        for key, result in plan_network_candidates(network, 1, 4, **limits).items():
            with self.subTest(algorithm=key):
                self.assertTrue(result.ok, result.error)
                route = result.route
                self.assertEqual(route.node_ids, (1, 2, 3, 4))
                xy = [p[:2] for p in route.path]
                self.assertNotIn((1., .6), xy)
                self.assertIn((1., 1.3), xy)
                self.assertEqual(route.path[-1][2], .2)
                self.assertAlmostEqual(route.length, sum(map(math.dist, xy, xy[1:])))
                self.assertEqual(route.path, route_from_nodes(network, route.node_ids, key,
                                                              **limits).path)
