"""Offline geometry, clearance, and route reconstruction checks."""
import math
import unittest
from unittest.mock import patch

from carapp.core.autonomous_planner import plan_network_candidates, route_from_nodes
from carapp.core.navigation_path import checked_path, swept_clear
from carapp.core.road_network import RoadNetwork, RoadNode
from carapp.core.road_smoothing import _peak_bend, check_centerline, smooth_road_path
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

    def test_dots_skip_body_sweeps_on_straights_and_rounded_corners(self):
        original = self.smooth(self.vertices)
        self.mask['data'][106 * 200 + 56] = 100
        self.grid['data'][102 * 200 + 93] = -1
        with patch('carapp.core.road_smoothing.swept_clear', side_effect=AssertionError):
            self.assertEqual(self.smooth(self.vertices, centerline_only=True), original)
            self.assertEqual(self.smooth(self.vertices, corner_radius=0, centerline_only=True),
                             dotted_path(self.vertices))

    def test_only_occupied_base_cells_block_the_centreline_with_or_without_mask(self):
        original = self.smooth(self.vertices, centerline_only=True)
        cell = 100 * 200 + 57
        self.mask['data'][cell] = 100
        self.grid['data'][cell] = -1
        self.assertEqual(self.smooth(self.vertices, centerline_only=True), original)
        self.mask = None
        self.assertEqual(self.smooth(self.vertices, centerline_only=True), original)
        self.grid['data'][cell] = 100
        for radius in (0., .05):
            with self.assertRaisesRegex(ValueError, '中心线.*障碍'):
                self.smooth(self.vertices, centerline_only=True, corner_radius=radius)

    def test_short_diagonal_crossing_in_both_directions_and_outside_map(self):
        self.grid['data'][1] = 100
        path = ((-.005, -.0051), (.025, .0249))
        for line in (path, path[::-1]):
            with self.assertRaisesRegex(ValueError, '中心线.*障碍'):
                check_centerline(line, self.grid)
        check_centerline(((-.005, -.005), (.025, .025)), self.grid)
        check_centerline(((-.005, .005), (-.005, .015)), self.grid)

    def test_only_an_obstacle_on_the_actual_arc_shrinks_it(self):
        original = self.smooth(self.vertices, centerline_only=True)
        x, y, _ = min(original, key=lambda p: math.dist(p[:2], self.vertices[1]))
        cell = math.floor(y / .01) * 200 + math.floor(x / .01)
        self.mask['data'][cell] = 100
        self.assertEqual(self.smooth(self.vertices, centerline_only=True), original)
        self.grid['data'][cell] = 100
        narrowed = self.smooth(self.vertices, centerline_only=True)
        self.assertNotEqual(narrowed, original)
        check_centerline(narrowed, self.grid)

    def test_no_unverified_shortcut_and_no_rounding_a_reversal_or_light(self):
        for points in (((.4, 1.), (1., 1.), (1.5, 1.)),
                       ((.4, 1.), (1., 1.), (.4, 1.))):
            self.assertEqual(self.smooth(points), dotted_path(points))
        raw = dotted_path(self.vertices)
        self.assertEqual(self.smooth(self.vertices, fixed={1}), raw)
        self.mask = None
        self.assertEqual(self.smooth(self.vertices), raw)

    def test_all_planners_only_reject_actual_centreline_obstacles(self):
        network = RoadNetwork([RoadNode(1, .4, .605, to=(2,)), RoadNode(2, 1., .605)])
        self.mask['data'][60 * 200 + 57] = 100
        self.grid['data'][61 * 200 + 57] = 100
        with patch('carapp.core.road_smoothing.swept_clear', side_effect=AssertionError), \
                patch('carapp.core.autonomous_planner.swept_clear', side_effect=AssertionError):
            for mask in (None, self.mask):
                for value in (-1, 100):
                    self.grid['data'][60 * 200 + 57] = value
                    results = plan_network_candidates(network, 1, 2, grid=self.grid, keepout=mask)
                    for key, result in results.items():
                        with self.subTest(key=key, mask=mask is not None, value=value):
                            self.assertEqual(result.ok, value == -1, result.error)
                            if not result.ok:
                                self.assertIn('中心线穿过底图障碍物', result.error)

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
