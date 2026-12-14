"""Offline verification for the directed-road planning candidates."""
import math
import unittest

from carapp.core.autonomous_planner import (
    PLANNER_KEYS, plan_hybrid_a_star, plan_network_candidates)
from carapp.core.navigation_path import checked_path, swept_clear
from carapp.core.road_network import RoadNetwork, RoadNode


def make_grid(width=90, height=70, resolution=.05, blocked=()):
    data = [0] * (width * height)
    for col, row in blocked:
        data[row * width + col] = 100
    return dict(width=width, height=height, resolution=resolution,
                origin=(0., 0., 0.), data=tuple(data))


def wall_with_gap(width=90, height=70, column=40, gap=(42, 50)):
    blocked = [(column, row) for row in range(height)
               if not gap[0] <= row <= gap[1]]
    return make_grid(width, height, blocked=blocked)


class AutonomousPlannerTests(unittest.TestCase):
    footprint = (.20, .10, .09)

    def assert_safe_route(self, grid, result):
        self.assertTrue(result.ok, result.error)
        path = result.route.path
        self.assertGreaterEqual(len(path), 2)
        self.assertEqual(checked_path(path), path)
        self.assertTrue(swept_clear(grid, path, self.footprint))
        self.assertTrue(all(math.dist(a[:2], b[:2]) <= .15 + 1e-9
                            for a, b in zip(path, path[1:])))

    def test_hybrid_connects_open_space(self):
        grid = make_grid()
        result = plan_hybrid_a_star(grid, (.5, .5), (3.8, 2.3),
                                    self.footprint, timeout=3.)
        self.assert_safe_route(grid, result)
        self.assertGreater(result.route.length,
                           math.dist((.5, .5), (3.8, 2.3)) - .25)

    def test_hybrid_avoids_a_wall(self):
        grid = wall_with_gap()
        result = plan_hybrid_a_star(grid, (.5, .5), (3.8, 2.3),
                                    self.footprint, timeout=4.)
        self.assert_safe_route(grid, result)
        # The wall's free gap is around y=2.2 m; a straight line would
        # cross the wall where it is occupied.
        self.assertGreater(max(point[1] for point in result.route.path), 2.05)

    def test_hybrid_supports_a_goal_left_and_below_the_start(self):
        grid = make_grid()
        result = plan_hybrid_a_star(grid, (3.8, 2.3), (.5, .5),
                                    self.footprint, timeout=3.)
        self.assert_safe_route(grid, result)

    def test_fully_blocked_goal_fails_cleanly_with_bounded_time(self):
        width, height = 50, 50
        blocked = [(column, row) for column in range(width) for row in range(height)
                   if column in (24, 25)]
        grid = make_grid(width, height, blocked=blocked)
        result = plan_hybrid_a_star(grid, (.4, 1.2), (2.1, 1.2),
                                    self.footprint, timeout=.35)
        self.assertFalse(result.ok)
        self.assertTrue(result.error)

    def network(self, curved=False):
        curve = ((1, .8, 1.2),) if curved else ()
        return RoadNetwork([
            RoadNode(0, .2, .2, to=(1, 2), curves=curve),
            RoadNode(1, 1.2, .2, to=(3,)),
            RoadNode(2, .2, 1.2, to=(3,)),
            RoadNode(3, 1.2, 1.2),
        ])

    def test_network_candidates_only_use_directed_edges(self):
        network = self.network()
        results = plan_network_candidates(
            network, 0, 3, grid=make_grid(30, 30, .1),
            footprint=self.footprint)
        for key in PLANNER_KEYS:
            with self.subTest(algorithm=key):
                result = results[key]
                self.assertTrue(result.ok, result.error)
                ids = result.route.node_ids
                self.assertEqual(ids[0], 0)
                self.assertEqual(ids[-1], 3)
                for source, target in zip(ids, ids[1:]):
                    self.assertIn(target, network.node(source).to)
                self.assertEqual(result.route.path, checked_path(result.route.path))

    def test_network_candidates_reject_a_missing_reverse_route(self):
        network = self.network()
        results = plan_network_candidates(network, 3, 0)
        for key in PLANNER_KEYS:
            self.assertFalse(results[key].ok)
            self.assertIn("没有", results[key].error)

    def test_curved_directed_edge_keeps_its_curve_shape(self):
        network = self.network(curved=True)
        result = plan_network_candidates(network, 0, 1)["hybrid"]
        self.assertTrue(result.ok, result.error)
        self.assertEqual(result.route.node_ids, (0, 1))
        self.assertGreater(max(point[1] for point in result.route.path), .35)

    def test_bfs_minimizes_edges_while_a_star_minimizes_distance(self):
        network = RoadNetwork([
            RoadNode(0, 0., 0., to=(1, 4)),
            RoadNode(1, 100., 0., to=(3,)),
            RoadNode(3, 10., 0.),
            RoadNode(4, 3., 0., to=(5,)),
            RoadNode(5, 6., 0., to=(3,)),
        ])
        results = plan_network_candidates(network, 0, 3)
        self.assertTrue(results["bfs"].ok, results["bfs"].error)
        self.assertTrue(results["astar"].ok, results["astar"].error)
        self.assertEqual(results["bfs"].route.node_ids, (0, 1, 3))
        self.assertEqual(results["astar"].route.node_ids, (0, 4, 5, 3))


if __name__ == "__main__":
    unittest.main()
