"""打点法路线：单链表语义、逐段插值、地图面板的点选手势。"""
import math
import time
import tkinter as tk
import types
import unittest
from unittest.mock import Mock

from carapp.core.map_data import MapModel
from carapp.core.road_network import RoadNetwork, RoadNode
from carapp.core.route_chain import (RouteChain, RouteNode, chain_stroke, dotted_path,
                                     dotted_path_on_network)
from carapp.ui.navigation_map import NavigationMapPanel


class ChainTests(unittest.TestCase):
    def test_first_node_is_the_start_and_each_new_node_links_only_to_the_tail(self):
        chain = RouteChain()
        first = chain.append(0., 0.)
        self.assertIs(chain.head, first)
        self.assertIs(chain.tail, first)
        self.assertEqual(chain.start, (0., 0.))
        second = chain.append(1., 0.)
        self.assertIs(first.next, second)
        self.assertIsNone(first.next.next)
        third = chain.append(1., 1.)
        self.assertIs(second.next, third)
        self.assertIsNone(third.next)
        self.assertIs(chain.head, first)      # 新点不会另起一条链
        self.assertEqual(chain.end, (1., 1.))

    def test_points_and_segments_follow_head_to_tail(self):
        chain = RouteChain()
        for point in ((0., 0.), (1., 0.), (1., 1.)):
            chain.append(*point)
        self.assertEqual(chain.points(), ((0., 0.), (1., 0.), (1., 1.)))
        self.assertEqual(chain.segments(),
                         (((0., 0.), (1., 0.)), ((1., 0.), (1., 1.))))
        self.assertEqual(len(chain), 3)

    def test_undo_removes_the_tail_without_losing_the_start(self):
        chain = RouteChain()
        for point in ((0., 0.), (1., 0.), (1., 1.)):
            chain.append(*point)
        self.assertEqual(chain.undo(), (1., 1.))
        self.assertEqual(chain.points(), ((0., 0.), (1., 0.)))
        self.assertIsNone(chain.tail.next)
        self.assertEqual(chain.undo(), (1., 0.))
        self.assertEqual(chain.start, (0., 0.))
        self.assertEqual(chain.undo(), (0., 0.))
        self.assertIsNone(chain.head)
        self.assertIsNone(chain.undo())

    def test_clear_empties_the_chain(self):
        chain = RouteChain()
        chain.append(0., 0.)
        chain.append(1., 0.)
        chain.clear()
        self.assertEqual(len(chain), 0)
        self.assertEqual(chain.points(), ())

    def test_node_is_a_single_link_with_one_successor(self):
        node = RouteNode(2., 3.)
        self.assertIsNone(node.next)
        self.assertEqual((node.x, node.y), (2., 3.))

class DottedPathTests(unittest.TestCase):
    def test_each_segment_is_a_straight_line_with_its_own_heading(self):
        path = dotted_path(((0., 0.), (.6, 0.), (.6, .4)), step=.05)
        self.assertEqual(path[0], (0., 0., 0.))
        self.assertEqual(path[-1], (.6, .4, math.atan2(.4, 0.)))
        # 第一段全朝东，第二段全朝北；拐点归下一段，不插入圆角过渡点。
        east = [point for point in path if abs(point[1]) < 1e-9 and point[0] < .6 - 1e-9]
        north = [point for point in path if abs(point[0] - .6) < 1e-9 and point[1] > 1e-9]
        self.assertTrue(all(abs(point[2]) < 1e-9 for point in east))
        self.assertTrue(all(abs(point[2] - math.pi / 2) < 1e-9 for point in north))
        self.assertTrue(all(math.dist(a[:2], b[:2]) <= .051 for a, b in zip(path, path[1:])))

    def test_order_is_the_labelled_order_not_the_nearest_route(self):
        """三个点按 1→2→3 走，即便 1 与 3 更近也不抄近路。"""
        path = dotted_path(((0., 0.), (1., 0.), (0., .1)), step=.05)
        self.assertAlmostEqual(path[0][2], 0.)
        self.assertTrue(any(abs(point[0] - 1.) < .06 for point in path))
        self.assertEqual(path[-1][:2], (0., .1))

    def test_fewer_than_two_points_returns_empty(self):
        self.assertEqual(dotted_path(()), ())
        self.assertEqual(dotted_path(((1., 2.),)), ())

    def test_direct_road_curve_is_used_for_a_dotted_segment(self):
        network = RoadNetwork([
            RoadNode(0, 0., 0., to=(1,), curves=((1, .5, 1.),)),
            RoadNode(1, 1., 0.),
        ])
        path = dotted_path_on_network(((0., 0.), (1., 0.)), (0, 1), network, step=.05)
        self.assertTrue(any(point[1] > .2 for point in path))
        self.assertEqual(path[0][:2], (0., 0.))
        self.assertEqual(path[-1][:2], (1., 0.))

    def test_non_network_segment_falls_back_to_straight_line(self):
        network = RoadNetwork([RoadNode(0, 0., 0.), RoadNode(1, 1., 0.)])
        path = dotted_path_on_network(((0., 0.), (1., 0.)), (0, 1), network, step=.05)
        self.assertTrue(all(abs(point[1]) < 1e-9 for point in path))


class ChainStrokeTests(unittest.TestCase):
    def test_short_chains_are_returned_as_is(self):
        self.assertEqual(chain_stroke(()), ())
        self.assertEqual(chain_stroke(((1., 2.),)), ((1., 2.),))

    def test_each_segment_is_densified_so_obstacles_in_between_are_checked(self):
        stroke = chain_stroke(((0., 0.), (1., 0.), (1., 1.)), step=.05)
        self.assertEqual(stroke[0], (0., 0.))
        self.assertEqual(stroke[-1], (1., 1.))
        self.assertGreater(len(stroke), 30)
        self.assertTrue(all(math.dist(a, b) <= .051
                            for a, b in zip(stroke, stroke[1:])))
        self.assertIn((1., 0.), stroke)


class DotPanelTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.model = MapModel()
        self.model.accept_map({"header": {"frame_id": "map"},
                               "info": {"width": 4, "height": 3, "resolution": .1,
                                        "origin": {"position": {"x": 2., "y": 3.},
                                                   "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}}},
                               "data": (0,) * 12}, time.monotonic())
        self.points, self.strokes = [], []
        self.panel = NavigationMapPanel(
            self.root, self.model, on_draw=lambda points: self.strokes.append(points),
            on_point=lambda *args: self.points.append(args))
        self.panel.pack(fill="both", expand=True)
        self.panel.on_tick()
        self.root.update()
        self.panel.set_mode("dots")

    def tearDown(self):
        self.panel.destroy()
        self.root.destroy()

    def event(self, x=30, y=30):
        return types.SimpleNamespace(x=x, y=y)

    def test_a_click_adds_exactly_one_point_and_drag_or_release_do_not(self):
        self.panel._draw_start(self.event())
        self.panel._draw_move(self.event(60, 40))
        self.panel._draw_finish(self.event(60, 40))
        self.assertEqual(len(self.points), 1)
        self.assertEqual(self.strokes, [], "打点模式不能抬笔成线")

    def test_repeated_clicks_are_independent(self):
        for x in (30, 60, 90):
            self.panel._draw_start(self.event(x, 30))
        self.assertEqual(len(self.points), 3)
        self.assertNotEqual(self.points[0], self.points[1])

    def test_can_draw_gate_blocks_the_click(self):
        self.panel.can_draw = lambda: False
        self.panel._draw_start(self.event())
        self.assertEqual(self.points, [])

    def test_click_reports_the_nearest_road_node(self):
        node = types.SimpleNamespace(id=45, x=2.1, y=3.1)
        self.panel.network = types.SimpleNamespace(
            nearest_node=lambda x, y: (node, .05))
        self.panel._draw_start(self.event())
        self.assertEqual(len(self.points), 1)
        point, selected, distance = self.points[0]
        self.assertIsNotNone(point)
        self.assertIs(selected, node)
        self.assertEqual(distance, .05)

    def test_switching_back_to_hand_draw_uses_stroke_gesture(self):
        self.panel.set_dots(((0., 0., 45), (1., 1., 46)))
        self.assertEqual(self.panel.dots, ((0., 0., 45), (1., 1., 46)))
        self.panel.set_mode("draw")
        self.panel._draw_start(self.event())
        self.panel._draw_finish(self.event(60, 40))
        self.assertEqual(self.points, [])
        self.assertEqual(len(self.strokes), 1)

if __name__ == "__main__":
    unittest.main()
