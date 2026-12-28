"""路线规划方式下拉与打点提交链路（复用导航页的离线装配）。"""
import types
import unittest
from unittest.mock import Mock, mock_open, patch

from carapp.core.autonomous_planner import PLANNER_KEYS, PlannedRoute, PlanResult
from carapp.core.road_network import RoadNetwork, RoadNode
from carapp.core.traffic_checkpoint import TrafficCheckpoint
# 只借装配，不把父类 TestCase 引进本模块，否则 unittest 会把它的方法也收进来。
from tests import test_navigation_feature as base


class RouteStyleTests(unittest.TestCase):
    def setUp(self):
        # 界面测试不能写现场配置：切换下拉本应持久化，这里只验证调用与内存值。
        blocker = patch("carapp.features.navigation.save_preferences")
        blocker.start()
        self.addCleanup(blocker.stop)
        # 借用导航页的完整装配，但不继承它的测试方法（避免重复跑一遍）。
        base.NavigationFeatureTests.setUp(self)

    def tearDown(self):
        base.NavigationFeatureTests.tearDown(self)

    def dots(self, *points):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        # 业务层只接受路网节点；network 非空即可，节点由 on_point 直接传入。
        self.feature.network = types.SimpleNamespace()
        for index, (x, y) in enumerate(points):
            node = types.SimpleNamespace(id=45 + index, x=x, y=y)
            self.assertTrue(self.feature.on_point((x, y), node, .05))

    def node(self, node_id, x, y, distance=.05):
        return types.SimpleNamespace(id=node_id, x=x, y=y), distance

    def auto_bundle(self):
        grid = dict(width=20, height=20, resolution=.1, origin=(0., 0., 0.),
                    data=(0,) * (20 * 20))
        self.feature.bundle = types.SimpleNamespace(grid=grid)
        return grid

    def test_clicks_must_land_on_a_road_node(self):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        self.feature.network = types.SimpleNamespace(
            nearest_node=lambda x, y: (None, None))
        self.assertFalse(self.feature.on_point((.1, .2), None, None))
        self.assertEqual(len(self.feature.dot_chain), 0)
        node, distance = self.node(45, .1, .2)
        self.assertTrue(self.feature.on_point((.9, .8), node, .05))
        self.assertEqual(self.feature.dot_chain.points(), ((.1, .2),))

    def test_default_style_is_hand_draw(self):
        self.assertEqual(self.feature.route_style.get(), "手绘路线")
        self.assertEqual(self.feature.mode.get(), "draw")
        self.assertEqual(self.feature.map_panel.mode, "draw")
        self.assertEqual(self.feature.dots_bar.winfo_manager(), "")

    def test_auto_style_switches_to_two_click_map_mode(self):
        self.feature.route_style.set("自主规划路线")
        self.feature._on_style_changed()
        self.assertEqual(self.feature.mode.get(), "auto")
        self.assertEqual(self.feature.map_panel.mode, "auto")
        self.assertEqual(self.feature.auto_bar.winfo_manager(), "pack")
        self.assertEqual(self.feature.dots_bar.winfo_manager(), "")
        self.assertEqual(self.app.cfg["navigation"]["route_style"], "auto")
        labels = [widget.cget("text") for widget in self.feature.auto_bar.winfo_children()
                  if widget.winfo_class() == "Radiobutton"]
        self.assertEqual(labels, ["Hybrid A*", "BFS", "A*"])

    def test_auto_route_needs_only_start_and_goal_then_offers_three(self):
        self.auto_bundle()
        self.feature.network = RoadNetwork([
            RoadNode(0, .2, .2, to=(1,)),
            RoadNode(1, 1.1, 1.1),
        ])
        self.feature.route_style.set("自主规划路线")
        self.feature._on_style_changed()
        hybrid = tuple((.2 + index * .1, .2 + index * .1,
                        .7853981634 if index < 9 else .7853981634)
                       for index in range(10))
        bfs = tuple((x, y + .02, yaw) for x, y, yaw in hybrid)
        astar = tuple((x + .04, y + .04, yaw) for x, y, yaw in hybrid)
        fake = {
            "hybrid": PlanResult(PlannedRoute("hybrid", hybrid, 1.28, 20, (0, 1))),
            "bfs": PlanResult(PlannedRoute("bfs", bfs, 1.32, 2, (0, 1))),
            "astar": PlanResult(PlannedRoute("astar", astar, 1.34, 3, (0, 1))),
        }

        class ImmediateThread:
            def __init__(self, target, **_kwargs):
                self.target = target

            def start(self):
                self.target()

        with patch("carapp.features.navigation.valid_target", return_value=True), \
                patch("carapp.features.navigation.plan_network_candidates",
                      return_value=fake), \
                patch("carapp.features.navigation.threading.Thread", ImmediateThread), \
                patch.object(self.feature, "_try_auto_initial_pose", return_value=False):
            self.assertTrue(self.feature.on_auto_point((.22, .18)))
            self.assertEqual(self.feature.auto_start, (.2, .2))
            self.assertEqual(self.feature.auto_start_node, 0)
            self.assertIsNone(self.feature.auto_goal)
            self.assertTrue(self.feature.on_auto_point((1.12, 1.08)))
            self.assertEqual(self.feature.auto_goal_node, 1)
            self.feature._run(self.feature._task(),
                              self.feature._drain_auto_plan_results)

        self.assertEqual(set(self.feature.auto_candidates), set(PLANNER_KEYS))
        self.assertEqual(self.feature.auto_selected, "hybrid")
        self.assertEqual(self.feature.route_kind, "auto")
        self.assertEqual(self.feature.route_labels, (0, 1))
        self.assertEqual(self.feature.fitted_path, hybrid)
        self.assertTrue(self.feature._route_ready())
        self.feature.auto_choice.set("astar")
        self.assertTrue(self.feature._on_auto_choice())
        self.assertEqual(self.feature.auto_selected, "astar")
        self.assertEqual(self.feature.fitted_path, astar)

    def test_switching_away_discards_an_unfinished_auto_start(self):
        self.auto_bundle()
        self.feature.network = RoadNetwork([
            RoadNode(0, .2, .2),
            RoadNode(1, 1.1, 1.1),
        ])
        self.feature.route_style.set("自主规划路线")
        self.feature._on_style_changed()
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.on_auto_point((.22, .18)))
        self.feature.route_style.set("手绘路线")
        self.feature._on_style_changed()
        self.assertIsNone(self.feature.auto_start)
        self.assertEqual(self.feature.auto_bar.winfo_manager(), "")

    def test_auto_click_far_from_a_network_node_is_rejected(self):
        self.auto_bundle()
        self.feature.network = RoadNetwork([
            RoadNode(0, .2, .2),
            RoadNode(1, 1.1, 1.1),
        ])
        self.feature.route_style.set("自主规划路线")
        self.feature._on_style_changed()
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertFalse(self.feature.on_auto_point((.8, .8)))
        self.assertIsNone(self.feature.auto_start)
        self.assertIn("路网节点", self.feature._status_text)

    def test_menu_switches_map_mode_controls_and_persists_the_choice(self):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        self.assertEqual(self.feature.mode.get(), "dots")
        self.assertEqual(self.feature.map_panel.mode, "dots")
        self.assertEqual(self.feature.dots_bar.winfo_manager(), "pack")
        self.assertEqual(self.app.cfg["navigation"]["route_style"], "dots")

    def test_leaving_network_edit_returns_to_the_chosen_style(self):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        self.feature.mode.set("network")
        self.feature._exit_temporary_mode(notice=False)
        self.assertEqual(self.feature.mode.get(), "dots")

    def test_each_click_appends_only_one_node_to_the_chain(self):
        self.dots((.1, .2), (.6, .2))
        chain = self.feature.dot_chain
        self.assertEqual(len(chain), 2)
        self.assertEqual(chain.start, (.1, .2))
        self.assertEqual(chain.end, (.6, .2))
        self.assertIs(chain.head.next, chain.tail)
        self.assertIsNone(chain.tail.next)
        self.assertEqual(self.feature.map_panel.dots,
                         ((.1, .2, 45), (.6, .2, 46)))
        self.assertIn("已打点 2 个", self.feature.dot_label.cget("text"))

    def test_finish_passes_labelled_nodes_to_the_straight_line_builder(self):
        self.dots((.1, .2), (.6, .2), (.6, .7))
        with patch.object(self.feature, "_apply_dotted", return_value=True) as build:
            self.assertTrue(self.feature.finish_dots())
            points = build.call_args[0][0]
            labels = build.call_args[1]["labels"]
        self.assertEqual(points, ((.1, .2), (.6, .2), (.6, .7)),
                         "交给直连的是标号点，不是插值后的密点")
        self.assertEqual(labels, (45, 46, 47))
        self.assertEqual(len(self.feature.dot_chain), 0, "提交成功后清空链")

    def test_checkpoint_flags_come_from_edited_network_nodes(self):
        self.dots((.1, .2), (.6, .2))
        nodes = {
            45: types.SimpleNamespace(id=45, x=.1, y=.2, traffic_light=False),
            46: types.SimpleNamespace(id=46, x=.6, y=.2, traffic_light=True),
        }
        self.feature.network = types.SimpleNamespace(node=lambda node_id: nodes[node_id])
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.finish_dots())
        self.assertEqual(self.feature.route_checkpoints,
                         (TrafficCheckpoint(46, .6, .2),))

    def test_traffic_checkpoint_control_lives_in_network_editor(self):
        def buttons(parent):
            for widget in parent.winfo_children():
                if widget.winfo_class() == "Button":
                    yield widget
                yield from buttons(widget)

        matches = [b for b in buttons(self.feature.edit_bar)
                   if b.cget("text") == "红绿灯检查点（设/取消）"]
        self.assertEqual(len(matches), 1)
        self.assertFalse(hasattr(self.feature, "dot_traffic"))
        self.feature.editor = types.SimpleNamespace(
            toggle_traffic_light=lambda node_id: (True, ""),
            traffic_light=lambda node_id: True)
        self.feature._edit_selected = 46
        with patch.object(self.feature, "_refresh_edit_overlay") as refresh:
            matches[0].invoke()
        refresh.assert_called_once_with()
        self.assertIn("已设为红绿灯", self.feature._status_text)

    def test_network_editor_curve_mode_uses_curved_connection(self):
        editor = types.SimpleNamespace(
            node_near=lambda x, y: 46,
            connect_curve=Mock(return_value=(True, "已添加右弯曲线")),
            connect=Mock(return_value=(True, "straight")))
        self.feature._edit_selected = 45
        self.feature.edit_curve.set("右弯")
        with patch.object(self.feature, "_ensure_editor", return_value=editor), \
                patch.object(self.feature, "_refresh_edit_overlay"):
            self.feature._network_click(.5, .5)
        editor.connect_curve.assert_called_once_with(45, 46, -1)
        editor.connect.assert_not_called()

    def test_network_drag_never_connects_selected_node_or_edits_while_navigating(self):
        f = self.feature
        graph = RoadNetwork([RoadNode(0, .3, .3), RoadNode(1, 1., 1.)])
        f.sandbox.project = types.SimpleNamespace(
            path="offline", keepout=self.bundle, network=graph, metadata={})
        f.network = graph
        panel = f.map_panel
        panel.set_network(graph)
        panel.canvas.winfo_width = lambda: 600
        panel.canvas.winfo_height = lambda: 400
        panel.on_tick()
        f.toggle_network_edit()

        def event(x, y):
            px, py = panel._point(x, y, panel._geometry())
            return types.SimpleNamespace(x=px, y=py)

        a, b, end = event(.3, .3), event(1., 1.), event(.8, 1.)
        panel._draw_start(a)
        panel._draw_finish(types.SimpleNamespace(x=a.x + 3, y=a.y))
        self.assertEqual(f._edit_selected, 0)
        panel._draw_start(b)
        panel._draw_move(end)
        panel._draw_finish(end)
        self.assertAlmostEqual(f.editor.nodes[1][0], .8)
        self.assertEqual(f._edit_selected, 1)
        self.assertFalse(f.editor.directed_edges)
        self.assertEqual(graph.node(1).x, 1.)
        panel.node_drag.undo()
        self.assertEqual(f.editor.nodes[1], (1., 1.))
        panel._draw_start(b)
        panel._draw_move(end)
        self.session.state["motion_active"] = True
        panel._draw_finish(end)
        self.assertEqual(f.editor.nodes[1], (1., 1.))
        self.session.state["motion_active"] = False
        panel._draw_start(a)
        panel._draw_finish(a)
        self.assertEqual(f.editor.directed_edges, {(1, 0)})

    def test_saved_move_only_invalidates_paths_that_use_changed_coordinates(self):
        f = self.feature
        f.network = RoadNetwork([RoadNode(0, .3, .3), RoadNode(1, 1., 1.),
                                 RoadNode(2, .8, .8)])
        f.route_kind = "dots"
        f.route_labels = (0, 1)
        f.fitted_path = ((.3, .3, 0.), (1., 1., 0.))
        other = RoadNetwork([RoadNode(0, .3, .3), RoadNode(1, 1., 1.),
                             RoadNode(2, .9, .9)])
        self.assertFalse(f._discard_moved_route(other))
        self.assertTrue(f.fitted_path)
        changed = RoadNetwork([RoadNode(0, .4, .3), RoadNode(1, 1., 1.),
                               RoadNode(2, .8, .8)])
        self.assertTrue(f._discard_moved_route(changed))
        self.assertFalse(f.fitted_path)
        self.assertFalse(f.route_labels)
        self.assertFalse(self.session.calls)

    def test_network_editor_deletes_edge_after_selecting_two_nodes(self):
        editor = types.SimpleNamespace(
            nodes={45: (.1, .2), 46: (.6, .2)},
            edges={(45, 46)},
            node_near=Mock(side_effect=lambda x, y: 45 if x < .3 else 46),
            remove_edge=Mock(return_value=""))
        with patch.object(self.feature, "_ensure_editor", return_value=editor), \
                patch.object(self.feature, "_refresh_edit_overlay"):
            self.feature.editor = editor
            self.feature.begin_delete_edit_edge()
            self.assertTrue(self.feature._edit_edge_mode)
            self.feature._network_click(.1, .2)
            self.assertEqual(self.feature._edit_edge_first, 45)
            self.feature._network_click(.6, .2)
        editor.remove_edge.assert_called_once_with(45, 46)
        self.assertFalse(self.feature._edit_edge_mode)
        self.assertIsNone(self.feature._edit_edge_first)
        self.assertIsNone(self.feature._edit_selected)
        self.assertIn("直线或曲线", self.feature._status_text)

    def test_dotted_route_is_straight_segments_with_segment_headings(self):
        self.dots((.1, .2), (.6, .2), (.6, .7))
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.finish_dots())
        self.assertEqual(self.feature.route_kind, "dots")
        self.assertEqual(self.feature.snapped_path, ())
        self.assertEqual(self.feature.drawn_line, ((.1, .2), (.6, .2), (.6, .7)))
        path = self.feature.fitted_path
        self.assertGreater(len(path), 10)
        self.assertTrue(all(abs(point[2]) < 1e-9 for point in path
                            if point[1] == .2 and point[0] < .6))
        self.assertTrue(any(abs(point[2] - 1.5708) < .01 for point in path))

    def test_dotted_route_follows_a_direct_curved_network_edge(self):
        self.dots((.1, .2), (.6, .2))
        self.feature.network = RoadNetwork([
            RoadNode(45, .1, .2, to=(46,), curves=((46, .35, .55),)),
            RoadNode(46, .6, .2),
        ])
        with patch("carapp.features.navigation.valid_target", return_value=True):
            self.assertTrue(self.feature.finish_dots())
        self.assertTrue(any(point[1] > .3 for point in self.feature.fitted_path))
        self.assertEqual(self.feature.drawn_line, ((.1, .2), (.6, .2)))

    def test_zero_corner_radius_keeps_dotted_junction_on_a_clear_road(self):
        self.dots((.4, .6), (1., .6), (1., 1.4))
        self.app.cfg['navigation']['corner_radius'] = 0.
        grid = self.auto_bundle()
        self.feature.sandbox.project = types.SimpleNamespace(
            metadata={'id': 'project'}, keepout=types.SimpleNamespace(grid=grid))
        with patch('carapp.features.navigation.valid_target', return_value=True), \
                patch.object(self.feature, '_try_auto_initial_pose', return_value=False):
            self.assertTrue(self.feature.finish_dots())
        self.assertIn((1., .6), self.feature.map_panel.fitted)

    def test_rounded_dots_match_loaded_plan_preview_and_submission(self):
        self.dots((.4, .6), (1., .6), (1., 1.4))
        grid = self.auto_bundle()
        self.feature.network = RoadNetwork([
            RoadNode(45, .4, .6, to=(46,), turns=((46, 'right'),)),
            RoadNode(46, 1., .6, to=(47,), turns=((47, 'left'),)),
            RoadNode(47, 1., 1.4)])
        self.feature.sandbox.project = types.SimpleNamespace(
            metadata={'id': 'project'}, keepout=types.SimpleNamespace(grid=grid))
        with patch('carapp.features.navigation.valid_target', return_value=True), \
                patch.object(self.feature, '_try_auto_initial_pose', return_value=False):
            self.assertTrue(self.feature.finish_dots())
            path = self.feature.fitted_path
            self.assertEqual(self.feature.map_panel.fitted, tuple(p[:2] for p in path))
            self.assertNotIn((1., .6), self.feature.map_panel.fitted)
            with patch.object(self.feature, 'ready_blockers', return_value=[]), \
                    patch.object(self.feature, '_busy', return_value=False), \
                    patch.object(self.feature.model, 'snapshot', return_value={'pose': (.25, .6, 0.)}), \
                    patch.object(self.feature._task(), 'begin_cruise'):
                self.assertTrue(self.feature.launch_route())
                args, kwargs = self.session.calls[-1]
                prefix = len(args[1]) - len(path)
                self.assertGreater(prefix, 0)
                self.assertEqual(args[1][prefix:], path)
                dotted = kwargs['turn_profile']
                self.assertEqual(len(dotted), len(args[1]) - 1)
                self.assertEqual(dotted[:prefix], '?' * prefix)
                self.assertRegex(dotted[prefix:], '^R+L+$')
            self.assertTrue(self.feature._apply_loaded_auto((45, 46, 47), 'astar'))
        self.assertEqual(path, self.feature.fitted_path)
        self.assertEqual(path, self.feature.auto_candidates['astar'])
        with patch.object(self.feature, 'ready_blockers', return_value=[]), \
                patch.object(self.feature, '_busy', return_value=False), \
                patch.object(self.feature.model, 'snapshot', return_value={'pose': path[0]}), \
                patch.object(self.feature._task(), 'begin_cruise'):
            self.assertTrue(self.feature.launch_route())
            self.assertEqual(self.session.calls[-1][0], ('follow_path', path))
            self.assertEqual(self.session.calls[-1][1]['turn_profile'], dotted[prefix:])
            self.session.calls.clear()
            grid['data'] = [0] * 400
            grid['data'][6 * 20 + 2] = 100
            with patch.object(self.feature.model, 'snapshot', return_value={'pose': (.25, .65, 0.)}):
                self.assertFalse(self.feature.launch_route())
            self.assertIn('中心线穿过底图障碍物', self.feature._status_text)
            self.assertFalse(self.session.calls)

    def test_old_dot_labels_allow_missing_ids_but_reject_misaligned_checkpoints(self):
        self.auto_bundle()
        self.feature.network = RoadNetwork([RoadNode(45, .4, .6),
                                            RoadNode(47, 1., 1.4, traffic_light=True)])
        points = ((.4, .6), (1., .6), (1., 1.4))
        with patch('carapp.features.navigation.valid_target', return_value=True), \
                patch.object(self.feature, '_try_auto_initial_pose', return_value=False):
            self.assertTrue(self.feature._apply_dotted(points, labels=(45, None, 47)))
            self.assertEqual(self.feature.route_checkpoints, (TrafficCheckpoint(47, 1., 1.4),))
            self.assertFalse(self.feature._apply_dotted(points, labels=(45, 47)))
            self.assertEqual(self.feature.route_labels, (45, None, 47))

    def test_dots_preview_reload_and_launch_check_line_not_vehicle_overhang(self):
        self.dots((.4, .65), (1., .65), (1., 1.4))
        grid = self.auto_bundle()
        mask = dict(grid, data=[0] * 400)
        mask['data'][7 * 20 + 5] = 100  # Under the side of the body, off the centreline.
        self.feature.sandbox.project = types.SimpleNamespace(
            metadata={'id': 'project'}, keepout=types.SimpleNamespace(grid=mask))
        archive = '{"kind":"dots","stroke":[[0.4,0.65],[1,0.65],[1,1.4]],"labels":[45,46,47]}'
        with patch.object(self.feature, '_try_auto_initial_pose', return_value=False), \
                patch.object(self.feature, 'ready_blockers', return_value=[]), \
                patch.object(self.feature, '_busy', return_value=False), \
                patch.object(self.feature.model, 'snapshot', return_value={'pose': (.25,.65,0.)}), \
                patch.object(self.feature._task(), 'begin_cruise'), \
                patch('carapp.core.road_smoothing.swept_clear', side_effect=AssertionError):
            self.assertTrue(self.feature.finish_dots())
            path = self.feature.fitted_path
            self.assertNotIn((1., .65), [p[:2] for p in path])
            with patch('builtins.open', mock_open(read_data=archive)):
                self.assertTrue(self.feature.load_route('dots.json'))
            self.assertEqual(self.feature.fitted_path, path)
            self.assertTrue(self.feature.launch_route())
            self.assertEqual(self.session.calls[-1][0][0], 'follow_path')
            self.session.calls.clear()
            mask['data'][6 * 20 + 2] = 100  # Centre of live connector is off road.
            self.assertTrue(self.feature.launch_route())
            self.session.calls.clear()
            grid['data'] = [0] * 400
            grid['data'][6 * 20 + 2] = 100
            self.assertFalse(self.feature.launch_route())
            self.assertIn('中心线', self.feature._status_text)
            self.assertFalse(self.session.calls)

    def test_auto_endpoint_allows_unknown_but_rejects_an_occupied_node(self):
        grid = self.auto_bundle()
        grid['data'] = [-1] * 400
        self.feature.network = RoadNetwork([
            RoadNode(1, .45, .65, to=(2,)), RoadNode(2, 1.05, .65)])
        self.assertTrue(self.feature.on_auto_point((.45, .65)))
        grid['data'][6 * 20 + 10] = 100
        self.assertFalse(self.feature.on_auto_point((1.05, .65)))
        self.assertIn('障碍物', self.feature._status_text)
        self.assertEqual(self.feature.auto_start_node, 1)

    def test_select_apply_and_launch_only_check_the_actual_centreline(self):
        grid = self.auto_bundle()
        self.app.cfg['navigation']['sandbox_verify_path'] = True
        self.feature.sandbox.project = types.SimpleNamespace(
            metadata={'id': 'project'}, keepout=types.SimpleNamespace(grid=dict(grid, data=[100]*400)))
        self.feature.network = RoadNetwork([
            RoadNode(1, .45, .65, to=(2,)), RoadNode(2, 1.05, .65)])
        with patch.object(self.feature, '_try_auto_initial_pose', return_value=False), \
                patch.object(self.feature, 'ready_blockers', return_value=[]), \
                patch.object(self.feature, '_busy', return_value=False), \
                patch.object(self.feature.model, 'snapshot', return_value={'pose': (.15, .65, 0.)}), \
                patch.object(self.feature._task(), 'begin_cruise'):
            for kind in ('dots', 'auto', 'stroke'):
                archive = ('{"kind":"%s","stroke":[[0.45,0.65],[1.05,0.65]],"labels":[1,2]}' % kind)
                with self.subTest(kind=kind), patch('builtins.open', mock_open(read_data=archive)):
                    grid['data'] = [-1] * 400
                    grid['data'][7 * 20 + 7] = 100  # Beside the centreline.
                    self.assertTrue(self.feature.select_planned_route(kind + '.json'))
                    self.assertTrue(self.feature.apply_selected_route())
                    self.assertEqual(self.feature.route_kind, kind)
                    self.assertFalse(self.session.calls)
                    self.assertTrue(self.feature.launch_route())
                    self.assertFalse(self.session.calls[-1][1]['verify_path'])
                    self.session.calls.clear()
                    grid['data'][6 * 20 + 2] = 100  # Only on the live connector.
                    self.assertFalse(self.feature.launch_route())
                    grid['data'][6 * 20 + 7] = 100  # Between the two archive points.
                    self.assertFalse(self.feature.apply_selected_route())
                    self.assertIn('中心线穿过底图障碍物', self.feature._status_text)
                    self.assertFalse(self.session.calls)

    def test_checkpoint_initialization_failure_cancels_before_follow_path(self):
        self.feature.route_kind = "dots"
        self.feature.fitted_path = ((.1, .2, 0.), (.6, .2, 0.))
        self.feature.route_checkpoints = (TrafficCheckpoint(46, .6, .2),)
        self.feature.sandbox.project = types.SimpleNamespace(metadata={"id": "project"})
        with patch("carapp.features.navigation.checked_path", side_effect=lambda points: points), \
                patch.object(self.feature, "ready_blockers", return_value=[]), \
                patch.object(self.feature, "_busy", return_value=False), \
                patch.object(self.feature, "_launch_points",
                             return_value=(self.feature.fitted_path, "")), \
                patch.object(self.feature._task(), "start_traffic_checkpoint",
                             side_effect=ValueError("识别模型缺失")):
            self.assertFalse(self.feature.launch_route())
        self.assertFalse(self.session.calls)
        self.assertIn("已取消发车", self.feature._status_text)

    def test_checkpoint_is_armed_before_follow_path_and_cruise(self):
        events = []
        self.feature.route_kind = "dots"
        self.feature.fitted_path = ((.1, .2, 0.), (.6, .2, 0.))
        self.feature.route_checkpoints = (TrafficCheckpoint(46, .6, .2),)
        self.feature.sandbox.project = types.SimpleNamespace(metadata={"id": "project"})
        with patch("carapp.features.navigation.checked_path", side_effect=lambda points: points), \
                patch.object(self.feature, "ready_blockers", return_value=[]), \
                patch.object(self.feature, "_busy", return_value=False), \
                patch.object(self.feature, "_launch_points",
                             return_value=(self.feature.fitted_path, "")), \
                patch.object(self.feature._task(), "start_traffic_checkpoint",
                             side_effect=lambda checkpoints: events.append("checkpoint") or True), \
                patch.object(self.session, "submit",
                             side_effect=lambda *args, **kwargs: events.append("submit") or True), \
                patch.object(self.feature._task(), "begin_cruise",
                             side_effect=lambda: events.append("cruise")):
            self.assertTrue(self.feature.launch_route())
        self.assertEqual(events, ["checkpoint", "submit", "cruise"])

    def test_stroke_route_never_arms_a_traffic_checkpoint(self):
        events = []
        self.feature.route_kind = "stroke"
        self.feature.fitted_path = ((.1, .2, 0.), (.6, .2, 0.))
        self.feature.route_checkpoints = (TrafficCheckpoint(46, .6, .2),)
        self.feature.sandbox.project = types.SimpleNamespace(metadata={"id": "project"})
        with patch("carapp.features.navigation.checked_path", side_effect=lambda points: points), \
                patch.object(self.feature, "ready_blockers", return_value=[]), \
                patch.object(self.feature, "_busy", return_value=False), \
                patch.object(self.feature, "_launch_points",
                             return_value=(self.feature.fitted_path, "")), \
                patch.object(self.feature._task(), "start_traffic_checkpoint",
                             side_effect=lambda checkpoints: events.append("checkpoint")), \
                patch.object(self.feature._task(), "stop_traffic_checkpoint",
                             side_effect=lambda **kwargs: events.append("stop")), \
                patch.object(self.session, "submit",
                             side_effect=lambda *args, **kwargs: events.append("submit") or True), \
                patch.object(self.feature._task(), "begin_cruise",
                             side_effect=lambda: events.append("cruise")):
            self.assertTrue(self.feature.launch_route())
        self.assertEqual(events, ["submit", "stop", "cruise"])

    def test_finish_with_fewer_than_two_points_is_refused(self):
        self.dots((.1, .2))
        with patch.object(self.feature, "_apply_dotted") as build:
            self.assertFalse(self.feature.finish_dots())
            build.assert_not_called()
        self.assertTrue(any("至少" in line for line in self.logs))

    def test_clear_route_button_invokes_the_config_save_button(self):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        buttons = [widget for widget in self.feature.dots_bar.winfo_children()
                   if widget.winfo_class() == "Button"]
        texts = [button.cget("text") for button in buttons]
        self.assertIn("清空路线", texts)
        self.assertNotIn("清空打点", texts)
        clear = next(button for button in buttons if button.cget("text") == "清空路线")
        # 保存配置按钮的 command 是 lambda，invoke 会动态取 _save_startup_config。
        with patch.object(self.feature, "_save_startup_config") as save:
            clear.invoke()
        save.assert_called_once_with()

    def test_fresh_start_clears_the_unfinished_chain_too(self):
        self.dots((.1, .2), (.6, .2))
        self.feature._clear_route()      # 保存配置 → _reset_for_fresh_start 走这里
        self.assertEqual(self.feature.dot_chain.points(), ())
        self.assertEqual(self.feature.map_panel.dots, ())
        self.assertEqual(self.feature.drawn_line, ())

    def test_undo_and_clear(self):
        self.dots((.1, .2), (.6, .2))
        self.feature.undo_dot()
        self.assertEqual(self.feature.dot_chain.points(), ((.1, .2),))
        self.feature.clear_dots(notice=False)
        self.assertEqual(self.feature.dot_chain.points(), ())
        self.assertEqual(self.feature.map_panel.dots, ())

    def test_style_switch_back_clears_the_unfinished_chain(self):
        self.dots((.1, .2), (.6, .2))
        self.feature.route_style.set("手绘路线")
        self.feature._on_style_changed()
        self.assertEqual(self.feature.dots_bar.winfo_manager(), "")
        self.assertEqual(self.feature.dot_chain.points(), ())
        self.assertEqual(self.feature.map_panel.dots, ())


if __name__ == "__main__":
    unittest.main()
