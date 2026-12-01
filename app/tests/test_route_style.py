"""路线规划方式下拉与打点提交链路（复用导航页的离线装配）。"""
import types
import unittest
from unittest.mock import patch

from carapp.features.navigation import HINT_DOTS, HINT_STROKE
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
        self.assertEqual(self.feature.hint.cget("text"), HINT_STROKE)

    def test_menu_switches_map_mode_controls_and_persists_the_choice(self):
        self.feature.route_style.set("打点路线")
        self.feature._on_style_changed()
        self.assertEqual(self.feature.mode.get(), "dots")
        self.assertEqual(self.feature.map_panel.mode, "dots")
        self.assertEqual(self.feature.dots_bar.winfo_manager(), "pack")
        self.assertEqual(self.feature.hint.cget("text"), HINT_DOTS)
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
        self.assertEqual(self.feature.hint.cget("text"), HINT_STROKE)
        self.assertEqual(self.feature.dot_chain.points(), ())
        self.assertEqual(self.feature.map_panel.dots, ())


if __name__ == "__main__":
    unittest.main()
