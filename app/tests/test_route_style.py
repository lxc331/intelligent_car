"""路线规划方式下拉与打点提交链路（复用导航页的离线装配）。"""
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
        for point in points:
            self.feature.on_point(point)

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
        self.assertEqual(self.feature.map_panel.dots, ((.1, .2), (.6, .2)))
        self.assertIn("已打点 2 个", self.feature.dot_label.cget("text"))

    def test_finish_densifies_segments_before_submitting(self):
        self.dots((.1, .2), (.6, .2), (.6, .7))
        with patch.object(self.feature, "_apply_stroke", return_value=True) as apply_stroke:
            self.assertTrue(self.feature.finish_dots())
            stroke = apply_stroke.call_args[0][0]
        self.assertEqual(stroke[0], (.1, .2))
        self.assertEqual(stroke[-1], (.6, .7))
        self.assertGreater(len(stroke), 10, "两个节点之间也要插值，不能只校验顶点")
        self.assertEqual(apply_stroke.call_args[1], {"label": "已打点"})
        self.assertEqual(len(self.feature.dot_chain), 0, "提交成功后清空链")

    def test_finish_with_fewer_than_two_points_is_refused(self):
        self.dots((.1, .2))
        with patch.object(self.feature, "_apply_stroke") as apply_stroke:
            self.assertFalse(self.feature.finish_dots())
            apply_stroke.assert_not_called()
        self.assertTrue(any("至少" in line for line in self.logs))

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
