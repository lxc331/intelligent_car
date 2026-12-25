"""Saved-map classification, coordinate transforms and navigation selection."""
import math
from pathlib import Path
import tempfile
import time
import tkinter as tk
import types
import unittest
from unittest.mock import patch

from carapp.core.map_data import MapModel
from carapp.core.navigation_map import load_navigation_map, valid_target
from carapp.core.road_network import parse_road_network
from carapp.ui.navigation_map import NavigationMapPanel


class NavigationMapTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def write_map(self, pixels=bytes([0, 205, 254, 254, 0, 254]), *, width=3,
                  height=2, metadata="", image="map.pgm"):
        (self.directory / image).write_bytes(("P5\n%d %d\n255\n" % (width, height)).encode() + pixels)
        path = self.directory / "map.yaml"
        path.write_text("image: %s\nresolution: 0.1\norigin: [1, 2, 0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n%s" % (image, metadata),
                        encoding="utf-8")
        return path

    def test_pgm_y_flip_unknown_and_canonical_round_trip(self):
        bundle = load_navigation_map(self.write_map())
        self.assertEqual(bundle.grid_message["data"], (0, 100, 0, 100, -1, 0))
        self.assertEqual(bundle.source_path.name, "map.yaml")
        self.assertEqual(bundle.as_upload()["image_bytes"], bundle.image_bytes)
        (self.directory / "map.pgm").write_bytes(bundle.image_bytes)
        (self.directory / "map.yaml").write_text(bundle.yaml_text, encoding="utf-8")
        round_trip = load_navigation_map(self.directory / "map.yaml")
        self.assertEqual(round_trip.grid_message, bundle.grid_message)

    def test_negate_changes_occupied_and_free(self):
        path = self.write_map(bytes([0, 255]), width=2, height=1)
        path.write_text(path.read_text().replace("negate: 0", "negate: 1"))
        self.assertEqual(load_navigation_map(path).grid_message["data"], (0, 100))

    def test_rotated_origin_and_target_validation(self):
        path = self.write_map(bytes([254, 0, 205]), width=3, height=1)
        path.write_text(path.read_text().replace("[1, 2, 0]", "[1, 2, %s]" % (math.pi / 2)))
        bundle = load_navigation_map(path)
        self.assertTrue(valid_target(bundle, .95, 2.05))
        self.assertFalse(valid_target(bundle, .95, 2.15))
        self.assertFalse(valid_target(bundle, .95, 2.25))
        self.assertFalse(valid_target(bundle, .95, 2.35))
        self.assertFalse(valid_target(bundle, float("nan"), 2.05))
        with self.assertRaisesRegex(ValueError, "轴对齐"):
            bundle.as_upload()

    def test_full_turn_origin_can_upload_as_axis_aligned(self):
        path = self.write_map()
        path.write_text(path.read_text().replace("[1, 2, 0]", "[1, 2, %s]" % (2 * math.pi)))
        self.assertIn("image_bytes", load_navigation_map(path).as_upload())

    def test_png_uses_channel_mean_and_humble_trinary_alpha(self):
        from PIL import Image
        image = Image.new("RGBA", (2, 1))
        image.putdata([(0, 0, 0, 255), (255, 255, 255, 0)])
        path = self.write_map(width=2, height=1)
        image.save(self.directory / "map.png")
        path.write_text(path.read_text().replace("map.pgm", "map.png"))
        # Humble averages alpha with RGB in trinary: opaque black is occupied;
        # transparent white is unknown, rather than assuming white means free.
        self.assertEqual(load_navigation_map(path).grid_message["data"], (100, -1))

    def test_invalid_metadata_and_unsafe_tags_rejected(self):
        path = self.write_map()
        original = path.read_text()
        for replacement in ("resolution: .nan", "resolution: 0", "resolution: true"):
            with self.subTest(value=replacement):
                path.write_text(original.replace("resolution: 0.1", replacement))
                with self.assertRaises(ValueError):
                    load_navigation_map(path)
        for suffix in ("mode: scale", "mode: raw", "origin: [0, 0, 0]", "x: !!python/object/apply:os.system ['echo bad']"):
            with self.subTest(value=suffix):
                path.write_text(original + "\n" + suffix)
                with self.assertRaises(ValueError):
                    load_navigation_map(path)

    def test_oversize_image_rejected_before_pixel_conversion(self):
        from unittest.mock import patch
        path = self.write_map()
        with patch("carapp.core.navigation_map.MapModel.MAX_CELLS", 2):
            with self.assertRaisesRegex(ValueError, "尺寸"):
                load_navigation_map(path)


class NavigationMapUITests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.model = MapModel()
        self.model.accept_map({"header": {"frame_id": "map"},
                               "info": {"width": 4, "height": 3, "resolution": .1,
                                        "origin": {"position": {"x": 2., "y": 3., "z": 0.},
                                                   "orientation": {"x": 0., "y": 0.,
                                                                   "z": math.sin(.35), "w": math.cos(.35)}}},
                               "data": (0,) * 11 + (100,)}, 1.)
        self.selections = []
        self.panel = NavigationMapPanel(self.root, self.model,
                                        lambda *args: self.selections.append(args))
        self.panel.pack(fill="both", expand=True)
        self.panel.on_tick()

    def tearDown(self):
        self.panel.on_close()
        self.root.destroy()

    def test_world_canvas_inverse_with_rotated_origin_zoom_and_pan(self):
        self.panel._zoom = 3.2
        self.panel._pan = (123., -56.)
        grid = self.model.snapshot()["grid"]
        point = (2.1, 3.15)
        xy = self.panel._point(*point, self.panel._geometry())
        actual = self.panel.canvas_to_world(*xy)
        self.assertAlmostEqual(actual[0], point[0])
        self.assertAlmostEqual(actual[1], point[1])
        self.assertTrue(valid_target(grid, *point))

    def test_network_gesture_respects_rotation_and_drops_stale_releases(self):
        from carapp.core.network_editor import NetworkEditor
        from carapp.core.road_network import RoadNetwork, RoadNode
        from tests.test_network_editor import project_with, corridor_grid

        panel = self.panel
        panel.canvas.winfo_width = lambda: 600
        panel.canvas.winfo_height = lambda: 400
        project = project_with(corridor_grid())
        project.network = RoadNetwork([RoadNode(0, 2.1, 2.8)])
        editor = NetworkEditor(project)
        panel.enable_node_drag(lambda: editor, lambda _: panel.set_network(editor.network()),
                               lambda *_: None)
        panel.set_network(project.network)
        panel.set_mode("network")
        panel._zoom = 2.
        panel._pan = (34., -5.)

        def event(x, y):
            px, py = panel._point(x, y, panel._geometry())
            return types.SimpleNamespace(x=px, y=py)

        press, end = event(2.1, 2.8), event(2.13, 2.75)
        panel._draw_start(press)
        panel._draw_finish(end)
        self.assertAlmostEqual(editor.nodes[0][0], 2.13)
        self.assertAlmostEqual(editor.nodes[0][1], 2.75)
        panel._draw_start(end)
        panel._draw_move(press)
        panel.set_mode("dots")
        panel.set_mode("network")
        panel._draw_finish(press)
        self.assertAlmostEqual(editor.nodes[0][0], 2.13)
        panel._draw_start(end)
        panel._draw_move(press)
        panel.set_model(self.model)
        panel.on_tick()
        panel._draw_finish(press)
        self.assertAlmostEqual(editor.nodes[0][1], 2.75)
        self.assertFalse(self.selections)

    def test_current_car_has_coordinates_heading_and_can_be_centered(self):
        self.model.accept_map_pose((2.1,3.15,.7),time.monotonic())
        self.panel.set_localization(True)
        self.panel._pan=(200.,-100.)
        with patch.object(self.panel.canvas,'winfo_width',return_value=600), \
                patch.object(self.panel.canvas,'winfo_height',return_value=400):
            self.panel.on_tick()
            self.assertTrue(self.panel.canvas.find_withtag('vehicle'))
            text=self.panel.canvas.itemcget(self.panel.canvas.find_withtag('nav_vehicle_text')[0],'text')
            self.assertIn('当前小车',text)
            self.assertIn('x=2.10',text)
            self.assertIn('y=3.15',text)
            self.assertTrue(self.panel.center_vehicle())
            point=self.panel._point(2.1,3.15,self.panel._geometry())
            self.assertAlmostEqual(point[0],300.)
            self.assertAlmostEqual(point[1],200.)

    def test_initial_pose_is_never_presented_as_current_localization(self):
        self.model.accept_map_pose((2.1,3.15,.7),time.monotonic())
        self.panel.set_initial((2.1,3.15,.7))
        self.panel.set_localization(False,'等待雷达确认')
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag('vehicle'))
        self.assertTrue(self.panel.canvas.find_withtag('nav_initial'))
        self.assertIn('未定位',self.panel.pose_label.cget('text'))
        self.assertEqual(self.panel.center_button.cget('state'),'disabled')

    def test_expired_coordinates_are_labeled_as_last_position(self):
        self.model.accept_map_pose((2.1,3.15,.7),time.monotonic()-3.)
        self.panel.set_localization(True)
        self.panel.on_tick()
        self.assertIn('上次位置',self.panel.pose_label.cget('text'))
        text=self.panel.canvas.itemcget(self.panel.canvas.find_withtag('nav_vehicle_text')[0],'text')
        self.assertIn('已过期',text)

    def test_free_selection_drag_heading_and_occupied_rejection(self):
        self.panel._zoom = 100.
        geometry = self.panel._geometry()
        origin = self.model.snapshot()["grid"]["origin"]
        def world(col, row):
            c, s = math.cos(origin[2]), math.sin(origin[2])
            return origin[0] + c * col * .1 - s * row * .1, origin[1] + s * col * .1 + c * row * .1
        start = self.panel._point(*world(.5, .5), geometry)
        end = self.panel._point(*world(2.5, .5), geometry)
        self.panel._select_start(types.SimpleNamespace(x=start[0], y=start[1]))
        self.panel._select_move(types.SimpleNamespace(x=end[0], y=end[1]))
        self.panel._select_finish(types.SimpleNamespace(x=end[0], y=end[1]))
        self.assertEqual(len(self.selections), 1)
        self.assertEqual(self.selections[0][0], "goal")
        self.assertAlmostEqual(self.selections[0][3], .7)
        occupied = self.panel._point(*world(3.5, 2.5), geometry)
        event = types.SimpleNamespace(x=occupied[0], y=occupied[1])
        self.panel._select_start(event)
        self.panel._select_finish(event)
        self.assertEqual(len(self.selections), 1)
        self.assertTrue(self.panel._selection_error)

    def test_setters_defer_overlay_render_until_tick(self):
        self.panel.set_plan([(2., 3.), (2.1, 3.1)])
        self.panel.set_goal((2.1, 3.1, 0.))
        self.panel.set_initial((2.05, 3.05, .4))
        self.assertFalse(self.panel.canvas.find_withtag("nav_path"))
        self.panel.on_tick()
        self.assertTrue(self.panel.canvas.find_withtag("nav_path"))
        self.assertTrue(self.panel.canvas.find_withtag("nav_goal"))
        self.assertTrue(self.panel.canvas.find_withtag("nav_initial"))
        self.panel.set_goal(None)
        self.panel.set_plan([])
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag("nav_path"))
        self.assertFalse(self.panel.canvas.find_withtag("nav_goal"))

    def test_auto_candidates_render_together_and_mark_the_selection(self):
        hybrid = ((2.05, 3.05), (2.15, 3.05), (2.25, 3.05))
        bfs = ((2.05, 3.05), (2.15, 3.02), (2.25, 3.05))
        astar = ((2.05, 3.05), (2.15, 3.08), (2.25, 3.05))
        self.panel.set_auto_candidates(
            {"hybrid": hybrid, "bfs": bfs, "astar": astar},
            "astar")
        self.panel.on_tick()
        self.assertEqual(len(self.panel.canvas.find_withtag("nav_auto")), 3)
        selected = self.panel.canvas.find_withtag("nav_auto_selected")
        self.assertEqual(len(selected), 1)
        self.assertEqual(float(self.panel.canvas.itemcget(selected[0], "width")), 4.)
        self.panel.set_auto_candidates({}, None)
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag("nav_auto"))

    def test_road_network_overlay_route_and_start_marker_render_on_tick(self):
        network = parse_road_network("waypoints:\n"
            "  - id: 0\n    pose: [2.1, 3.15, 0.0]\n    to: [1]\n"
            "    traffic_light: true\n"
            "  - id: 1\n    pose: [2.4, 3.15]\n    to: []\n")
        self.panel.set_network(network)
        self.panel.set_start((2.1, 3.15, 0.), 0)
        self.panel.set_route((0, 1))
        self.panel.set_plan(network.dense_path((0, 1)))
        self.assertFalse(self.panel.canvas.find_withtag("nav_network"))
        self.panel.on_tick()
        self.assertTrue(self.panel.canvas.find_withtag("nav_network"))
        self.assertTrue(self.panel.canvas.find_withtag("nav_start"))
        self.assertTrue(self.panel.canvas.find_withtag("nav_path"))
        self.assertTrue(self.panel.canvas.find_withtag("nav_traffic"))
        network_item = self.panel.canvas.find_withtag("nav_network")[0]
        self.assertEqual(self.panel.canvas.itemcget(network_item, "arrow"), "last")
        route_item = self.panel.canvas.find_withtag("nav_route")[0]
        self.assertEqual(self.panel.canvas.itemcget(route_item, "arrow"), "last")
        self.panel.set_network(None)
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag("nav_network"))
        self.assertFalse(self.panel.canvas.find_withtag("nav_start"))

    def test_dotted_route_edges_are_not_redrawn_as_raw_gray_lines(self):
        network = parse_road_network("waypoints:\n"
            "  - id: 0\n    pose: [2.1, 3.15]\n    to: [1]\n"
            "  - id: 1\n    pose: [2.4, 3.15]\n    to: []\n")
        self.panel.set_network(network)
        self.panel.set_dots(((2.1, 3.15, 0), (2.4, 3.15, 1)))
        self.panel.on_tick()
        self.assertTrue(self.panel.canvas.find_withtag("nav_route"))
        self.assertFalse(self.panel.canvas.find_withtag("nav_drawn"))

    def test_final_dots_keep_labels_but_do_not_overlay_the_raw_corner(self):
        network = parse_road_network("waypoints:\n"
            "  - id: 0\n    pose: [2.05, 3.05]\n    to: [1]\n"
            "  - id: 1\n    pose: [2.3, 3.05]\n    to: [2]\n"
            "  - id: 2\n    pose: [2.3, 3.25]\n    to: []\n")
        self.panel.set_network(network)
        self.panel.set_dots([(n.x, n.y, n.id) for n in network], final=True)
        self.panel.set_fitted(((2.05, 3.05), (2.25, 3.06), (2.29, 3.1), (2.3, 3.25)))
        self.panel.on_tick()
        self.assertTrue(self.panel.canvas.find_withtag('nav_fitted'))
        self.assertFalse(self.panel.canvas.find_withtag('nav_route'))
        tags = self.panel.canvas.find_withtag('nav_dots')
        self.assertTrue(tags)
        self.assertNotIn('line', [self.panel.canvas.type(item) for item in tags])
        self.panel.clear_route_overlays()
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag('nav_dots'))
        self.assertFalse(self.panel.canvas.find_withtag('nav_fitted'))

    def test_right_to_left_edges_put_the_arrow_at_the_target_endpoint(self):
        network = parse_road_network("waypoints:\n"
            "  - id: 0\n    pose: [2.4, 3.15]\n    to: [1]\n"
            "  - id: 1\n    pose: [2.1, 3.15]\n    to: []\n")
        self.panel.set_network(network)
        self.panel.set_route((0, 1))
        self.panel.set_plan(network.dense_path((0, 1)))
        self.panel.on_tick()
        route_item = self.panel.canvas.find_withtag("nav_route")[0]
        self.assertEqual(self.panel.canvas.itemcget(route_item, "arrow"), "last")

    def test_replacing_model_clears_same_revision_raster_and_partial_selection(self):
        self.panel._select_start(types.SimpleNamespace(x=3, y=4))
        replacement = MapModel()
        message = {"header": {"frame_id": "map"},
                   "info": {"width": 4, "height": 3, "resolution": .1,
                            "origin": {"position": {"x": 0., "y": 0., "z": 0.},
                                       "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}}},
                   "data": (100,) * 12}
        replacement.accept_map(message, 2.)
        self.assertEqual(replacement.snapshot()["grid"]["revision"], self.panel._source_revision)
        self.panel.set_model(replacement)
        self.assertIsNone(self.panel._source_revision)
        self.assertIsNone(self.panel._selection)
        self.panel.on_tick()
        self.assertEqual(self.panel._grid["data"], (100,) * 12)

    def test_pan_mode_and_empty_model_never_select_a_target(self):
        self.panel.set_mode("pan")
        event = types.SimpleNamespace(x=20, y=30)
        self.panel._select_start(event)
        self.panel._select_move(types.SimpleNamespace(x=50, y=60))
        self.panel._select_finish(event)
        self.assertEqual(self.panel._pan, (30., 30.))
        self.assertFalse(self.selections)
        self.panel.set_model(MapModel())
        self.panel.set_mode("initial")
        self.panel._select_start(event)
        self.panel._select_finish(event)
        self.assertIsNone(self.panel.canvas_to_world(20, 30))
        self.assertFalse(self.selections)


class NavigationMapDrawingTests(unittest.TestCase):
    """左键按下→移动实时轨迹→抬笔回调，以及三层结果线的渲染与清理。"""

    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.model = MapModel()
        self.model.accept_map({"header": {"frame_id": "map"},
                               "info": {"width": 4, "height": 3, "resolution": .1,
                                        "origin": {"position": {"x": 2., "y": 3., "z": 0.},
                                                   "orientation": {"x": 0., "y": 0.,
                                                                   "z": math.sin(.35), "w": math.cos(.35)}}},
                               "data": (0,) * 11 + (100,)}, 1.)
        self.strokes = []
        self.panel = NavigationMapPanel(self.root, self.model,
                                        on_draw=lambda points: self.strokes.append(points))
        self.panel.pack(fill="both", expand=True)
        self.panel._zoom = 100.
        # 真实 App 由 NavigationFeature._bind_task 切到 draw；直接构造面板要显式设。
        self.panel.set_mode("draw")
        self.panel.on_tick()

    def tearDown(self):
        self.panel.on_close()
        self.root.destroy()

    def event(self, col, row):
        geometry = self.panel._geometry()
        origin = self.model.snapshot()["grid"]["origin"]
        c, s = math.cos(origin[2]), math.sin(origin[2])
        x = origin[0] + c * col * .1 - s * row * .1
        y = origin[1] + s * col * .1 + c * row * .1
        px, py = self.panel._point(x, y, geometry)
        return types.SimpleNamespace(x=px, y=py)

    def test_press_move_release_show_live_track_then_callback(self):
        start, middle, end = self.event(.5, .5), self.event(1.5, .5), self.event(2.5, .5)
        self.panel._draw_start(start)
        self.panel._draw_move(middle)
        self.panel._draw_move(end)
        self.assertGreaterEqual(len(self.panel._drawing), 2)
        self.panel.on_tick()
        self.assertTrue(self.panel.canvas.find_withtag("nav_draw"))
        self.panel._draw_finish(end)
        self.assertEqual(len(self.strokes), 1)
        self.assertGreaterEqual(len(self.strokes[0]), 2)
        self.assertEqual(self.panel._drawing, ())
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag("nav_draw"))

    def test_draw_start_is_ignored_when_can_draw_says_no(self):
        """「启用导航」进行中不能起笔：连实时轨迹都不该出现。"""
        self.panel.can_draw = lambda: False
        self.panel._draw_start(self.event(.5, .5))
        self.assertEqual(self.panel._drawing, ())
        self.panel.on_tick()
        self.assertFalse(self.panel.canvas.find_withtag("nav_draw"))
        self.panel._draw_finish(self.event(.6, .5))
        self.assertEqual(self.strokes, [])

    def test_three_route_layers_render_and_clear(self):
        line = [(2.05, 3.05), (2.15, 3.05), (2.25, 3.05)]
        self.panel.set_drawn_line(line)
        self.panel.set_fitted(line)
        self.panel.set_snapped(line)
        self.panel.on_tick()
        for tag in ("nav_drawn", "nav_fitted", "nav_snapped"):
            self.assertTrue(self.panel.canvas.find_withtag(tag))
        self.panel.set_drawn_line(())
        self.panel.set_fitted(())
        self.panel.set_snapped(())
        self.panel.on_tick()
        for tag in ("nav_drawn", "nav_fitted", "nav_snapped"):
            self.assertFalse(self.panel.canvas.find_withtag(tag))

    def test_pan_bindings_are_enabled_by_default(self):
        for sequence in ("<ButtonPress-2>", "<B2-Motion>", "<ButtonRelease-2>",
                         "<ButtonPress-3>", "<B3-Motion>", "<ButtonRelease-3>"):
            self.assertTrue(self.panel.canvas.bind(sequence),
                            '右键/中键平移应默认启用：%s' % sequence)
        self.assertTrue(self.panel.canvas.bind("<MouseWheel>"), '滚轮缩放应保留')
        self.assertTrue(self.panel.canvas.bind("<ButtonPress-1>"), '左键绘制应保留')

    def test_right_drag_pans_without_mode_switch(self):
        self.assertNotEqual(self.panel.mode, "pan", '平移不应依赖切换模式')
        before = tuple(self.panel._pan)
        self.panel._drag_start(types.SimpleNamespace(x=100, y=100))
        self.panel._drag_move(types.SimpleNamespace(x=140, y=130))
        self.panel._pan_finish(types.SimpleNamespace(x=140, y=130))
        self.assertEqual(self.panel._pan, (before[0] + 40, before[1] + 30))
        self.assertIsNone(self.panel._drag)

    def test_temporary_mode_delegates_left_button_to_selection(self):
        poses = []
        self.panel.on_pose = lambda *args: poses.append(args)
        self.panel.set_mode("initial")
        event = self.event(.5, .5)
        self.panel._draw_start(event)
        self.panel._draw_finish(event)
        self.assertEqual(len(poses), 1)
        self.assertEqual(poses[0][0], "initial")
        self.assertEqual(self.strokes, [], '临时模式下左键不应触发绘制')
        self.assertEqual(self.panel._drawing, ())


if __name__ == "__main__":
    unittest.main()
