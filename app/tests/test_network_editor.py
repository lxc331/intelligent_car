"""Hand-built road graph: edits are checked against the project keep-out mask."""
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from carapp.core.network_editor import NetworkEditor
from carapp.core.sandbox_project import load_project

APP = Path(__file__).resolve().parent.parent
FIXTURE = APP / "savedMap" / "sandbox_nav_ready_20261101"


def corridor_grid(width=60, height=60, resolution=.05, walls=(19, 33)):
    """Two vertical walls with a free corridor between them."""
    data = [0] * (width * height)
    for row in range(height):
        for column in walls:
            data[row * width + column] = 100
    return dict(width=width, height=height, resolution=resolution, origin=(0., 0., 0.), data=data)


def project_with(grid):
    """Minimal stand-in: the editor only reaches .keepout.grid and .network."""
    from carapp.core.road_network import RoadNetwork, RoadNode

    class Bundle:
        def __init__(self, grid):
            self.grid = grid

    class FakeProject:
        def __init__(self):
            self.path = Path("fake/sandbox.json")
            self.keepout = Bundle(grid)
            self.network = RoadNetwork([])
            self.metadata = {}

    return FakeProject()


class NetworkEditorTests(unittest.TestCase):
    def setUp(self):
        self.grid = corridor_grid()
        self.editor = NetworkEditor(project_with(self.grid))

    def test_clearing_and_rebuilding_a_network_works(self):
        editor = NetworkEditor(project_with(self.grid))
        self.assertIn("已清空", editor.clear())
        self.assertEqual(len(editor.nodes), 0)
        self.assertFalse(editor.edges)
        with self.assertRaises(ValueError):
            editor.save()  # a blank graph has nothing to save yet
        first, error = editor.add_node(1.3, .4)
        self.assertIsNotNone(first, error)
        second, error = editor.add_node(1.3, 1.2)
        self.assertIsNotNone(second, error)
        ok, message = editor.connect(first, second)
        self.assertTrue(ok, message)

    def test_node_on_obstacle_is_allowed_but_unknown_or_outside_is_rejected(self):
        node_id, error = self.editor.add_node(.99, .5)   # on the wall column
        self.assertIsNotNone(node_id, error)
        unknown = corridor_grid()
        unknown["data"][10 * unknown["width"] + 10] = -1
        editor = NetworkEditor(project_with(unknown))
        node_id, error = editor.add_node(.5, .5)
        self.assertIsNone(node_id)
        self.assertIn("未知区域或地图外", error)

    def test_second_node_within_8cm_is_refused(self):
        self.assertIsNotNone(self.editor.add_node(1.3, .5)[0])
        node_id, error = self.editor.add_node(1.32, .5)
        self.assertIsNone(node_id)
        self.assertIn("8 cm", error)

    def test_edge_along_the_corridor_reports_its_width(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        ok, message = self.editor.connect(left, right)
        self.assertTrue(ok, message)
        self.assertIn("最窄", message)
        self.assertGreater(self.editor.edge_widths()["%d:%d" % (left, right)], 0.)

    def test_edge_across_the_wall_is_allowed_and_reports_zero_width(self):
        left, _ = self.editor.add_node(.5, .5)
        right, _ = self.editor.add_node(2.5, .5)
        ok, message = self.editor.connect(left, right)
        self.assertTrue(ok, message)
        self.assertEqual(self.editor.edge_widths()["%d:%d" % (left, right)], 0.)

    def test_removing_a_node_also_drops_its_edges(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        self.assertTrue(self.editor.connect(left, right)[0])
        self.assertEqual(self.editor.remove_node(left), "")
        self.assertEqual(self.editor.edges, set())
        self.assertNotIn(left, self.editor.nodes)

    def test_saving_without_edges_is_refused(self):
        self.editor.add_node(1.3, .5)
        with self.assertRaises(ValueError):
            self.editor.save()

    def test_connections_are_directed_and_reverse_can_be_added_separately(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        self.assertTrue(self.editor.connect(left, right)[0])
        self.assertEqual(self.editor.directed_edges, {(left, right)})
        self.assertTrue(self.editor.connect(right, left)[0])
        self.assertEqual(self.editor.directed_edges,
                         {(left, right), (right, left)})
        ok, message = self.editor.connect(left, right)
        self.assertFalse(ok)
        self.assertIn("方向连过", message)

    def test_traffic_light_flag_toggles_and_is_kept_in_the_network(self):
        node_id, error = self.editor.add_node(1.3, .5)
        self.assertIsNotNone(node_id, error)
        enabled, error = self.editor.toggle_traffic_light(node_id)
        self.assertTrue(enabled)
        self.assertEqual(error, "")
        self.assertTrue(self.editor.network().node(node_id).traffic_light)
        enabled, error = self.editor.toggle_traffic_light(node_id)
        self.assertFalse(enabled)
        self.assertEqual(error, "")
        self.assertFalse(self.editor.network().node(node_id).traffic_light)

    def test_pickup_and_dropoff_each_allow_only_one_selected_node(self):
        first, _ = self.editor.add_node(1.3, .5)
        second, _ = self.editor.add_node(1.3, 1.5)
        third, _ = self.editor.add_node(1.3, 2.5)

        self.assertEqual(self.editor.toggle_pickup_point(first), (True, ""))
        self.assertTrue(self.editor.network().node(first).pickup_point)
        self.assertEqual(self.editor.toggle_pickup_point(second), (True, ""))
        graph = self.editor.network()
        self.assertFalse(graph.node(first).pickup_point)
        self.assertTrue(graph.node(second).pickup_point)
        self.assertEqual(self.editor.toggle_pickup_point(second), (False, ""))
        self.assertFalse(self.editor.network().node(second).pickup_point)

        self.assertEqual(self.editor.toggle_dropoff_point(second), (True, ""))
        self.assertEqual(self.editor.toggle_dropoff_point(third), (True, ""))
        graph = self.editor.network()
        self.assertFalse(graph.node(second).dropoff_point)
        self.assertTrue(graph.node(third).dropoff_point)

    def test_removing_marked_node_clears_pickup_and_dropoff(self):
        pickup, _ = self.editor.add_node(1.3, .5)
        dropoff, _ = self.editor.add_node(1.3, 1.5)
        self.editor.toggle_pickup_point(pickup)
        self.editor.toggle_dropoff_point(dropoff)
        self.editor.remove_node(pickup)
        self.editor.remove_node(dropoff)
        self.assertFalse(self.editor.pickup_points)
        self.assertFalse(self.editor.dropoff_points)

    def test_curve_connection_keeps_only_the_two_endpoint_nodes(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        before = len(self.editor.nodes)
        ok, message = self.editor.connect_curve(left, right, 1)
        self.assertTrue(ok, message)
        self.assertIn("左弯", message)
        self.assertEqual(len(self.editor.nodes), before)
        network = self.editor.network()
        self.assertIsNotNone(network.curve(left, right))
        points = network.dense_path((left, right), step=.05)
        self.assertGreater(len(points), 2)
        self.assertTrue(any(point[0] < 1.3 for point in points))
        self.assertTrue(all(length <= 2.0 for _source, _target, length in network.edges()))

    def test_removing_edge_by_two_nodes_also_drops_curve_and_width(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        self.assertTrue(self.editor.connect_curve(left, right, 1)[0])
        key = (min(left, right), max(left, right))
        self.assertIn((left, right), self.editor.curves)
        self.assertIn(key, self.editor.widths)
        self.assertEqual(self.editor.remove_edge(right, left), "")
        self.assertNotIn(key, self.editor.edges)
        self.assertNotIn((left, right), self.editor.curves)
        self.assertNotIn(key, self.editor.widths)
        self.assertIsNone(self.editor.network().curve(left, right))

    def test_left_and_right_curves_bend_to_opposite_sides(self):
        def midpoint(bend):
            editor = NetworkEditor(project_with(corridor_grid()))
            left, _ = editor.add_node(1.3, .5)
            right, _ = editor.add_node(1.3, 1.5)
            self.assertTrue(editor.connect_curve(left, right, bend)[0])
            cx, cy = editor.network().curve(left, right)
            return cx, cy

        left_curve = midpoint(1)
        right_curve = midpoint(-1)
        self.assertLess(left_curve[0], 1.3)
        self.assertGreater(right_curve[0], 1.3)

    def test_reverse_directions_keep_separate_curve_controls(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        self.assertTrue(self.editor.connect_curve(left, right, 1)[0])
        self.assertTrue(self.editor.connect_curve(right, left, 1)[0])
        network = self.editor.network()
        forward = network.curve(left, right)
        reverse = network.curve(right, left)
        self.assertIsNotNone(forward)
        self.assertIsNotNone(reverse)
        self.assertNotEqual(forward, reverse)

    def test_loaded_one_way_edges_are_not_rewritten_as_two_way(self):
        from carapp.core.road_network import RoadNetwork, RoadNode

        project = project_with(self.grid)
        project.network = RoadNetwork([
            RoadNode(1, 1.3, .5, to=(2,)),
            RoadNode(2, 1.3, 1.5),
        ])
        project.metadata = {"edge_widths": {"1:2": .4}}
        editor = NetworkEditor(project)
        self.assertEqual(editor.directed_edges, {(1, 2)})
        self.assertEqual(
            [(source, target) for source, target, _metres in editor.network().edges()],
            [(1, 2)],
        )
        self.assertEqual(editor.edge_widths(), {"1:2": .4})

    def test_new_manual_connection_uses_click_order_as_one_way(self):
        left, _ = self.editor.add_node(1.3, .5)
        right, _ = self.editor.add_node(1.3, 1.5)
        self.assertTrue(self.editor.connect(left, right)[0])
        self.assertEqual(self.editor.directed_edges, {(left, right)})
        self.assertNotIn((right, left), self.editor.directed_edges)

    def test_move_follows_incoming_and_outgoing_curves_and_restores_metadata(self):
        from carapp.core.road_network import RoadNetwork, RoadNode
        project = project_with(self.grid)
        project.network = RoadNetwork([
            RoadNode(0, 1.2, .5, .7, (1, 2), "入口", True, ((1, 1.05, .8),),
                     turns=((1, "right"), (2, "left"))),
            RoadNode(1, 1.2, 1.5, to=(0,), curves=((0, 1.38, 1.2),), turns=((0, "right"),)),
            RoadNode(2, 1.6, .5, to=(3,)),
            RoadNode(3, 1.6, 1.5),
        ])
        project.metadata["edge_widths"] = {"0:1": .43, "1:0": .35, "0:2": .2, "2:3": .77}
        editor = NetworkEditor(project)
        before = editor.network()
        widths = editor.edge_widths()
        draft = editor.preview_move(0, 1.4, .7)
        self.assertFalse(draft.error)
        self.assertEqual(editor.network().text(), before.text())
        self.assertEqual(editor.move_node(0, 1.4, .7), "")
        after = editor.network()
        self.assertEqual(after.text(), draft.network.text())
        self.assertEqual(after.node(0).pose, (1.4, .7, .7))
        self.assertEqual(after.node(0).name, "入口")
        self.assertTrue(after.node(0).traffic_light)
        self.assertEqual(after.turn(0, 1), "right")
        self.assertEqual(after.turn(0, 2), "left")
        self.assertEqual(after.turn(1, 0), "right")
        self.assertEqual(after.node(2), before.node(2))
        self.assertEqual(editor.edge_widths()["2:3"], .77)
        self.assertEqual(editor.directed_edges, {(0, 1), (1, 0), (0, 2), (2, 3)})
        self.assertIsNone(after.curve(0, 2))
        self.assertNotEqual(after.length(0, 2), before.length(0, 2))
        for a, b in ((0, 1), (1, 0)):
            def relative(graph):
                start = complex(*graph.node(a).pose[:2])
                end = complex(*graph.node(b).pose[:2])
                return (complex(*graph.curve(a, b)) - start) / (end - start)
            self.assertAlmostEqual(relative(before), relative(after))
            self.assertEqual(editor.widths[a, b], draft.widths[a, b])
        self.assertEqual(editor.undo_move(), 0)
        self.assertEqual(editor.network().text(), before.text())
        self.assertEqual(editor.edge_widths(), widths)
        self.assertIsNone(editor.undo_move())

    def test_deleted_turns_do_not_reappear_on_reconnect_or_rebuild(self):
        editor = self.editor
        a, b, c = [editor.add_node(1.3, y)[0] for y in (.5, 1., 1.5)]
        for start, end in ((a, b), (b, a), (b, c), (c, b)):
            self.assertTrue(editor.connect(start, end)[0])
            editor.turns[start, end] = "left"
        self.assertEqual(editor.remove_edge(a, b), "")
        self.assertTrue(editor.connect(a, b)[0])
        self.assertIsNone(editor.network().turn(a, b))
        self.assertEqual(editor.turns, {(b, c): "left", (c, b): "left"})
        self.assertEqual(editor.remove_node(c), "")
        self.assertFalse(editor.turns)
        editor.turns[a, b] = "right"
        editor.clear()
        self.assertFalse(editor.turns)

    def test_invalid_move_is_atomic_and_does_not_replace_previous_undo(self):
        editor = self.editor
        a, b, c = [editor.add_node(x, .5)[0] for x in (.3, 1.3, 1.6)]
        editor.connect(a, b)
        editor.connect_curve(b, c)
        self.assertEqual(editor.move_node(b, 1.35, .5), "")
        before = editor.network().text(), editor.edge_widths()
        for x, y, reason in ((1.54, .5, "8 cm"), (2.5, .5, "2.0 m"),
                             (-.1, .5, "地图外"), (float("nan"), .5, "无效")):
            with self.subTest(x=x):
                self.assertIn(reason, editor.move_node(b, x, y))
                self.assertEqual((editor.network().text(), editor.edge_widths()), before)
        self.grid["data"][15 * self.grid["width"] + 16] = -1
        self.assertIn("0→1", editor.move_node(b, 1.3, 1.))
        self.assertEqual((editor.network().text(), editor.edge_widths()), before)
        self.assertEqual(editor.undo_move(), b)
        self.assertEqual(editor.nodes[b], (1.3, .5))

    def test_move_across_wall_updates_width_and_does_not_revive_deleted_edges(self):
        a, b = [self.editor.add_node(1.3, y)[0] for y in (.5, 1.5)]
        self.editor.connect(a, b)
        self.assertEqual(self.editor.move_node(a, .7, .5), "")
        self.assertEqual(self.editor.widths[a, b], 0.)
        self.editor.remove_edge(a, b)
        self.assertIsNone(self.editor.undo_move())
        self.assertFalse(self.editor.widths)


@unittest.skipUnless(FIXTURE.is_dir(), "缺少沙盘工程样例")
class RoadEditorWindowTests(unittest.TestCase):
    """The standalone window loads a project and selects nodes on click."""

    def setUp(self):
        import tkinter as tk
        try:
            self.root = tk.Tk()
            self.root.withdraw()
        except tk.TclError as exc:
            self.skipTest("没有图形环境：%s" % exc)

    def tearDown(self):
        self.root.destroy()

    def test_long_path_and_resize_keep_every_tool_visible(self):
        import tkinter as tk
        from carapp.road_editor import RoadEditorWindow

        window = RoadEditorWindow(self.root)
        window.attributes("-alpha", 0.)
        self.assertTrue(window.load(FIXTURE / "sandbox.json"))
        window.path_label.config(text="很长的工程目录/" * 30 + "sandbox.json")
        bar = window.edit_bar

        def controls(parent):
            for child in parent.winfo_children():
                if isinstance(child, (tk.Button, tk.OptionMenu)):
                    yield child
                yield from controls(child)

        tools = list(controls(bar))
        self.assertEqual(len(tools), 11)
        self.assertIn(window.curve_menu, tools)
        buttons = {tool.cget("text"): tool for tool in tools if isinstance(tool, tk.Button)}
        delete = buttons["删除选中节点"]
        self.assertIs(delete.master, buttons["保存路网"].master)
        self.assertIsNot(delete.master, buttons["清空网络"].master)
        for width in (1120, 560, 640, 1120):
            window.geometry(f"{width}x620")
            window.update()
            for tool in tools:
                with self.subTest(width=width, tool=tool.cget("text")):
                    self.assertTrue(tool.winfo_ismapped())
                    self.assertGreaterEqual(tool.winfo_width(), tool.winfo_reqwidth())
                    self.assertGreaterEqual(tool.winfo_height(), tool.winfo_reqheight())
                    x = tool.winfo_rootx() - bar.winfo_rootx()
                    y = tool.winfo_rooty() - bar.winfo_rooty()
                    self.assertTrue(0 <= x <= bar.winfo_width() - tool.winfo_width())
                    self.assertTrue(0 <= y <= bar.winfo_height() - tool.winfo_height())

    def test_header_delete_removes_only_selected_node_and_incident_edges_until_saved(self):
        import tkinter as tk
        from carapp.road_editor import RoadEditorWindow

        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            window = RoadEditorWindow(self.root)
            window.attributes("-alpha", 0.)
            self.assertTrue(window.load(copy / "sandbox.json"))
            delete = next(b for b in window.path_label.master.winfo_children()
                          if isinstance(b, tk.Button) and b.cget("text") == "删除选中节点")
            graph = copy / "road_network.yaml"
            before = graph.read_bytes()
            nodes, edges = set(window.editor.nodes), set(window.editor.edges)
            delete.invoke()
            self.assertIn("先点一个节点", window.info.cget("text"))
            self.assertEqual(set(window.editor.nodes), nodes)
            node, _ = min(edges)
            window._click("network", *window.editor.nodes[node], 0.)
            delete.invoke()
            self.assertIsNone(window.selected)
            self.assertEqual(set(window.editor.nodes), nodes - {node})
            self.assertEqual(set(window.editor.edges), {edge for edge in edges if node not in edge})
            self.assertEqual(graph.read_bytes(), before)
            self.assertTrue(window.load(copy / "sandbox.json"))
            self.assertEqual(set(window.editor.nodes), nodes)
            self.assertEqual(set(window.editor.edges), edges)

    def test_drag_preview_cancel_release_undo_and_delete_mode(self):
        from carapp.road_editor import RoadEditorWindow
        from carapp.ui import theme

        window = RoadEditorWindow(self.root)
        self.assertTrue(window.load(FIXTURE / "sandbox.json"))
        panel = window.map_panel
        panel.canvas.winfo_width = lambda: 800
        panel.canvas.winfo_height = lambda: 600
        panel.on_tick()
        panel._zoom = 4.
        editor = window.editor
        first, second = sorted(editor.edges)[0]
        origin = editor.nodes[first]
        end = (origin[0] + .05, origin[1])

        def event(point, offset=0.):
            x, y = panel._point(*point, panel._geometry())
            return SimpleNamespace(x=x + offset, y=y)

        def drag_to(point):
            panel._draw_start(event(origin, 2.))
            panel._draw_move(event(point, 2.))
            panel.on_tick()

        before = editor.network().text()
        drag_to(end)
        self.assertEqual(editor.network().text(), before)
        self.assertTrue(panel.canvas.find_withtag("nav_node_drag"))
        self.assertFalse(panel.node_drag.preview.error)
        self.assertAlmostEqual(panel.node_drag.preview.network.node(first).x, end[0])
        panel.node_drag.cancel()
        panel._draw_finish(event(end, 2.))
        self.assertEqual(editor.network().text(), before)
        drag_to(editor.nodes[second])
        ring = panel.canvas.find_withtag("nav_node_drag")[0]
        self.assertEqual(panel.canvas.itemcget(ring, "outline"), theme.ERR)
        panel._draw_finish(event(editor.nodes[second], 2.))
        self.assertIn("8 cm", window.info.cget("text"))
        self.assertEqual(editor.network().text(), before)
        drag_to(end)
        panel._draw_finish(event(end, 2.))
        self.assertEqual(window.selected, first)
        self.assertAlmostEqual(editor.nodes[first][0], end[0])
        self.assertAlmostEqual(editor.nodes[first][1], end[1])
        panel.node_drag.undo()
        self.assertEqual(editor.network().text(), before)
        window.begin_delete_edge()
        drag_to(end)
        panel._draw_finish(event(end, 2.))
        self.assertIsNone(window.edge_delete_first)
        self.assertEqual(editor.network().text(), before)

    def test_window_loads_project_and_toggles_selection(self):
        from carapp.road_editor import RoadEditorWindow

        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            window = RoadEditorWindow(self.root)
            try:
                self.assertTrue(window.load(copy / "sandbox.json"))
                self.assertIsNotNone(window.editor)
                self.assertGreater(len(window.editor.nodes), 0)
                node = next(iter(window.editor.nodes))
                x, y = window.editor.nodes[node]
                window._click("network", x, y, 0.)
                self.assertEqual(window.selected, node)
                window.toggle_traffic_light()
                self.assertTrue(window.editor.traffic_light(node))
                window._click("network", x, y, 0.)
                self.assertIsNone(window.selected)
                self.assertIn(FIXTURE.name, window.path_label.cget("text"))
            finally:
                window.destroy()

    def test_open_dialog_starts_in_an_existing_folder(self):
        """APP_DIR is a plain string; joining it must not break the dialog."""
        from pathlib import Path
        from unittest import mock

        from carapp.road_editor import RoadEditorWindow

        window = RoadEditorWindow(self.root)
        try:
            with mock.patch("carapp.road_editor.filedialog.askopenfilename",
                            return_value="") as dialog:
                window.ask_open()
            self.assertEqual(dialog.call_count, 1)
            initial = Path(dialog.call_args.kwargs["initialdir"])
            self.assertTrue(initial.is_dir(), initial)
        finally:
            window.destroy()

    def test_window_deletes_edge_after_selecting_two_nodes(self):
        from carapp.road_editor import RoadEditorWindow

        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            window = RoadEditorWindow(self.root)
            try:
                self.assertTrue(window.load(copy / "sandbox.json"))
                first, second = sorted(window.editor.edges)[0]
                window.begin_delete_edge()
                x, y = window.editor.nodes[first]
                window._click("network", x, y, 0.)
                self.assertEqual(window.edge_delete_first, first)
                x, y = window.editor.nodes[second]
                window._click("network", x, y, 0.)
                self.assertNotIn((min(first, second), max(first, second)),
                                 window.editor.edges)
                self.assertFalse(window.edge_delete_mode)
                self.assertIsNone(window.selected)
            finally:
                window.destroy()


@unittest.skipUnless(FIXTURE.is_dir(), "缺少沙盘工程样例")
class SaveNetworkTests(unittest.TestCase):
    def test_pickup_and_dropoff_points_are_saved_and_reloaded(self):
        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            project = load_project(copy / "sandbox.json")
            editor = NetworkEditor(project)
            pickup, dropoff = sorted(editor.nodes)[:2]
            self.assertEqual(editor.toggle_pickup_point(pickup), (True, ""))
            self.assertEqual(editor.toggle_dropoff_point(dropoff), (True, ""))
            saved = editor.save()
            self.assertTrue(saved.network.node(pickup).pickup_point)
            self.assertTrue(saved.network.node(dropoff).dropoff_point)
            again = load_project(copy / "sandbox.json")
            self.assertTrue(again.network.node(pickup).pickup_point)
            self.assertTrue(again.network.node(dropoff).dropoff_point)
            self.assertEqual(sum(node.pickup_point for node in again.network), 1)
            self.assertEqual(sum(node.dropoff_point for node in again.network), 1)

    def test_move_is_only_written_on_save_and_survives_reload(self):
        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            project = load_project(copy / "sandbox.json")
            editor = NetworkEditor(project)
            first, second = sorted(editor.edges)[0]
            edge = min(editor.directed_edges)
            editor.turns[edge] = "right"
            x, y = editor.nodes[first]
            graph_file = copy / "road_network.yaml"
            files = [graph_file, project.path]
            before = [file.read_bytes() for file in files]
            self.assertEqual(editor.move_node(first, x + .05, y), "")
            self.assertEqual([file.read_bytes() for file in files], before)
            expected = editor.network()
            editor.save()
            saved = load_project(project.path)
            self.assertEqual(saved.network.text(), expected.text())
            self.assertEqual(NetworkEditor(saved).network().turn(*edge), "right")
            self.assertEqual(saved.metadata["edge_widths"], editor.edge_widths())
            self.assertEqual(saved.network.node(second).pose, project.network.node(second).pose)
            self.assertIsNone(editor.undo_move())

    def test_edited_graph_lands_in_the_project_and_still_loads(self):
        with tempfile.TemporaryDirectory() as folder:
            copy = Path(folder) / FIXTURE.name
            shutil.copytree(FIXTURE, copy)
            project = load_project(copy / "sandbox.json")
            before = len(project.network)
            editor = NetworkEditor(project)
            node_id = min(editor.nodes)
            self.assertTrue(editor.toggle_traffic_light(node_id)[0])
            editor.remove_node(max(editor.nodes))
            saved = editor.save()
            self.assertEqual(len(saved.network), before - 1)
            self.assertTrue(saved.network.node(node_id).traffic_light)
            again = load_project(copy / "sandbox.json")
            self.assertEqual(len(again.network), before - 1)
            self.assertTrue(again.network.node(node_id).traffic_light)
            self.assertTrue(again.metadata["edge_widths"])


if __name__ == "__main__":
    unittest.main()
