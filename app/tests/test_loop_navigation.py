"""Tk integration with the navigation page's offline vehicle/session."""
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from carapp.core.navigation_map import load_navigation_map
from carapp.core.road_network import load_road_network
from tests import test_navigation_feature as base


class LoopNavigationTests(unittest.TestCase):
    def setUp(self):
        base.NavigationFeatureTests.setUp(self)
        self.addCleanup(base.NavigationFeatureTests.tearDown, self)
        f = self.feature
        folder = Path(__file__).resolve().parents[1] / "savedMap/sandbox_track_20261102"
        f.network = load_road_network(folder / "road_network.yaml")
        f.bundle = load_navigation_map(folder / "map.yaml")
        f.sandbox.project = NS(metadata={'id': 'offline'})
        ids = (224,260,51,36,225,101,102,65,69,85,300,280,269,270,247,246,96,147)
        for target, method, value in ((f,"_busy",False), (f,"_try_auto_initial_pose",False),
                                      (f,"ready_blockers",[]), (f._task(),"begin_cruise",None),
                                      (f._task(),"_signal_listening_enabled",False)):
            stub = patch.object(target, method, return_value=value)
            stub.start()
            self.addCleanup(stub.stop)
        self.assertTrue(f._apply_dotted(tuple(f.network.node(i).pose[:2] for i in ids),
                                        labels=ids), f._status_text)

    def test_dialog_confirm_and_reload(self):
        f = self.feature
        checked = []

        def confirm():
            dialog = next(w for w in self.root.winfo_children() if isinstance(w, tk.Toplevel)
                          and w.title() == "闭合路线预览")
            try:
                widgets = dialog.winfo_children()
                canvas = next(w for w in widgets if isinstance(w, tk.Canvas))
                button = next(w for w in widgets if isinstance(w, tk.Button)
                              and w.cget("text") == "确认应用")
                checked.append(len(canvas.find_all()))
                button.invoke()
            finally:
                if dialog.winfo_exists():
                    dialog.destroy()

        self.root.after(10, confirm)
        self.assertTrue(f.close_route(), f._status_text)
        self.assertGreater(checked[0], 10)
        self.assertEqual(f.route_labels[0], 101)
        labels, path = f.route_labels, f.fitted_path
        with TemporaryDirectory() as tmp, patch.object(f, "_routes_dir", return_value=tmp):
            self.assertTrue(f.save_route("ring"))
            f._clear_route()
            self.assertTrue(f.load_route(str(Path(tmp)/"ring.json")))
            self.assertEqual(f.route_labels, labels)
            self.assertEqual(f.fitted_path, path)
        self.assertFalse(self.session.calls)

    def test_preview_cancel_and_launch_modes(self):
        f = self.feature
        bar = f.loop_bar
        self.assertEqual(bar.mode.get(), "once")
        previous = f.fitted_path
        bar.mode.set("forever")
        self.assertFalse(f.launch_route())
        self.assertIn("闭合", f._status_text)
        with patch("carapp.features.navigation.confirm_closure", return_value=None):
            self.assertFalse(f.close_route())
        self.assertIs(previous, f.fitted_path)
        self.assertFalse(self.session.calls)
        with patch("carapp.features.navigation.confirm_closure",
                   side_effect=lambda parent, plan, preferred, build: plan.rotate(101)):
            self.assertTrue(f.close_route(), f._status_text)
        self.assertEqual(f.route_labels[0], f.route_labels[-1])
        self.assertEqual(f.route_labels[0], 101)
        self.assertAlmostEqual(f._task().loop_length, 14.72, places=2)
        with patch.object(f.model, 'snapshot', return_value={'pose':f.start_pose}):
            for mode, laps in (("forever",0), ("count",5), ("once",1)):
                bar.mode.set(mode)
                bar.count.set("5")
                self.assertTrue(f.launch_route(), f._status_text)
                self.assertEqual(self.session.calls[-1][1]['laps'], laps)
                self.assertEqual(self.session.calls[-1][1]['loop_start'], 0)
            bar.mode.set("count")
            bar.count.set("0")
            self.assertFalse(f.launch_route())
            self.assertIn("圈数", f._status_text)
