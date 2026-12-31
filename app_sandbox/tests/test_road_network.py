"""Compatibility with the desktop road editor's sandbox format."""
from pathlib import Path
import unittest

from app_sandbox.core.road_network import parse_road_network
from app_sandbox.core.sandbox_project import load_project


class RoadNetworkCompatibilityTests(unittest.TestCase):
    def test_shipped_project_loads_with_turns_and_widths(self):
        root = Path(__file__).resolve().parents[2]
        project = load_project(root / "app/savedMap/sandbox_track_20261102/sandbox.json")
        net = project.network
        self.assertEqual(net.shortest_path(296, 175), (296, 295, 175))
        self.assertEqual(net.turn(296, 292), "right")
        self.assertEqual(net.turn(255, 260), "left")
        self.assertEqual(set(project.metadata["edge_widths"]),
                         {f"{a}:{b}" for a, b, _ in net.edges()})
        self.assertEqual(parse_road_network(net.text()).nodes, net.nodes)

    def test_legacy_and_marked_nodes_round_trip(self):
        old = parse_road_network("waypoints: [{id: 1, pose: [0, 0]}]")
        self.assertFalse(old.node(1).pickup_point)
        self.assertFalse(old.node(1).dropoff_point)
        self.assertFalse(old.node(1).turns)
        marked = parse_road_network("""
waypoints:
  - {id: 1, pose: [0, 0], to: [2], pickup_point: true, turn_to: {2: left}}
  - {id: 2, pose: [1, 1], dropoff_point: true}
""")
        saved = parse_road_network(marked.text())
        self.assertTrue(saved.node(1).pickup_point)
        self.assertTrue(saved.node(2).dropoff_point)
        self.assertEqual(saved.turn(1, 2), "left")

    def test_invalid_markers_are_not_silently_accepted(self):
        for marker in ("turn_to: {2: left}", "pickup_point: 1", "dropoff_point: 1",
                       "unknown_flag: true"):
            with self.subTest(marker=marker), self.assertRaises(ValueError):
                parse_road_network("waypoints: [{id: 1, pose: [0, 0], " + marker + "}]")
