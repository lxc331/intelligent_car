"""手绘路线的清洗、曲线拟合与路网贴合（纯逻辑，无 ROS / Tk）。"""
import math
import unittest
from types import SimpleNamespace

from carapp.core.drawn_route import (clean_stroke, fit_stroke, snap_stroke,
                                     stroke_length, validate_stroke)


class FakeNetwork:
    """三段直线网络：1 → 2 → 3，坐标 0 / 1 / 2 m。"""

    def __init__(self):
        self.positions = {1: (0., 0.), 2: (1., 0.), 3: (2., 0.)}
        self.links = {1: (2,), 2: (3,), 3: ()}

    def nearest_node(self, x, y):
        node = min(self.positions, key=lambda i: math.dist((x, y), self.positions[i]))
        return SimpleNamespace(id=node), math.dist((x, y), self.positions[node])

    def shortest_path(self, source, target):
        path, current = [source], source
        while current != target:
            following = self.links.get(current) or ()
            if not following:
                raise ValueError("no path")
            current = following[0]
            path.append(current)
        return tuple(path)

    def dense_path(self, ids, step=None):
        return tuple((*self.positions[i], 0.) for i in ids)


class StrokeCleaningTests(unittest.TestCase):
    def test_filters_invalid_and_duplicate_points_and_keeps_both_ends(self):
        raw = [(0., 0.), (0., 0.), (None, 1.), (float("nan"), .5),
               (.02, 0.), (.5, 0.), (1., 0.), (1., 0.)]
        cleaned = clean_stroke(raw)
        self.assertEqual(cleaned[0], (0., 0.))
        self.assertEqual(cleaned[-1], (1., 0.))
        self.assertGreaterEqual(len(cleaned), 2)
        self.assertTrue(all(math.isfinite(v) for point in cleaned for v in point))

    def test_rejects_short_and_single_point_strokes(self):
        self.assertFalse(validate_stroke(())[0])
        self.assertFalse(validate_stroke(((0., 0.),))[0])
        self.assertFalse(validate_stroke(((0., 0.), (.05, 0.)))[0])
        self.assertTrue(validate_stroke(((0., 0.), (.5, 0.)))[0])
        self.assertAlmostEqual(stroke_length(((0., 0.), (.5, 0.))), .5)

    def test_too_many_points_are_rejected(self):
        with self.assertRaises(ValueError):
            clean_stroke([(0., 0.)] * 6000)


class StrokeFittingTests(unittest.TestCase):
    @staticmethod
    def stroke():
        return ((0., 0.), (.5, .1), (1., .1), (1.5, .4))

    def test_fit_produces_dense_headed_path(self):
        fitted = fit_stroke(self.stroke())
        self.assertGreater(len(fitted), 5)
        self.assertTrue(all(len(p) == 3 and all(math.isfinite(v) for v in p) for p in fitted))
        self.assertTrue(all(math.dist(a[:2], b[:2]) <= .15
                            for a, b in zip(fitted, fitted[1:])))
        self.assertAlmostEqual(fitted[0][0], 0.)
        self.assertAlmostEqual(fitted[-1][0], 1.5, places=2)

    def test_fit_rejects_single_point(self):
        with self.assertRaises(ValueError):
            fit_stroke(((0., 0.),))

    def test_snap_to_network_returns_connected_path(self):
        fitted = fit_stroke(((0., 0.), (1., 0.), (2., 0.)))
        snapped, nodes = snap_stroke(fitted, FakeNetwork())
        self.assertEqual(nodes, (1, 2, 3))
        self.assertEqual(len(snapped), 3)
        self.assertTrue(all(len(p) == 3 for p in snapped))

    def test_snap_without_network_is_empty(self):
        self.assertEqual(snap_stroke(fit_stroke(self.stroke()), None), ((), ()))

    def test_snap_ignores_strokes_far_from_every_node(self):
        fitted = fit_stroke(((10., 10.), (11., 10.)))
        self.assertEqual(snap_stroke(fitted, FakeNetwork()), ((), ()))


if __name__ == "__main__":
    unittest.main()
