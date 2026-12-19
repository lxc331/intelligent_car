# -*- coding: utf-8 -*-
"""打点路线拐角圆滑：直线不动、拐角变缓、仍可下发。"""
import math
import unittest

from carapp.core.navigation_path import checked_path, smooth_turns


def _max_turn(path):
    turns = [abs(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))
             for a, b in zip(path, path[1:]) if math.dist(a[:2], b[:2]) > .004]
    return max(turns) if turns else 0.


def _polyline(vertices, step=.05):
    """按 0.05 m 采样折线，模拟 dotted_path 的输出。"""
    out = []
    for a, b in zip(vertices, vertices[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)
        count = max(1, math.ceil(length / step))
        for index in range(count):
            t = index / count
            out.append((a[0] + dx * t, a[1] + dy * t, yaw))
    out.append((vertices[-1][0], vertices[-1][1], out[-1][2]))
    return tuple(out)


class SmoothTurnsTests(unittest.TestCase):

    def test_straight_line_is_untouched(self):
        path = _polyline([(0., 0.), (1., 0.), (2., 0.)])
        result = smooth_turns(path, radius=.06)
        self.assertEqual(len(result), len(path))
        for before, after in zip(path, result):
            self.assertAlmostEqual(math.dist(before[:2], after[:2]), 0., places=6)

    def test_right_angle_corner_is_rounded_and_still_shippable(self):
        path = _polyline([(0., 0.), (1., 0.), (1., 1.)])
        raw_turn = _max_turn(path)
        result = smooth_turns(path, radius=.06)
        # 端点不动
        self.assertAlmostEqual(math.dist(result[0][:2], (0., 0.)), 0., places=6)
        self.assertAlmostEqual(math.dist(result[-1][:2], (1., 1.)), 0., places=6)
        # 拐角点被拉离原来的尖角，且位移受限
        corner = min(result, key=lambda p: math.dist(p[:2], (1., 0.)))
        self.assertGreater(math.dist(corner[:2], (1., 0.)), .02)
        self.assertLess(math.dist(corner[:2], (1., 0.)), .09)
        # 航向突变显著减小
        self.assertLess(_max_turn(result), raw_turn * .5)
        # 仍然是可下发的路径（点距 ≤ 0.15 m）
        self.assertEqual(len(checked_path(result)), len(result))

    def test_zero_radius_disables_smoothing(self):
        path = _polyline([(0., 0.), (1., 0.), (1., 1.)])
        self.assertEqual(smooth_turns(path, radius=0.), tuple(path))

    def test_two_point_path_is_returned_as_is(self):
        path = ((0., 0., 0.), (.5, 0., 0.))
        self.assertEqual(smooth_turns(path, radius=.06), path)

    def test_total_path_length_is_kept_close(self):
        """圆滑只切角：每个直角的缩短量约等于圆角半径，不应无限内缩。"""
        radius = .06
        path = _polyline([(0., 0.), (1., 0.), (1., 1.), (2., 1.)])
        result = smooth_turns(path, radius=radius)

        def length(pts):
            return sum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))

        shorten = length(path) - length(result)
        self.assertGreaterEqual(shorten, 0.)
        # 两个直角各切掉约一个半径
        self.assertLess(shorten, 2.2 * radius)


if __name__ == "__main__":
    unittest.main()
