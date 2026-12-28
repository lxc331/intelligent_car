"""Offline body/road checks only. Runtime map checks still use the centreline."""
import math
import unittest

from carapp.core.joint_avoidance import JointAvoidSequence
from carapp.core.joint_curve import (LATE_LENGTH, LENGTH, curve_point, entry_minimum,
                                     quartic, remaining_path, tracking_budget)


ORIGIN = (0., 0., 0.)
STRAIGHT = tuple((i * .05, 0., 0.) for i in range(61))
MEASURED_NEAR_EDGE = .26 + .32  # Laser to nose + measured nose gap at a .57 m reading.


def clearances(pose, centre, near_edge):
    """Project the two rectangles onto both sets of axes, independently of the fit."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    laser_x = centre - .085
    body = [(x + a*c - b*s, y + a*s + b*c)
            for a in (laser_x - .09, laser_x + .26) for b in (-.10, .10)]
    near = laser_x + near_edge
    cone = [(a, b) for a in (near, near + .21) for b in (-.105, .105)]

    def gap(u, v):
        car = [a*u + b*v for a, b in body]
        base = [a*u + b*v for a, b in cone]
        return max(min(car) - max(base), min(base) - max(car))

    separation = max(gap(1., 0.), gap(0., 1.), gap(c, s), gap(-s, c))
    edge = min(min(.3775 - b, .1225 + b) for _, b in body)
    end = near + .21 + .70 - max(a for a, _ in body)
    return separation, edge, end


class JointGeometryTests(unittest.TestCase):
    def test_tangent_curve_clears_square_and_both_road_edges(self):
        for mm in range(0, 106, 5):
            centre = mm / 1000.
            with self.subTest(centre=centre):
                for i in range(581):
                    pose = curve_point(ORIGIN, LENGTH * i / 580, centre)
                    for distance in (.53, .55, .57, MEASURED_NEAR_EDGE, .59):
                        self.assertGreater(min(clearances(pose, centre, distance)),
                                           tracking_budget(centre), (pose, distance))

    def test_20hz_steering_and_smooth_straight_recovery(self):
        self._check_steering((0., .02, .04, .06, .068, .085, .105), late=False)

    def test_late_curve_clears_square_and_road_at_each_installation_limit(self):
        self.assertEqual(entry_minimum(0.), .53)
        self.assertEqual(entry_minimum(.035), .50)
        self.assertEqual(entry_minimum(.105), .50)
        for mm in (*range(0, 106, 5), 31, 32, 34):
            centre = mm / 1000.
            with self.subTest(centre=centre):
                count = math.ceil(LATE_LENGTH / .002)
                for i in range(count + 1):
                    x = LATE_LENGTH * i / count
                    pose = curve_point(ORIGIN, x, centre, late=True)
                    self.assertLessEqual(abs(quartic(x, centre, late=True)[2]), 5.35)
                    for distance in (entry_minimum(centre), .53, .55):
                        self.assertGreater(min(clearances(pose, centre, distance)),
                                           tracking_budget(centre), (pose, distance))

    def test_20hz_late_steering_and_smooth_straight_recovery(self):
        self._check_steering((.01, .02, .032, .035, .04, .06, .068, .085, .105), late=True)

    def _check_steering(self, centres, *, late):
        for centre in centres:
            with self.subTest(centre=centre):
                sequence = JointAvoidSequence(centre=centre, late=late)
                distances = ((entry_minimum(centre), .53, .55) if late else
                             (.53, MEASURED_NEAR_EDGE, .59))
                pose = ORIGIN
                sequence.begin(pose, 0.)
                for tick in range(320):
                    state = sequence.update(pose, tick * .05)
                    self.assertFalse(state['failed'])
                    for distance in distances:
                        self.assertGreater(min(clearances(pose, centre, distance)), 0.)
                    v, lateral, w = state['command']
                    self.assertAlmostEqual(v, .12)
                    self.assertEqual(lateral, 0.)
                    self.assertLessEqual(abs(w), .65)
                    if state['done']:
                        break
                    x, y, a = pose
                    mid = a + .025*w
                    pose = (x + .05*v*math.cos(mid), y + .05*v*math.sin(mid), a + .05*w)
                self.assertTrue(state['done'])
                self.assertLess(abs(pose[2]), .001)
                if late:
                    # Allow two more 20 Hz ticks of forward travel for delayed pose updates.
                    self.assertGreater(clearances(pose, centre, distances[0])[2], .12 * .10)
                tail = remaining_path(STRAIGHT, ORIGIN, pose)
                self.assertEqual(tail[0], pose)
                self.assertEqual(tail[-1], STRAIGHT[-1])
                for p in tail:
                    self.assertGreater(min(clearances(p, centre, distances[-1])[:2]), 0.)

    def test_invalid_installation_is_not_clamped_to_a_different_car(self):
        for centre in (-.002, .106, math.nan):
            with self.assertRaisesRegex(ValueError, '雷达安装位置'):
                quartic(.1, centre)
