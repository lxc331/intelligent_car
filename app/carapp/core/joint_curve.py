"""Left-only red-cone detour geometry, independent of ROS and the desktop."""
from bisect import bisect_right
from functools import lru_cache
import math


LENGTH = 1.16
LATE_LENGTH = 1.12
HALF = LENGTH / 2
OFFSET = .2358  # Approximate peak for the default profile, for legacy imports.
EXIT_OFFSET = .050  # Default profile; see the last ordinate of each row.
ENTRY_RANGE = (.50, .57)  # Radar readings, not physical distances to the base.
STANDARD_ENTRY = .53
LASER_TO_CENTRE = (.26 - .09) / 2
DEFAULT_CENTRE = .040  # Nominal geometry for offline callers; runtime uses the car's TF.

# Clamped degree-four B-spline, 16 equal spans. Ordinates in micrometres,
# indexed by the body centre's forward offset from the turning point (mm).
# Fitted offline to a 350 x 200 mm rectangle, 210 mm square in the middle
# of the right 245 mm lane, 10 mm divider, 530-590 mm to its near edge.
# At a 570 mm radar reading the measured nose gap was 320 mm, placing
# the near edge 260 + 320 = 580 mm ahead of the laser. Allow 10 mm more.
# Maximum curvature target 5.35/m. The duplicated ends give zero lateral
# slope. Complete the final 50-60 mm of recovery along the original route.
# Larger offsets need a later return to keep the rear clear of the far edge.
_PROFILES = (
    (0, (4687, 13716, 33890, 67922, 165775, 212925, 236266, 244720,
         240799, 225310, 198216, 160543, 118036, 81201, 57647, 50822, 50000)),
    (20, (4103, 11396, 29528, 61343, 162844, 202066, 225700, 238410,
          241803, 234315, 213776, 178019, 130939, 87500, 59265, 51000, 50000)),
    (40, (3323, 11260, 28648, 73417, 160594, 193466, 218288, 229410,
          236889, 236145, 223215, 193252, 145180, 94546, 61035, 51197, 50000)),
    (60, (3432, 11666, 31994, 106583, 163318, 193021, 214062, 227775,
          238620, 242384, 233419, 206028, 154858, 98943, 63833, 51512, 50000)),
    (85, (3662, 11607, 51275, 128908, 166299, 192615, 210788, 224208,
          233467, 241530, 242337, 224685, 170617, 107797, 79392, 58845, 55000)),
    (105, (1261, 11740, 47072, 99581, 147487, 178636, 200607, 216732,
           228667, 237882, 244221, 231962, 180612, 115780, 86802, 64643, 60000)),
)
_SPANS = len(_PROFILES[0][1]) - 1
_STEP = LENGTH / _SPANS
_KNOTS = (0.,)*4 + tuple(i*_STEP for i in range(_SPANS+1)) + (LENGTH,)*4

# Later confirmation leaves less distance for the nose to clear the base.
# Denser entrance knots, same tangent constraints, 40 mm shorter main leg.
# Fitted from the installation-specific lower limit through 550 mm to the
# near edge (including the same 20 mm allowance as the standard profile).
_LATE_KNOTS = (0.,)*5 + (
    .02, .04, .075, .13, .18, .22, .25, .28, .32, .39, .50, .62, .75, .86,
    .936, 1.013, 1.071,
) + (LATE_LENGTH,)*5
_LATE_PROFILES = (
    (0, (315, 2475, 7186, 14403, 25539, 41327, 61349, 92325,
         146194, 202667, 236393, 245751, 219822, 163578,
         105635, 70838, 54564, 50470, 50000)),
    (20, (336, 2470, 6884, 13888, 25229, 41749, 66685, 104110,
          148586, 195124, 226548, 242840, 230095, 181770,
          116352, 74888, 55477, 50565, 50000)),
    (35, (352, 2385, 6516, 13391, 24780, 43296, 73125, 113792,
          160322, 196475, 223434, 242636, 236550, 194079,
          124116, 77708, 56106, 50630, 50000)),
    (40, (353, 2383, 6417, 13367, 24647, 44382, 74905, 119889,
          162978, 195462, 223260, 237851, 237531, 198563,
          127825, 79098, 56427, 50663, 50000)),
    (60, (349, 2337, 6531, 14069, 27806, 57141, 99171, 137491,
          165877, 194350, 218286, 237171, 244167, 213368,
          134968, 82810, 57899, 50817, 50000)),
    (85, (319, 2458, 7576, 17800, 43374, 88566, 124403, 147027,
          168821, 192599, 214500, 232193, 243434, 238433,
          145980, 95438, 70677, 56667, 55000)),
    (105, (174, 1414, 7517, 23624, 55933, 95597, 124983, 146665,
           167691, 191307, 213932, 231990, 246101, 244609,
           154068, 102612, 75877, 62064, 60000)),
)


def entry_minimum(centre):
    """A longer rear overhang needs an earlier entry to keep the tail in lane."""
    return max(ENTRY_RANGE[0], STANDARD_ENTRY - (STANDARD_ENTRY - ENTRY_RANGE[0]) * centre / .035)


@lru_cache(maxsize=8)
def _profile(centre, late=False):
    profiles = _LATE_PROFILES if late else _PROFILES
    mm = centre * 1000.
    if not -1e-8 <= mm <= profiles[-1][0] + 1e-8:
        raise ValueError('雷达安装位置超出当前左绕曲线的标定范围')
    for (a, left), (b, right) in zip(profiles, profiles[1:]):
        if mm <= b + 1e-8:
            w = (mm-a)/(b-a)
            controls = tuple((u + w*(v-u))*1e-6 for u, v in zip(left, right))
            return (0., 0.) + controls + (controls[-1],)


def quartic(x, centre=DEFAULT_CENTRE, *, late=False):
    """de Boor interpolation with analytic first and second derivatives."""
    knots = _LATE_KNOTS if late else _KNOTS
    x = max(0., min(knots[-1], x))
    span = bisect_right(knots, x, 4, len(knots)-5) - 5
    y = list(_profile(centre, late)[span:span+5])
    dy, ddy = [0.]*5, [0.]*5
    for level in range(1, 5):
        for j in range(4, level-1, -1):
            i = span + j
            inv = 1. / (knots[i+5-level] - knots[i])
            t = (x - knots[i]) * inv
            ddy[j] = (1.-t)*ddy[j-1] + t*ddy[j] + 2.*inv*(dy[j]-dy[j-1])
            dy[j] = (1.-t)*dy[j-1] + t*dy[j] + inv*(y[j]-y[j-1])
            y[j] = (1.-t)*y[j-1] + t*y[j]
    return y[4], math.atan(dy[4]), ddy[4] / (1. + dy[4]**2)**1.5


def tracking_budget(centre):
    """Metres of tracking error, below the smallest fitted clearance.

    The tightest profiles are at the extremes of the calibrated TF range.
    Interpolate conservatively from 1 mm at 0, 8 mm at 32-92 mm, and
    4 mm at 105 mm. This is not a bound on sensor error or braking distance.
    """
    return min(.008, .001 + .22*centre, .004 + .31*(.105-centre))


def local(origin, pose):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return dx*c + dy*s, dy*c - dx*s


def curve_point(origin, x, centre=DEFAULT_CENTRE, *, late=False):
    y, heading, _ = quartic(x, centre, late=late)
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (origin[0] + x*c - y*s, origin[1] + x*s + y*c,
            math.remainder(origin[2] + heading, math.tau))


def curve_path(origin, centre=DEFAULT_CENTRE, *, late=False):
    length = LATE_LENGTH if late else LENGTH
    count = math.ceil(length / .01)
    return tuple(curve_point(origin, i * length / count, centre, late=late)
                 for i in range(count + 1))


def entry_frame(path, pose):
    """Anchor the detour to the approach lane, not a transient steering error."""
    a = path[0]
    for b in path[1:]:
        # Use the route towards the cone, not a noisy individual segment.
        if math.dist(a[:2], b[:2]) >= .60:
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            along = local((a[0], a[1], yaw), pose)[0]
            return a[0] + along*math.cos(yaw), a[1] + along*math.sin(yaw), yaw
    raise ValueError('剩余路线不足，无法确定避障入口方向')


def advance_route(path, index, pose):
    """Follow progress locally so an overlapping later lap cannot win by XY alone."""
    best = index
    gap = math.dist(path[index][:2], pose[:2])
    span = 0.
    for j in range(index + 1, len(path)):
        span += math.dist(path[j-1][:2], path[j][:2])
        if span > .35:
            break
        distance = math.dist(path[j][:2], pose[:2])
        if distance < gap:
            best, gap = j, distance
    return best


def remaining_path(path, origin, pose, *, start=None, source_segments=None):
    """Project onto the local forward stretch; optionally record each output segment's source."""
    if len(path) < 2:
        raise ValueError('缺少剩余路线')
    if start is None:
        start = min(range(len(path)), key=lambda i: math.dist(origin[:2], path[i][:2]))
    # Intersect the first local leg at the actual exit station. Do not cut a
    # chord across a bend or select a later lap that happens to be closer.
    station = local(origin, pose)[0]
    distance = 0.
    for i in range(start + 1, len(path)):
        a, b = path[i-1], path[i]
        distance += math.dist(a[:2], b[:2])
        if distance > LENGTH + .55:
            break
        x0, x1 = local(origin, a)[0], local(origin, b)[0]
        if not x0 <= station < x1:
            continue
        t = (station - x0) / (x1 - x0)
        base = complex(a[0], a[1]) + t * complex(b[0]-a[0], b[1]-a[1])
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        delta = complex(*pose[:2]) - base
        if abs(delta) > .12 or abs(math.remainder(heading-pose[2], math.tau)) > .4:
            break
        return _merge_along_route(path, i, pose, base, heading, delta, source_segments)
    raise ValueError('曲线终点前方没有可安全接入的剩余路线')


def _merge_along_route(path, first, pose, base, heading, delta, source_segments=None):
    """Fade out the exit offset along the actual route, matching both tangents."""
    # Forcing 5-6 cm of lateral recovery into the previous 14 cm connector
    # swings the nose through the right edge. Use arc length, not a chord.
    desired = max(.18, min(.85, 14. * abs(delta)))
    stations = []
    distance, previous = 0., base
    for i in range(first, len(path)):
        point = complex(*path[i][:2])
        distance += abs(point - previous)
        stations.append((distance, point))
        previous = point
        if distance >= desired:
            break
    if distance < max(.12, .85 * desired):
        raise ValueError('剩余路线过短，无法平缓接回原线')
    tangent = complex(math.cos(pose[2]), math.sin(pose[2]))
    correction = tangent - complex(math.cos(heading), math.sin(heading))
    result = [tuple(pose)]
    s0, previous = 0., base
    for segment, (s1, point) in enumerate(stations, first - 1):
        length = s1 - s0
        if length <= 1e-9:
            continue
        direction = (point - previous) / length
        count = math.ceil(length / .015)
        if source_segments is not None:
            source_segments.extend([segment] * count)
        for j in range(1, count+1):
            ds = length * j / count
            u = (s0 + ds) / distance
            xy = previous + ds*direction + (1-u)**2 * ((1+2*u)*delta + u*distance*correction)
            v = direction - 6*u*(1-u)*delta/distance + (1-u)*(1-3*u)*correction
            result.append((xy.real, xy.imag, math.atan2(v.imag, v.real)))
        s0, previous = s1, point
    if source_segments is not None:
        source_segments.extend(range(i, len(path) - 1))
    return tuple(result[:-1]) + tuple(path[i:])
