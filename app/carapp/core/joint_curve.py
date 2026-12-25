"""Left-only red-cone detour geometry, independent of ROS and the desktop."""
import math


HALF = .61
LENGTH = 2 * HALF
OFFSET = .21


def quartic(x):
    """Lateral displacement, tangent heading and signed curvature in SI units."""
    t = min(LENGTH, max(0., x)) / HALF - 1.
    slope = 4 * OFFSET / HALF * t * (t*t - 1.)
    second = 4 * OFFSET / (HALF*HALF) * (3*t*t - 1.)
    return OFFSET * (1. - t*t)**2, math.atan(slope), second / (1. + slope*slope)**1.5


def local(origin, pose):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return dx*c + dy*s, dy*c - dx*s


def curve_point(origin, x):
    y, heading, _ = quartic(x)
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (origin[0] + x*c - y*s, origin[1] + x*s + y*c,
            math.remainder(origin[2] + heading, math.tau))


def curve_path(origin):
    count = math.ceil(LENGTH / .01)
    return tuple(curve_point(origin, i * LENGTH / count) for i in range(count + 1))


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


def remaining_path(path, origin, pose, *, start=None):
    """Project onto the local forward stretch, not an earlier leg or a later loop."""
    if len(path) < 2:
        raise ValueError('缺少剩余路线')
    if start is None:
        start = min(range(len(path)), key=lambda i: math.dist(origin[:2], path[i][:2]))
    distance = 0.
    candidates = []
    for i in range(start + 1, len(path)):
        a, b = path[i-1], path[i]
        distance += math.dist(a[:2], b[:2])
        if distance > LENGTH + .55:
            break
        x, y = local(pose, b)
        if x < .04 or abs(y) > .12 or abs(math.atan2(y, x)) > .65:
            continue
        if abs(math.remainder(b[2] - pose[2], math.tau)) > .8:
            continue
        candidates.append((abs(x - .14) + abs(y), i))
    if not candidates:
        raise ValueError('曲线终点前方没有可安全接入的剩余路线')
    _, i = min(candidates)
    target = path[i]
    span = math.dist(target[:2], pose[:2])
    if span > .32:
        raise ValueError('避障后与原路线距离过远')
    # Cubic Hermite connector with both heading constraints and <= 2 cm samples.
    start_xy, end_xy = complex(*pose[:2]), complex(*target[:2])
    v0, v1 = (span * complex(math.cos(p[2]), math.sin(p[2])) for p in (pose, target))
    result = [tuple(pose)]
    count = math.ceil(span / .015)
    for j in range(1, count):
        t = j / count
        xy = start_xy + (end_xy-start_xy)*t*t*(3-2*t) + v0*t*(1-t)**2 - v1*t*t*(1-t)
        v = (end_xy-start_xy)*6*t*(1-t) + v0*(1-t)*(1-3*t) + v1*t*(3*t-2)
        result.append((xy.real, xy.imag, math.atan2(v.imag, v.real)))
    return tuple(result) + tuple(path[i:])
