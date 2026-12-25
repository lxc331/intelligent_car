"""Local road transitions for centreline routes and the separate sandbox planner."""
from bisect import bisect_right
import math

from carapp.core.navigation_path import check_centerline, checked_path, swept_clear


# Metres. Only change a short part of each adjoining edge. Leave enough of
# each edge for the next bend, including on a chain of very short segments.
MAX_TRIM = .18
MAX_NODE_GAP = .05
ARC_STEP = .015
MIN_TURN = math.radians(6.)
MAX_TURN = math.radians(135.)
CHORD = .05


def _turn(a, b, c):
    incoming = math.atan2(b[1] - a[1], b[0] - a[0])
    outgoing = math.atan2(c[1] - b[1], c[0] - b[0])
    return abs(math.remainder(outgoing - incoming, math.tau))


def _peak_bend(points):
    """Compare directions over equal distances, independent of arc sample density."""
    xy = [complex(*p[:2]) for p in points]
    lengths = [0.]
    for a, b in zip(xy, xy[1:]):
        lengths.append(lengths[-1] + abs(b - a))

    def at(s):
        if s >= lengths[-1]:
            return xy[-1]
        i = bisect_right(lengths, s)
        fraction = (s - lengths[i-1]) / (lengths[i] - lengths[i-1])
        return xy[i-1] + fraction * (xy[i] - xy[i-1])

    # Include the exact vertices as well as intermediate positions every 5 mm.
    peak = 0.
    for start, end in zip(lengths, lengths[1:]):
        count = max(1, math.ceil((end - start) / .005))
        for j in range(count):
            s = start + (end - start) * j / count
            if not CHORD <= s <= lengths[-1] - CHORD:
                continue
            centre = at(s)
            v = (at(s + CHORD) - centre) * (centre - at(s - CHORD)).conjugate()
            if abs(v) < 1e-10:
                return math.pi
            peak = max(peak, abs(math.atan2(v.imag, v.real)))
    return peak


def _transition(a, corner, b):
    """Cubic Bézier with tangents matching both original edges, including curves."""
    before = math.dist(a[:2], corner[:2])
    after = math.dist(b[:2], corner[:2])
    start, end = complex(*a[:2]), complex(*b[:2])
    left = start + (2 * before / 3) * complex(math.cos(a[2]), math.sin(a[2]))
    right = end - (2 * after / 3) * complex(math.cos(b[2]), math.sin(b[2]))
    count = max(6, math.ceil((before + after) / ARC_STEP))
    arc = [a]
    for i in range(1, count):
        t = i / count
        u = 1 - t
        pos = u**3 * start + 3*u*u*t * left + 3*u*t*t * right + t**3 * end
        tangent = u*u * (left - start) + 2*u*t * (right - left) + t*t * (end - right)
        if abs(tangent) < 1e-8:
            return ()
        arc.append((pos.real, pos.imag, math.atan2(tangent.imag, tangent.real)))
    arc.append(b)
    return tuple(arc)


def _junctions(path, vertices):
    """Match in travel order, not nearest XY: a loop can visit a node twice."""
    indices = [0]
    for vertex in vertices[1:-1]:
        index = indices[-1] + 1
        # Archives round XY coordinates to four decimals.
        while index < len(path) - 1 and math.dist(path[index][:2], vertex[:2]) > .0001:
            index += 1
        if index >= len(path) - 1:
            return ()  # Do not guess joins on an old or inconsistent archive.
        indices.append(index)
    indices.append(len(path) - 1)
    return indices


def _trim_index(path, index, stop, distance):
    direction = 1 if stop > index else -1
    for _ in range(abs(stop - index) // 2):
        step = math.dist(path[index][:2], path[index + direction][:2])
        if step > distance + 1e-9:
            break
        index += direction
        distance -= step
    return index


def check_road_clear(path, grid, keepout=None, footprint=None, *, centerline_only=False):
    """The independent sandbox planner retains its original padded sweep."""
    if centerline_only:
        return check_centerline(path, grid)
    if not swept_clear(keepout, path, footprint):
        raise ValueError('车体扫掠超出可行驶道路边界，请调整路线或检查道路掩膜')
    if not swept_clear(grid, path, footprint):
        raise ValueError('沿线车体扫掠遇到障碍或未知区域，请调整路线')


def fixed_junctions(network, labels):
    """Do not cut past a light: its stopping distance can be as small as 2 cm."""
    if not callable(getattr(network, 'node', None)):
        return set()
    return {i for i, label in enumerate(labels) if label is not None
            and getattr(network.node(int(label)), 'traffic_light', False)}


def smooth_road_path(path, vertices, *, grid, keepout=None, footprint=None, fixed=(),
                     corner_radius=MAX_NODE_GAP, centerline_only=False):
    """Round only verified joins. Fixed vertex indices (e.g. lights) stay exact."""
    path = checked_path(path)
    if grid is None or (not centerline_only and keepout is None):
        return path
    radius = float(corner_radius or 0.)
    if not math.isfinite(radius) or radius <= 0.:
        check_road_clear(path, grid, keepout, footprint, centerline_only=centerline_only)
        return path
    max_gap = min(radius, MAX_NODE_GAP)
    indices = _junctions(path, vertices)
    result = []
    cursor = 0
    size = len(path)
    for k in range(1, len(indices) - 1):
        if k in fixed:
            continue
        prev, i, nxt = indices[k-1:k+2]
        turn = _turn(path[i-1], path[i], path[i+1])
        if not MIN_TURN <= turn <= MAX_TURN:
            continue
        tried = set()
        for trim in (MAX_TRIM, .14, .10, .075, .05, .03):
            left = _trim_index(path, i, prev, trim)
            right = _trim_index(path, i, nxt, trim)
            if left == i or right == i or (left, right) in tried:
                continue
            tried.add((left, right))
            arc = _transition(path[left], path[i], path[right])
            if not arc or size + len(arc) - (right - left + 1) > 6000:
                continue
            if min(math.dist(p[:2], path[i][:2]) for p in arc) > max_gap:
                continue
            # A short curve or an asymmetric join must not move the kink to
            # the ends of the blend. Check actual XY directions as well as yaw.
            window = (path[left-1], *arc, path[right+1])
            if max(_turn(*triple) for triple in zip(window, window[1:], window[2:])) >= turn:
                continue
            # Shorter samples alone can hide a sharper turn at a curved join.
            # Include the unmodified approaches on both sides of the blend.
            lo, hi = max(prev, left - 3), min(nxt, right + 3) + 1
            blended = path[lo:left] + arc + path[right+1:hi]
            if _peak_bend(blended) >= _peak_bend(path[lo:hi]) - 1e-6:
                continue
            try:
                check_road_clear(arc, grid, keepout, footprint, centerline_only=centerline_only)
            except ValueError:
                continue
            result.extend(path[cursor:left])
            result.extend(arc[:-1])
            cursor = right
            size += len(arc) - (right - left + 1)
            break
    result.extend(path[cursor:])
    result = checked_path(result)
    check_road_clear(result, grid, keepout, footprint, centerline_only=centerline_only)
    return result
